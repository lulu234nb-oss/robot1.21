#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>
#include <unordered_map>
#include <deque>
#include <vector>
#include <cmath>
#include <iostream>
#include <string>

// 关节位姿数据结构（保留OptiTrack原始输入格式，无改动）
struct JointPose {
    double x, y, z;
    double qx, qy, qz, qw;

    JointPose() : x(0.0), y(0.0), z(0.0), qx(0.0), qy(0.0), qz(0.0), qw(1.0) {}

    JointPose(double x_, double y_, double z_, double qx_, double qy_, double qz_, double qw_)
        : x(x_), y(y_), z(z_), qx(qx_), qy(qy_), qz(qz_), qw(qw_) {}

    Eigen::Quaterniond toEigenQuaternion() const {
        Eigen::Quaterniond q(qw, qx, qy, qz);
        q.normalize();
        return q;
    }

    Eigen::Vector3d toEigenTranslation() const {
        return Eigen::Vector3d(x, y, z);
    }
};

// 细化手臂关节旋转自由度（全覆盖需求，按部位分类）
enum class ArmDegreeOfFreedom {
    // 左肩：俯仰/翻滚/偏航
    LEFT_SHOULDER_PITCH,
    LEFT_SHOULDER_ROLL,
    LEFT_SHOULDER_YAW,
    // 右肩：俯仰/翻滚/偏航
    RIGHT_SHOULDER_PITCH,
    RIGHT_SHOULDER_ROLL,
    RIGHT_SHOULDER_YAW,
    // 左肘：仅俯仰
    LEFT_ELBOW_PITCH,
    // 右肘：仅俯仰
    RIGHT_ELBOW_PITCH,
    // 左腕：偏航/俯仰/翻滚
    LEFT_WRIST_YAW,
    LEFT_WRIST_PITCH,
    LEFT_WRIST_ROLL,
    // 右腕：偏航/俯仰/翻滚
    RIGHT_WRIST_YAW,
    RIGHT_WRIST_PITCH,
    RIGHT_WRIST_ROLL
};

// 细化自由度的运动分析结果（针对单个旋转自由度，聚焦弧度/角速度）
struct DegreeMotionResult {
    double rotation_radian;  // 该自由度帧间旋转变化弧度（核心）
    double rotation_degree;  // 角度制，方便直观查看
    double angular_velocity; // 该自由度角速度（rad/s，核心）
    double smooth_euler;     // 该自由度当前帧平滑后的欧拉角（rad）

    DegreeMotionResult() : rotation_radian(0.0), rotation_degree(0.0),
                           angular_velocity(0.0), smooth_euler(0.0) {}
};

// 辅助：自由度名称映射（用于打印结果）
std::string getDegreeName(ArmDegreeOfFreedom dof) {
    switch (dof) {
        case ArmDegreeOfFreedom::LEFT_SHOULDER_PITCH: return "左肩-俯仰";
        case ArmDegreeOfFreedom::LEFT_SHOULDER_ROLL: return "左肩-翻滚";
        case ArmDegreeOfFreedom::LEFT_SHOULDER_YAW: return "左肩-偏航";
        case ArmDegreeOfFreedom::RIGHT_SHOULDER_PITCH: return "右肩-俯仰";
        case ArmDegreeOfFreedom::RIGHT_SHOULDER_ROLL: return "右肩-翻滚";
        case ArmDegreeOfFreedom::RIGHT_SHOULDER_YAW: return "右肩-偏航";
        case ArmDegreeOfFreedom::LEFT_ELBOW_PITCH: return "左肘-俯仰";
        case ArmDegreeOfFreedom::RIGHT_ELBOW_PITCH: return "右肘-俯仰";
        case ArmDegreeOfFreedom::LEFT_WRIST_YAW: return "左腕-偏航";
        case ArmDegreeOfFreedom::LEFT_WRIST_PITCH: return "左腕-俯仰";
        case ArmDegreeOfFreedom::LEFT_WRIST_ROLL: return "左腕-翻滚";
        case ArmDegreeOfFreedom::RIGHT_WRIST_YAW: return "右腕-偏航";
        case ArmDegreeOfFreedom::RIGHT_WRIST_PITCH: return "右腕-俯仰";
        case ArmDegreeOfFreedom::RIGHT_WRIST_ROLL: return "右腕-翻滚";
        default: return "未知自由度";
    }
}
// 辅助类：四元数转欧拉角（Roll/Pitch/Yaw，XYZ旋转顺序，单位：rad）
class EulerAngleConverter {
public:
    // 输入：Eigen四元数，输出：Roll(X)/Pitch(Y)/Yaw(Z) 欧拉角（rad）
    static std::tuple<double, double, double> quatToEuler(const Eigen::Quaterniond& quat) {
        Eigen::Matrix3d rot_mat = quat.toRotationMatrix();
        double roll, pitch, yaw;

        // 提取Roll（X轴）
        roll = atan2(rot_mat(2, 1), rot_mat(2, 2));

        // 提取Pitch（Y轴）
        double pitch_sin = -rot_mat(2, 0);
        double pitch_cos = sqrt(rot_mat(0, 0)*rot_mat(0, 0) + rot_mat(1, 0)*rot_mat(1, 0));
        pitch = atan2(pitch_sin, pitch_cos);

        // 提取Yaw（Z轴）
        yaw = atan2(rot_mat(1, 0), rot_mat(0, 0));

        // 规范化欧拉角（限制在[-π, π]，避免跳变）
        roll = normalizeEuler(roll);
        pitch = normalizeEuler(pitch);
        yaw = normalizeEuler(yaw);

        return std::make_tuple(roll, pitch, yaw);
    }

private:
    // 欧拉角规范化（消除跳变，保证帧间变化连续性）
    static double normalizeEuler(double angle) {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    }
};
// 细化自由度噪声过滤器（针对欧拉角数据）—— 完整定义，无缺失
class DegreeNoiseFilter {
private:
    int WINDOW_SIZE = 7; // 滑动窗口大小，可配置
    // 每个细化自由度独立缓存欧拉角滑动窗口
    std::unordered_map<ArmDegreeOfFreedom, std::deque<double>> euler_window_map;

    // 滑动平均滤波（针对单个自由度的欧拉角数据）
    double smoothEuler(const ArmDegreeOfFreedom& dof, double curr_euler) {
        auto& window = euler_window_map[dof];

        // 1. 加入当前帧欧拉角数据
        window.push_back(curr_euler);

        // 2. 保持窗口大小（超出删除最旧数据）
        if (window.size() > WINDOW_SIZE) {
            window.pop_front();
        }

        // 3. 计算窗口内平均值（平滑高频抖动）
        double smooth_euler = 0.0;
        for (const auto& euler : window) {
            smooth_euler += euler;
        }
        smooth_euler /= static_cast<double>(window.size());

        return smooth_euler;
    }

public:
    // 对外接口：过滤单个自由度的原始欧拉角，返回平滑后的数据
    double filter(const ArmDegreeOfFreedom& dof, double raw_euler) {
        return smoothEuler(dof, raw_euler);
    }

    // 重置过滤器（清空所有窗口缓存）
    void reset() {
        euler_window_map.clear();
    }

    // 调整滑动窗口大小
    void setWindowSize(int window_size) {
        if (window_size >= 3) {
            euler_window_map.clear(); // 清空旧窗口，适配新大小
            WINDOW_SIZE = window_size;
        }
    }
};

// 手臂细化自由度运动分析器（核心类）
class ArmDegreeMotionAnalyzer {
private:
    enum class ArmJoint {
            LEFT_SHOULDER,
            RIGHT_SHOULDER,
            LEFT_ELBOW,
            RIGHT_ELBOW,
            LEFT_WRIST,
            RIGHT_WRIST
        };

    DegreeNoiseFilter noise_filter;  // 细化自由度过滤器
    double frame_interval;          // 帧间隔时间（s）

    // 缓存：每个细化自由度上一帧的平滑欧拉角
    std::unordered_map<ArmDegreeOfFreedom, double> last_smooth_eulers;

    // 缓存：关节整体位姿（用于分解欧拉角）
    std::unordered_map<ArmJoint, JointPose> last_joint_poses;

    // 关节枚举（辅助：关联整体位姿与细化自由度）
    
    // 核心映射：关节+旋转轴 → 细化自由度
    ArmDegreeOfFreedom mapJointToDegree(ArmJoint joint, const std::string& rot_axis) {
        if (joint == ArmJoint::LEFT_SHOULDER) {
            if (rot_axis == "Pitch") return ArmDegreeOfFreedom::LEFT_SHOULDER_PITCH;
            if (rot_axis == "Roll") return ArmDegreeOfFreedom::LEFT_SHOULDER_ROLL;
            if (rot_axis == "Yaw") return ArmDegreeOfFreedom::LEFT_SHOULDER_YAW;
        } else if (joint == ArmJoint::RIGHT_SHOULDER) {
            if (rot_axis == "Pitch") return ArmDegreeOfFreedom::RIGHT_SHOULDER_PITCH;
            if (rot_axis == "Roll") return ArmDegreeOfFreedom::RIGHT_SHOULDER_ROLL;
            if (rot_axis == "Yaw") return ArmDegreeOfFreedom::RIGHT_SHOULDER_YAW;
        } else if (joint == ArmJoint::LEFT_ELBOW) {
            if (rot_axis == "Pitch") return ArmDegreeOfFreedom::LEFT_ELBOW_PITCH;
        } else if (joint == ArmJoint::RIGHT_ELBOW) {
            if (rot_axis == "Pitch") return ArmDegreeOfFreedom::RIGHT_ELBOW_PITCH;
        } else if (joint == ArmJoint::LEFT_WRIST) {
            if (rot_axis == "Pitch") return ArmDegreeOfFreedom::LEFT_WRIST_PITCH;
            if (rot_axis == "Roll") return ArmDegreeOfFreedom::LEFT_WRIST_ROLL;
            if (rot_axis == "Yaw") return ArmDegreeOfFreedom::LEFT_WRIST_YAW;
        } else if (joint == ArmJoint::RIGHT_WRIST) {
            if (rot_axis == "Pitch") return ArmDegreeOfFreedom::RIGHT_WRIST_PITCH;
            if (rot_axis == "Roll") return ArmDegreeOfFreedom::RIGHT_WRIST_ROLL;
            if (rot_axis == "Yaw") return ArmDegreeOfFreedom::RIGHT_WRIST_YAW;
        }
        throw std::invalid_argument("无效的关节-旋转轴映射");
    }

    // 计算单个自由度帧间旋转弧度（平滑欧拉角差值）
    double calcRotationRadian(double last_euler, double curr_euler) {
        // 计算欧拉角差值（考虑规范化，避免-π→π的跳变导致差值异常）
        double diff = curr_euler - last_euler;
        diff = normalizeEuler(diff);
        return fabs(diff); // 弧度取绝对值，反映变化幅度
    }

    // 计算角速度（旋转弧度 / 帧间隔）
    double calcAngularVelocity(double rotation_radian) {
        return rotation_radian / frame_interval;
    }

    // 欧拉角规范化（与转换器保持一致）
    double normalizeEuler(double angle) {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    }

public:
    // 构造函数（初始化帧率，默认60帧）
    ArmDegreeMotionAnalyzer(double frame_rate = 120.0) {
        frame_interval = (frame_rate > 0) ? 1.0 / frame_rate : 1.0 / 60.0;
    }

    // 对外核心接口1：分析单个关节的所有细化自由度（推荐）
    std::unordered_map<ArmDegreeOfFreedom, DegreeMotionResult> analyzeJoint(
        ArmJoint joint, const JointPose& raw_pose) 
    {
        std::unordered_map<ArmDegreeOfFreedom, DegreeMotionResult> result_map;

        // 1. 四元数转欧拉角（Roll/Pitch/Yaw）
        Eigen::Quaterniond quat = raw_pose.toEigenQuaternion();
        auto [roll, pitch, yaw] = EulerAngleConverter::quatToEuler(quat);

        // 2. 定义当前关节需要分析的自由度列表
        std::vector<std::pair<std::string, double>> dof_list;
        if (joint == ArmJoint::LEFT_SHOULDER || joint == ArmJoint::RIGHT_SHOULDER) {
            dof_list = {{"Roll", roll}, {"Pitch", pitch}, {"Yaw", yaw}};
        } else if (joint == ArmJoint::LEFT_ELBOW || joint == ArmJoint::RIGHT_ELBOW) {
            dof_list = {{"Pitch", pitch}}; // 肘部仅保留俯仰
        } else if (joint == ArmJoint::LEFT_WRIST || joint == ArmJoint::RIGHT_WRIST) {
            dof_list = {{"Roll", roll}, {"Pitch", pitch}, {"Yaw", yaw}};
        }

        // 3. 逐自由度分析
        for (auto& [axis, raw_euler] : dof_list) {
            ArmDegreeOfFreedom dof = mapJointToDegree(joint, axis);
            DegreeMotionResult result;

            // 4. 噪声过滤，得到平滑欧拉角
            result.smooth_euler = noise_filter.filter(dof, raw_euler);

            // 5. 计算帧间运动参数（有上一帧数据才计算）
            auto last_it = last_smooth_eulers.find(dof);
            if (last_it != last_smooth_eulers.end()) {
                double last_euler = last_it->second;
                result.rotation_radian = calcRotationRadian(last_euler, result.smooth_euler);
                result.rotation_degree = result.rotation_radian * 180.0 / M_PI;
                result.angular_velocity = calcAngularVelocity(result.rotation_radian);
            }

            // 6. 缓存当前帧平滑欧拉角
            last_smooth_eulers[dof] = result.smooth_euler;

            // 7. 存入结果映射
            result_map[dof] = result;
        }

        return result_map;
    }

    // 对外核心接口2：分析单个细化自由度（按需使用）
    DegreeMotionResult analyzeSingleDegree(
        ArmDegreeOfFreedom dof, const JointPose& raw_pose
    ) {
        DegreeMotionResult result;

        // 1. 四元数转欧拉角，提取对应轴数据
        Eigen::Quaterniond quat = raw_pose.toEigenQuaternion();
        auto [roll, pitch, yaw] = EulerAngleConverter::quatToEuler(quat);
        double raw_euler = 0.0;

        if (dof == ArmDegreeOfFreedom::LEFT_SHOULDER_ROLL || dof == ArmDegreeOfFreedom::RIGHT_SHOULDER_ROLL ||
            dof == ArmDegreeOfFreedom::LEFT_WRIST_ROLL || dof == ArmDegreeOfFreedom::RIGHT_WRIST_ROLL) {
            raw_euler = roll;
        } else if (dof == ArmDegreeOfFreedom::LEFT_SHOULDER_PITCH || dof == ArmDegreeOfFreedom::RIGHT_SHOULDER_PITCH ||
                   dof == ArmDegreeOfFreedom::LEFT_ELBOW_PITCH || dof == ArmDegreeOfFreedom::RIGHT_ELBOW_PITCH ||
                   dof == ArmDegreeOfFreedom::LEFT_WRIST_PITCH || dof == ArmDegreeOfFreedom::RIGHT_WRIST_PITCH) {
            raw_euler = pitch;
        } else if (dof == ArmDegreeOfFreedom::LEFT_SHOULDER_YAW || dof == ArmDegreeOfFreedom::RIGHT_SHOULDER_YAW ||
                   dof == ArmDegreeOfFreedom::LEFT_WRIST_YAW || dof == ArmDegreeOfFreedom::RIGHT_WRIST_YAW) {
            raw_euler = yaw;
        }

        // 2. 噪声过滤
        result.smooth_euler = noise_filter.filter(dof, raw_euler);

        // 3. 计算运动参数
        auto last_it = last_smooth_eulers.find(dof);
        if (last_it != last_smooth_eulers.end()) {
            double last_euler = last_it->second;
            result.rotation_radian = calcRotationRadian(last_euler, result.smooth_euler);
            result.rotation_degree = result.rotation_radian * 180.0 / M_PI;
            result.angular_velocity = calcAngularVelocity(result.rotation_radian);
        }

        // 4. 缓存数据
        last_smooth_eulers[dof] = result.smooth_euler;

        return result;
    }

    // 重置分析器
    void reset() {
        noise_filter.reset();
        last_smooth_eulers.clear();
    }

    // 调整帧率
    void setFrameRate(double frame_rate) {
        if (frame_rate > 0) {
            frame_interval = 1.0 / frame_rate;
        }
    }

    
};
