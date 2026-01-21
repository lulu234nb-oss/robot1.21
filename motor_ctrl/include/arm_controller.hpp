#define _USE_MATH_DEFINES  // 必须在包含<cmath>前定义，确保M_PI可用
#include <vector>
#include <string>
#include <fmt/core.h>
#include <cmath>

// ===================== 辅助函数：参数限幅+单位转换 =====================
/**
 * @brief 通用参数限幅函数（模板化，支持多种数值类型）
 * @param value 待限幅的原始值
 * @param min_val 最小值（下限）
 * @param max_val 最大值（上限）
 * @return 限幅后的合规值
 */
template <typename T>
T clampValue(T value, T min_val, T max_val) {
    if (value > max_val) return max_val;
    if (value < min_val) return min_val;
    return value;
}

/**
 * @brief 角度转弧度（constexpr修饰，支持编译期计算，满足constexpr常量初始化）
 * @param angle 角度值（°）
 * @return 弧度值（rad）
 */
constexpr float angleToRad(float angle) {
    return angle * M_PI / 180.0f;
}

// ===================== 2. 核心常量定义（补充完整左右臂关节参数） =====================
/**
 * @brief 关节ID定义（完全沿用，无修改）
 */
namespace MotorID {
    // 头部关节（00 + ID）
    constexpr uint16_t MOTOR_HEAD_1 = 1;
    constexpr uint16_t MOTOR_HEAD_2 = 2;
    constexpr uint16_t MOTOR_HEAD_3 = 3;

    // 左臂关节（10 + ID）- 对应用户提供的左臂7个关节
    constexpr uint16_t MOTOR_ARM_LEFT_1 = 11;  // 左肩关节俯仰
    constexpr uint16_t MOTOR_ARM_LEFT_2 = 12;  // 左肩关节翻滚
    constexpr uint16_t MOTOR_ARM_LEFT_3 = 13;  // 左肩关节偏航
    constexpr uint16_t MOTOR_ARM_LEFT_4 = 14;  // 左肘关节俯仰
    constexpr uint16_t MOTOR_ARM_LEFT_5 = 15;  // 左腕关节偏航
    constexpr uint16_t MOTOR_ARM_LEFT_6 = 16;  // 左腕关节俯仰
    constexpr uint16_t MOTOR_ARM_LEFT_7 = 17;  // 左腕关节翻滚

    // 右臂关节（20 + ID）- 对应用户提供的右臂7个关节
    constexpr uint16_t MOTOR_ARM_RIGHT_1 = 21; // 右肩关节俯仰
    constexpr uint16_t MOTOR_ARM_RIGHT_2 = 22; // 右肩关节翻滚
    constexpr uint16_t MOTOR_ARM_RIGHT_3 = 23; // 右肩关节偏航
    constexpr uint16_t MOTOR_ARM_RIGHT_4 = 24; // 右肘关节俯仰
    constexpr uint16_t MOTOR_ARM_RIGHT_5 = 25; // 右腕关节偏航
    constexpr uint16_t MOTOR_ARM_RIGHT_6 = 26; // 右腕关节俯仰
    constexpr uint16_t MOTOR_ARM_RIGHT_7 = 27; // 右腕关节翻滚

    // 夹爪关节
    constexpr uint16_t MOTOR_GRIPPER_LEFT = 18;
    constexpr uint16_t MOTOR_GRIPPER_RIGHT = 28;
}

/**
 * @brief 控制接口话题名称（无修改，保持原有）
 */
// 补充：ROS2命令固定常量（与TopicName命名规范保持一致，集中管理硬编码片段）
namespace Ros2CmdConfig {
    // ROS2话题发布基础命令
    constexpr const char* CMD_PREFIX = "ros2 topic pub";
    // 发布模式：仅发布一次（等价于-1，可读性更强，统一使用--once）
    constexpr const char* PUB_MODE_ONCE = "--once";
    
    // ROS2消息类型（对应原有命令中的msg类型，消除硬编码，与TopicName配套使用）
    constexpr const char* MSG_TYPE_CMD_SET_MOTOR_POSITION = "bodyctrl_msgs/msg/CmdSetMotorPosition";
    constexpr const char* MSG_TYPE_CMD_MOTOR_CTRL = "bodyctrl_msgs/msg/CmdMotorCtrl";
    constexpr const char* MSG_TYPE_CMD_SET_MOTOR_SPEED = "bodyctrl_msgs/msg/CmdSetMotorSpeed";
    constexpr const char* MSG_TYPE_CMD_SET_MOTOR_CUR_TOR = "bodyctrl_msgs/msg/CmdSetMotorCurTor";
    constexpr const char* MSG_TYPE_STD_STRING = "std_msgs/msg/String";
    constexpr const char* MSG_TYPE_SENSOR_JOINT_STATE = "sensor_msgs/msg/JointState";
}

namespace TopicName {
    // 双臂关节控制话题
    constexpr const char* ARM_CMD_POS = "/arm/cmd_pos";         // 位置模式
    constexpr const char* ARM_CMD_CTRL = "/arm/cmd_ctrl";       // 力位混合模式
    constexpr const char* ARM_CMD_VEL = "/arm/cmd_vel";         // 速度模式
    constexpr const char* ARM_CMD_CURRENT = "/arm/cmd_current"; // 电流模式
    constexpr const char* ARM_CMD_SET_ZERO = "/arm/cmd_set_zero"; // 关节标零

    // 头部关节控制话题
    constexpr const char* HEAD_CMD_POS = "/head/cmd_pos";       // 位置模式
    constexpr const char* HEAD_CMD_CTRL = "/head/cmd_ctrl";     // 力位混合模式
    constexpr const char* HEAD_CMD_VEL = "/head/cmd_vel";       // 速度模式
    constexpr const char* HEAD_CMD_SET_ZERO = "/head/cmd_set_zero"; // 关节标零

    // 状态获取话题
    constexpr const char* ARM_STATUS = "/arm/status";                   // 双臂关节状态
    constexpr const char* HEAD_STATUS = "/head/status";                 // 头部关节状态
    constexpr const char* MOTOR_TEMPERATURE_STATUS = "/head/motor_status"; // 关节温度状态
    constexpr const char* GRIPPER_LEFT_STATUS = "/inspire_gripper/left_status"; // 左夹爪状态
    constexpr const char* GRIPPER_RIGHT_STATUS = "/inspire_gripper/right_status"; // 右夹爪状态
    constexpr const char* GRIPPER_LEFT_ERROR = "/inspire_gripper/left_error"; // 左夹爪错误码
    constexpr const char* GRIPPER_RIGHT_ERROR = "/inspire_gripper/right_error"; // 右夹爪错误码

    // 夹爪控制话题
    constexpr const char* GRIPPER_LEFT_CMD = "/inspire_gripper/left_command"; // 左夹爪控制
    constexpr const char* GRIPPER_RIGHT_CMD = "/inspire_gripper/right_command"; // 右夹爪控制
    constexpr const char* GRIPPER_SET_MODE_CMD = "/inspire_gripper/set_catch_mode_command"; // 夹爪模式设置
    constexpr const char* GRIPPER_CLEAR_ERROR_CMD = "/inspire_gripper/clear_error_command"; // 夹爪错误清除
}

/**
 * @brief 错误码定义（无修改，保持原有）
 */
namespace ErrorCode {
    // 通用关节错误码
    constexpr uint32_t DEVICE_OFFLINE = 33072;    // 设备掉线
    constexpr uint32_t JOINT_POS_LIMIT = 33073;   // 关节位置超限
    constexpr uint32_t MOTOR_OVERHEAT = 1;        // 关节电机过温
    constexpr uint32_t OVER_CURRENT = 2;          // 过流
    constexpr uint32_t LOW_VOLTAGE = 3;           // 电压过低
    constexpr uint32_t MOS_OVERHEAT = 4;          // 关节mos过温
    constexpr uint32_t STALL = 5;                 // 堵转
    constexpr uint32_t HIGH_VOLTAGE = 6;          // 电压过高
    constexpr uint32_t PHASE_LOSS = 7;            // 缺相
    constexpr uint32_t ENCODER_ERROR = 8;         // 编码器错误

    // 夹爪错误码
    constexpr uint32_t GRIPPER_NO_ERROR = 0;      // 没有错误
    constexpr uint32_t GRIPPER_OPEN_MAX = 1;      // 夹爪张开到最大且停止
    constexpr uint32_t GRIPPER_CLOSE_MIN = 2;     // 夹爪闭合到最小且停止
    constexpr uint32_t GRIPPER_STOPPED = 3;       // 夹爪停止
    constexpr uint32_t GRIPPER_GRABBING = 4;      // 夹爪正在夹取
    constexpr uint32_t GRIPPER_OPENING = 5;       // 夹爪正在张开
    constexpr uint32_t GRIPPER_GRAB_STOPPED = 6;  // 夹爪夹到物体停止
    constexpr uint32_t GRIPPER_STALL = 11;        // 堵转故障
    constexpr uint32_t GRIPPER_OVERHEAT = 12;     // 过温故障
    constexpr uint32_t GRIPPER_OVER_CURRENT = 13; // 过流故障
    constexpr uint32_t GRIPPER_COMM_ERROR = 14;   // 内部通讯故障
    constexpr uint32_t GRIPPER_UNKNOWN_ERROR = 15;// 未知错误
}

/**
 * @brief SDK配置路径常量（无修改，保持原有）
 */
namespace SDKConfigPath {
    constexpr const char* GLOBAL_PARAM_DIR = "/home/ubuntu/data/param"; // 全局配置参数路径
    constexpr const char* ROS2_CONFIG_FILE = "/home/ubuntu/data/param/ros2_config.txt"; // 配置参数文件
    constexpr const char* ROS2_SETUP_FILE = "/home/ubuntu/data/param/ros2_setup.bash"; // 环境变量脚本
    constexpr const char* U2C_SN_FILE = "/home/ubuntu/data/param/u2c_sn.yaml"; // 本体通讯节点SN配置
    constexpr const char* LITTLE_ARM_SN_FILE = "/home/ubuntu/data/param/little_arm_u2c_sn.yaml"; // 同构臂SN配置
    constexpr const char* DDS_PROFILE_FILE = "/home/ubuntu/data/param/dds_profile.xml"; // DDS配置文件
}

/**
 * @brief 关节专属参数结构体（存储每个关节的精准校验参数）
 * @note 对应用户提供的左右臂各7个关节的详细参数
 */
struct JointParam {
    float min_angle_rad;  // 最小活动角度（rad）
    float max_angle_rad;  // 最大活动角度（rad）
    float max_speed;      // 最大允许速度（rad/s）
    float kp_min;         // Kp最小值（通用0）
    float kp_max;         // Kp最大值（通用2000）
    float kd_min;         // Kd最小值（通用0）
    float kd_max;         // Kd最大值（通用300）
};

/**
 * @brief 完整的关节参数常量（左右臂各7个关节，精准映射）
 * @note 所有角度已转换为rad，速度为用户提供的精准值，Kp/Kd遵循用户要求（0~2000/0~300）
 */
namespace ArmJointParam {
    // 通用控制参数（所有关节一致）
    constexpr float KP_COMMON_MIN = 0.0f;
    constexpr float KP_COMMON_MAX = 2000.0f;
    constexpr float KD_COMMON_MIN = 0.0f;
    constexpr float KD_COMMON_MAX = 300.0f;

    // ===================== 左臂关节（11~17）精准参数 =====================
    constexpr JointParam LEFT_SHOULDER_PITCH = {
        angleToRad(-170.0f),  // 最小角度：-170°
        angleToRad(170.0f),   // 最大角度：+170°
        3.207f,               // 最大速度：3.207 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam LEFT_SHOULDER_ROLL = {
        angleToRad(-15.0f),   // 最小角度：-15°
        angleToRad(150.0f),   // 最大角度：+150°
        3.37f,                // 最大速度：3.37 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam LEFT_SHOULDER_YAW = {
        angleToRad(-170.0f),  // 最小角度：-170°
        angleToRad(170.0f),   // 最大角度：+170°
        2.43f,                // 最大速度：2.43 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam LEFT_ELBOW_PITCH = {
        angleToRad(-150.0f),  // 最小角度：-150°
        angleToRad(15.0f),    // 最大角度：+15°
        2.43f,                // 最大速度：2.43 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam LEFT_WRIST_YAW = {
        angleToRad(-170.0f),  // 最小角度：-170°
        angleToRad(170.0f),   // 最大角度：+170°
        1.71f,                // 最大速度：1.71 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam LEFT_WRIST_PITCH = {
        angleToRad(-45.0f),   // 最小角度：-45°
        angleToRad(60.0f),    // 最大角度：+60°
        2.16f,                // 最大速度：2.16 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam LEFT_WRIST_ROLL = {
        angleToRad(-95.0f),   // 最小角度：-95°
        angleToRad(75.0f),    // 最大角度：+75°
        2.16f,                // 最大速度：2.16 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    // ===================== 右臂关节（21~27）精准参数 =====================
    constexpr JointParam RIGHT_SHOULDER_PITCH = {
        angleToRad(-170.0f),  // 最小角度：-170°
        angleToRad(170.0f),   // 最大角度：+170°
        3.207f,               // 最大速度：3.207 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam RIGHT_SHOULDER_ROLL = {
        angleToRad(-150.0f),  // 最小角度：-150°（注意：与左臂相反）
        angleToRad(15.0f),    // 最大角度：+15°（注意：与左臂相反）
        3.37f,                // 最大速度：3.37 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam RIGHT_SHOULDER_YAW = {
        angleToRad(-170.0f),  // 最小角度：-170°
        angleToRad(170.0f),   // 最大角度：+170°
        2.43f,                // 最大速度：2.43 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam RIGHT_ELBOW_PITCH = {
        angleToRad(-150.0f),  // 最小角度：-150°
        angleToRad(15.0f),    // 最大角度：+15°
        2.43f,                // 最大速度：2.43 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam RIGHT_WRIST_YAW = {
        angleToRad(-170.0f),  // 最小角度：-170°
        angleToRad(170.0f),   // 最大角度：+170°
        1.71f,                // 最大速度：1.71 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam RIGHT_WRIST_PITCH = {
        angleToRad(-45.0f),   // 最小角度：-45°
        angleToRad(60.0f),    // 最大角度：+60°
        2.16f,                // 最大速度：2.16 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    constexpr JointParam RIGHT_WRIST_ROLL = {
        angleToRad(-75.0f),   // 最小角度：-75°（注意：与左臂相反）
        angleToRad(95.0f),    // 最大角度：+95°（注意：与左臂相反）
        2.16f,                // 最大速度：2.16 rad/s
        KP_COMMON_MIN,
        KP_COMMON_MAX,
        KD_COMMON_MIN,
        KD_COMMON_MAX
    };

    // ===================== 辅助：根据关节ID获取对应参数 =====================
    constexpr JointParam getJointParam(uint16_t joint_id) {
        switch (joint_id) {
            // 左臂关节
            case MotorID::MOTOR_ARM_LEFT_1:  return LEFT_SHOULDER_PITCH;
            case MotorID::MOTOR_ARM_LEFT_2:  return LEFT_SHOULDER_ROLL;
            case MotorID::MOTOR_ARM_LEFT_3:  return LEFT_SHOULDER_YAW;
            case MotorID::MOTOR_ARM_LEFT_4:  return LEFT_ELBOW_PITCH;
            case MotorID::MOTOR_ARM_LEFT_5:  return LEFT_WRIST_YAW;
            case MotorID::MOTOR_ARM_LEFT_6:  return LEFT_WRIST_PITCH;
            case MotorID::MOTOR_ARM_LEFT_7:  return LEFT_WRIST_ROLL;

            // 右臂关节
            case MotorID::MOTOR_ARM_RIGHT_1: return RIGHT_SHOULDER_PITCH;
            case MotorID::MOTOR_ARM_RIGHT_2: return RIGHT_SHOULDER_ROLL;
            case MotorID::MOTOR_ARM_RIGHT_3: return RIGHT_SHOULDER_YAW;
            case MotorID::MOTOR_ARM_RIGHT_4: return RIGHT_ELBOW_PITCH;
            case MotorID::MOTOR_ARM_RIGHT_5: return RIGHT_WRIST_YAW;
            case MotorID::MOTOR_ARM_RIGHT_6: return RIGHT_WRIST_PITCH;
            case MotorID::MOTOR_ARM_RIGHT_7: return RIGHT_WRIST_ROLL;

            // 默认参数（未知关节，使用保守范围）
            default: return {angleToRad(-180.0f), angleToRad(180.0f), 2.0f, KP_COMMON_MIN, KP_COMMON_MAX, KD_COMMON_MIN, KD_COMMON_MAX};
        }
    }
}

/**
 * @brief 通用参数限幅常量（夹爪等，无修改）
 */
namespace CommonLimit {
    constexpr float CURRENT_MAX = 10.0f;  // 关节最大电流（A）
    constexpr float CURRENT_MIN = 0.0f;   // 关节最小电流（A）
    constexpr float GRIPPER_MAX = 100.0f; // 夹爪参数上限（百分比）
    constexpr float GRIPPER_MIN = 0.0f;   // 夹爪参数下限（百分比）
}
