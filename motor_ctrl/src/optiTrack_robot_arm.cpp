#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <map>
#include <sstream>
#include <cmath>
#include <iomanip>
#include <stdexcept>
#include <algorithm>

using namespace std;

// -------------------------- 配置参数（适配arm_ciip_002.csv） --------------------------
// 1. 表头结构配置（关键：表头共6行，数据从第7行开始）
const int HEADER_TOTAL_LINES = 6;  // Type(3)+Name(4)+ID(5)+属性(6)+列名(7) → 共6行表头
const int DATA_START_ROW = HEADER_TOTAL_LINES + 2; // 跳过格式行(1)+空行(2)，数据从第7行开始
const int DATA_START_COL = 2;      // 前2列：Frame、Time (Seconds)

// 2. 骨骼数据配置（关键：列顺序为Position→Rotation）
const int COLS_PER_BONE = 7;
// 列索引对应关系：0=PosX,1=PosY,2=PosZ,3=RotX,4=RotY,5=RotZ,6=RotW
const int POS_X_IDX = 0;
const int POS_Y_IDX = 1;
const int POS_Z_IDX = 2;
const int ROT_X_IDX = 3;
const int ROT_Y_IDX = 4;
const int ROT_Z_IDX = 5;
const int ROT_W_IDX = 6;

// 3. 运动参数
const double CAPTURE_FPS = 120.0;
const double FRAME_INTERVAL = 1.0 / CAPTURE_FPS;
const string LENGTH_UNIT = "Meters";
const double RAD_TO_DEG = 180.0 / M_PI;

// -------------------------- 辅助工具函数 --------------------------
// 1. 清理字符串（去除空格、引号）
string trim(const string& str) {
    size_t start = str.find_first_not_of(" \t\"");
    size_t end = str.find_last_not_of(" \t\"");
    return (start == string::npos || end == string::npos) ? "" : str.substr(start, end - start + 1);
}

// 2. 鲁棒分割CSV行（支持带引号字段）
vector<string> splitCsvLine(const string& line) {
    vector<string> res;
    string temp;
    bool inQuotes = false;

    for (char c : line) {
        if (c == '"') {
            inQuotes = !inQuotes;
        } else if (c == ',' && !inQuotes) {
            res.push_back(trim(temp));
            temp.clear();
        } else {
            temp += c;
        }
    }
    res.push_back(trim(temp));
    return res;
}

// 3. 浮点数格式化
template <typename T>
string to_str(const T& val, int prec = 2) {
    stringstream ss;
    ss << fixed << setprecision(prec) << val;
    return ss.str();
}

// -------------------------- 数据结构 --------------------------
struct BoneData {
    // 位置（米）
    double posX = 0.0, posY = 0.0, posZ = 0.0;
    // 四元数
    double rotX = 0.0, rotY = 0.0, rotZ = 0.0, rotW = 0.0;
    // 欧拉角（度）
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    // 相对初始帧变化（度）
    double dRoll = 0.0, dPitch = 0.0, dYaw = 0.0;
};

struct FrameData {
    int frame = 0;
    double time = 0.0;
    map<string, BoneData> bones; // 骨骼名→数据
};

// -------------------------- 核心辅助函数 --------------------------
// 1. 解析多层表头，构建骨骼→列索引映射
map<string, vector<int>> parseHeader(ifstream& file) {
    map<string, vector<int>> boneColMap;
    vector<string> headerLines;

    // 步骤1：跳过前2行（格式版本+空行）
    string dummy;
    getline(file, dummy); // 第1行：Format Version...
    getline(file, dummy); // 第2行：空行

    // 步骤2：读取6行表头（Type→Name→ID→属性→列名）
    for (int i = 0; i < HEADER_TOTAL_LINES; ++i) {
        string line;
        if (!getline(file, line)) {
            throw runtime_error("表头行数不足，格式异常");
        }
        headerLines.push_back(line);
    }

    // 步骤3：提取关键行（Name行：骨骼名；列名行：确认数据列）
    vector<string> nameLine = splitCsvLine(headerLines[1]); // 第4行：Name（索引1）
    vector<string> colNameLine = splitCsvLine(headerLines[4]); // 第7行：列名X/Y/Z（索引4）

    // 步骤4：遍历骨骼列，构建映射（从DATA_START_COL开始）
    for (int col = DATA_START_COL; col < nameLine.size(); ) {
        string boneName = nameLine[col];
        if (boneName.empty() || boneName == "Name") {
            col++;
            continue;
        }

        // 提取该骨骼的7列索引
        vector<int> cols;
        bool valid = true;
        for (int i = 0; i < COLS_PER_BONE; ++i) {
            if (col + i >= nameLine.size()) {
                valid = false;
                break;
            }
            cols.push_back(col + i);
        }

        if (valid) {
            boneColMap[boneName] = cols;
            cout << "识别骨骼：" << boneName << " → 列索引：";
            for (int c : cols) cout << c << " ";
            cout << endl;
        }

        col += COLS_PER_BONE; // 跳到下一个骨骼
    }

    if (boneColMap.empty()) {
        throw runtime_error("未识别到任何骨骼列");
    }
    return boneColMap;
}

// 2. 四元数转欧拉角（适配右手坐标系）
void quatToEuler(double x, double y, double z, double w, double& roll, double& pitch, double& yaw) {
    double norm = sqrt(x*x + y*y + z*z + w*w);
    if (norm < 1e-6) {
        roll = pitch = yaw = 0.0;
        return;
    }
    x /= norm; y /= norm; z /= norm; w /= norm;

    // Roll (X轴)
    double sinr = 2.0 * (w*x + y*z);
    double cosr = 1.0 - 2.0 * (x*x + y*y);
    roll = atan2(sinr, cosr) * RAD_TO_DEG;

    // Pitch (Y轴)
    double sinp = 2.0 * (w*y - z*x);
    pitch = (fabs(sinp) >= 1.0) ? copysign(M_PI/2, sinp)*RAD_TO_DEG : asin(sinp)*RAD_TO_DEG;

    // Yaw (Z轴)
    double siny = 2.0 * (w*z + x*y);
    double cosy = 1.0 - 2.0 * (y*y + z*z);
    yaw = atan2(siny, cosy) * RAD_TO_DEG;
}

// -------------------------- 核心业务函数 --------------------------
// 1. 解析CSV数据
vector<FrameData> parseCsv(const string& csvPath) {
    vector<FrameData> frames;
    ifstream file(csvPath);
    if (!file.is_open()) {
        throw runtime_error("无法打开文件：" + csvPath);
    }

    // 解析表头，获取骨骼列映射
    map<string, vector<int>> boneCols = parseHeader(file);

    // 读取数据行
    string line;
    while (getline(file, line)) {
        if (line.empty()) continue;
        vector<string> cols = splitCsvLine(line);
        if (cols.size() < DATA_START_COL + COLS_PER_BONE) continue;

        // 提取帧号和时间戳
        FrameData frame;
        try {
            frame.frame = stoi(cols[0]);
            frame.time = stod(cols[1]);
        } catch (...) {
            continue; // 跳过非数据行
        }

        // 解析每个骨骼数据
        for (const auto& [boneName, colIndices] : boneCols) {
            BoneData bone;
            bool valid = true;

            // 按arm_ciip_002的列顺序提取（Position→Rotation）
            try {
                bone.posX = stod(cols[colIndices[POS_X_IDX]]);
                bone.posY = stod(cols[colIndices[POS_Y_IDX]]);
                bone.posZ = stod(cols[colIndices[POS_Z_IDX]]);
                bone.rotX = stod(cols[colIndices[ROT_X_IDX]]);
                bone.rotY = stod(cols[colIndices[ROT_Y_IDX]]);
                bone.rotZ = stod(cols[colIndices[ROT_Z_IDX]]);
                bone.rotW = stod(cols[colIndices[ROT_W_IDX]]);
            } catch (...) {
                valid = false;
            }

            if (valid) {
                // 四元数转欧拉角
                quatToEuler(bone.rotX, bone.rotY, bone.rotZ, bone.rotW,
                            bone.roll, bone.pitch, bone.yaw);
                frame.bones[boneName] = bone;
            }
        }

        if (!frame.bones.empty()) {
            frames.push_back(frame);
        }
    }

    file.close();
    cout << "\n解析完成：共" << frames.size() << "帧有效数据" << endl;
    return frames;
}

// 2. 计算相对初始帧的角度变化
void calcRelativeMotion(vector<FrameData>& frames) {
    if (frames.empty()) return;
    map<string, BoneData> initBones = frames[0].bones;

    for (auto& frame : frames) {
        for (auto& [boneName, bone] : frame.bones) {
            auto it = initBones.find(boneName);
            if (it == initBones.end()) continue;

            // 计算角度差（归一化到0~360°）
            bone.dRoll = fmod(bone.roll - it->second.roll + 360, 360);
            bone.dPitch = fmod(bone.pitch - it->second.pitch + 360, 360);
            bone.dYaw = fmod(bone.yaw - it->second.yaw + 360, 360);
        }
    }
    cout << "相对运动计算完成（基准帧：第0帧）" << endl;
}

// 3. 生成动作分析与机械臂指令日志
void generateLog(const vector<FrameData>& frames, const string& logPath = "arm_002_commands.log") {
    if (frames.empty()) return;
    ofstream log(logPath);
    if (!log.is_open()) {
        cerr << "警告：无法创建日志文件，仅控制台输出" << endl;
    }

    auto print = [&](const string& s) {
        cout << s;
        if (log.is_open()) log << s;
    };

    // 日志头部
    print("===== arm_ciip_002.csv 动作分析与机械臂指令 =====\n");
    print("帧率：" + to_str(CAPTURE_FPS) + "FPS | 单位：" + LENGTH_UNIT + "\n");
    print("动作阈值：1.0°（角度变化小于阈值视为无动作）\n\n");

    // 输出关键帧（每20帧输出一次，避免冗余）
    for (size_t i = 0; i < frames.size(); i += 20) {
        const auto& frame = frames[i];
        print("--- 帧号：" + to_str(frame.frame) + " | 时间：" + to_str(frame.time, 3) + "s ---\n");

        for (const auto& [boneName, bone] : frame.bones) {
            // 筛选手臂骨骼（LShoulder/LUArm/LFArm/LHand/RShoulder/RUArm/RFArm/RHand）
            if (boneName.find("Shoulder") == string::npos && 
                boneName.find("Arm") == string::npos && 
                boneName.find("Hand") == string::npos) {
                continue;
            }

            print("【" + boneName + "】\n");
            print("  位置：X=" + to_str(bone.posX, 3) + " Y=" + to_str(bone.posY, 3) + " Z=" + to_str(bone.posZ, 3) + "\n");
            print("  姿态：Roll=" + to_str(bone.roll) + "° Pitch=" + to_str(bone.pitch) + "° Yaw=" + to_str(bone.yaw) + "°\n");
            print("  相对变化：ΔRoll=" + to_str(bone.dRoll) + "° ΔPitch=" + to_str(bone.dPitch) + "° ΔYaw=" + to_str(bone.dYaw) + "°\n");

            // 动作语义判断
            string action = "  动作：";
            string cmd = "  机械臂指令：";
            bool hasAction = false;

            // 肩关节（Shoulder）：外展/内收（Yaw）、前屈/后伸（Pitch）
            if (boneName.find("Shoulder") != string::npos) {
                if (bone.dYaw > 1.0 || bone.dYaw < 359.0) {
                    string dir = (bone.dYaw < 180) ? "外展" : "内收";
                    double angle = (bone.dYaw < 180) ? bone.dYaw : 360 - bone.dYaw;
                    action += dir + to_str(angle) + "°；";
                    cmd += (boneName[0] == 'L' ? "左肩关节" : "右肩关节") + dir + to_str(angle) + "°；";
                    hasAction = true;
                }
                if (bone.dPitch > 1.0 || bone.dPitch < 359.0) {
                    string dir = (bone.dPitch < 180) ? "前屈" : "后伸";
                    double angle = (bone.dPitch < 180) ? bone.dPitch : 360 - bone.dPitch;
                    action += dir + to_str(angle) + "°；";
                    cmd += (boneName[0] == 'L' ? "左肩关节" : "右肩关节") + dir + to_str(angle) + "°；";
                    hasAction = true;
                }
            }

            // 肘关节（Arm/ForeArm）：屈伸（Pitch）
            if (boneName.find("UArm") != string::npos || boneName.find("FArm") != string::npos) {
                if (bone.dPitch > 1.0 || bone.dPitch < 359.0) {
                    string dir = (bone.dPitch < 180) ? "屈肘" : "伸肘";
                    double angle = (bone.dPitch < 180) ? bone.dPitch : 360 - bone.dPitch;
                    action += dir + to_str(angle) + "°；";
                    cmd += (boneName[0] == 'L' ? "左肘关节" : "右肘关节") + dir + to_str(angle) + "°；";
                    hasAction = true;
                }
            }

            // 手腕（Hand）：摆动（Yaw）
            if (boneName.find("Hand") != string::npos) {
                if (bone.dYaw > 1.0 || bone.dYaw < 359.0) {
                    string dir = (bone.dYaw < 180) ? "右摆" : "左摆";
                    double angle = (bone.dYaw < 180) ? bone.dYaw : 360 - bone.dYaw;
                    action += dir + to_str(angle) + "°；";
                    cmd += (boneName[0] == 'L' ? "左手腕" : "右手腕") + dir + to_str(angle) + "°；";
                    hasAction = true;
                }
            }

            if (!hasAction) {
                action += "无明显动作；";
                cmd += (boneName[0] == 'L' ? "左侧" : "右侧") + boneName.substr(1) + "保持姿态；";
            }

            print(action + "\n");
            print(cmd + "\n\n");
        }
    }

    if (log.is_open()) {
        log.close();
        print("日志已保存至：" + logPath + "\n");
    }
}

// -------------------------- 主函数 --------------------------
int main() {
    try {
        // 1. 解析CSV
        vector<FrameData> frames = parseCsv("/home/ubuntu/test/motor_ctrl/data/arm_ciip_001.csv");
        // 2. 计算相对运动
        calcRelativeMotion(frames);
        // 3. 生成分析日志
        generateLog(frames);
    } catch (const exception& e) {
        cerr << "错误：" << e.what() << endl;
        return 1;
    }
    return 0;
}
