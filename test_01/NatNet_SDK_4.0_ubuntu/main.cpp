#include <iostream>
#include <thread>
#include <atomic>
#include <queue>
#include <mutex>
#include <fstream>
#include <cstdio>
#include <cstring>
#include <chrono>
#include <string>
#include <vector>
#include <algorithm>
#include <cinttypes>
#include <stdint.h>
#include <nlohmann/json.hpp>
#include "2.h"

// -------------------------- 第三方库依赖 --------------------------
// nlohmann/json 头文件（需下载放入项目目录）

using json = nlohmann::json;

// -------------------------- 全局宏定义 --------------------------
#define kDefaultConnectionType ConnectionType_Unicast
#define MAX_DISCOVERED_SERVERS 10

// -------------------------- 全局变量（线程安全） --------------------------
// NatNet线程退出标志（原子变量）
std::atomic<bool> g_natnet_running(false);
// 调试模式标志
bool g_debug_mode = false;

// NatNet 全局指令队列（主程序→NatNet线程 通信）
std::queue<char> g_natnet_cmd_queue;
std::mutex g_cmd_queue_mutex;

// NatNet SDK 全局变量（保留原有逻辑）
NatNetClient* g_pClient = nullptr;
std::vector<sNatNetDiscoveredServer> g_discoveredServers;
char g_discoveredMulticastGroupAddr[16] = {0};
FILE* g_outputFile = nullptr;

// -------------------------- 配置结构体定义 --------------------------
// 机器人配置
typedef struct _RobotConfig {
    std::string robot_model;
} RobotConfig;

// NatNet网络配置
typedef struct _NatNetConfig {
    std::string server_ip;
    std::string local_ip;
} NatNetConfig;

// 点云输出配置
typedef struct _PointCloudConfig {
    std::string output_file;
} PointCloudConfig;

// 全局总配置
typedef struct _GlobalConfig {
    RobotConfig robot_cfg;
    NatNetConfig natnet_cfg;
    PointCloudConfig point_cloud_cfg;
} GlobalConfig;

// -------------------------- 机器人相关结构体 --------------------------
typedef struct _RobotState {
    bool is_connected;
    int joint_count;
    std::string robot_model;
} RobotState;

typedef struct _RobotJointStatus {
    std::vector<double> joint_angles;
    std::vector<bool> joint_valid;
    double timestamp;
} RobotJointStatus;

// -------------------------- 函数声明 --------------------------
// 1. 配置文件读取
bool LoadGlobalConfigFromJson(const std::string& config_file_path, GlobalConfig& global_config);

// 2. 机器人相关函数
void InitRobotVariables(RobotState& robot_state, const RobotConfig& robot_config);
bool GetRobotCurrentState(RobotState& robot_state);
bool GetRobotJointStatus(RobotJointStatus& joint_status);

// 3. NatNet客户端子模块函数


// 5. 线程入口与重置函数
void InitAndRunNatNetClient(const NatNetConfig& natnet_config, const PointCloudConfig& point_cloud_config);
bool ResetNatNetClient(const NatNetConfig& natnet_config, const PointCloudConfig& point_cloud_config);

// -------------------------- 函数实现 --------------------------
// ========================== 1. 配置文件读取 ==========================
bool LoadGlobalConfigFromJson(const std::string& config_file_path, GlobalConfig& global_config) {
    std::ifstream config_file(config_file_path);
    if (!config_file.is_open()) {
        std::cerr << "[ERROR] 无法打开配置文件: " << config_file_path << std::endl;
        return false;
    }

    try {
        json config_json;
        config_file >> config_json;

        // 读取配置，带默认值兜底
        global_config.robot_cfg.robot_model = config_json["robot_config"].value("robot_model", "Unknown_Robot");
        global_config.natnet_cfg.server_ip = config_json["natnet_config"].value("server_ip", "127.0.0.1");
        global_config.natnet_cfg.local_ip = config_json["natnet_config"].value("local_ip", "127.0.0.1");
        global_config.point_cloud_cfg.output_file = config_json["point_cloud_config"].value("output_file", "Client-outopt.pts");

        // 打印配置信息
        std::cout << "\n[INFO] 配置文件读取成功" << std::endl;
        std::cout << "机器人型号: " << global_config.robot_cfg.robot_model << std::endl;
        std::cout << "NatNet服务器IP: " << global_config.natnet_cfg.server_ip << std::endl;
        std::cout << "NatNet本地IP: " << global_config.natnet_cfg.local_ip << std::endl;
        std::cout << "点云输出文件: " << global_config.point_cloud_cfg.output_file << std::endl;

        return true;
    } catch (const json::exception& e) {
        std::cerr << "[ERROR] JSON解析失败: " << e.what() << std::endl;
        return false;
    }
}

// ========================== 2. 机器人相关函数（空实现，用户补充） ==========================
void InitRobotVariables(RobotState& robot_state, const RobotConfig& robot_config) {
    robot_state.is_connected = false;
    robot_state.joint_count = 6; // 默认6轴机器人
    robot_state.robot_model = robot_config.robot_model;
}

bool GetRobotCurrentState(RobotState& robot_state) {
    // TODO: 对接机器人通信协议，获取实际连接状态
    robot_state.is_connected = true; // 模拟已连接
    return true;
}

bool GetRobotJointStatus(RobotJointStatus& joint_status) {
    // TODO: 从机器人读取关节角度
    joint_status.timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()
    ).count();
    joint_status.joint_angles = {0.1, 0.2, 0.0, 0.3, 0.0, 0.1}; // 模拟数据
    joint_status.joint_valid = {true, true, true, true, true, true};
    return true;
}

// ========================== 3. NatNet客户端子模块 ==========================
bool NatNetClient_Init(NatNetClient*& pClient) {
    // 打印版本信息
    unsigned char ver[4];
    NatNet_GetVersion(ver);
    printf("[INFO] NatNet版本: %d.%d.%d.%d\n", ver[0], ver[1], ver[2], ver[3]);

    // 注册日志回调
    NatNet_SetLogCallback(MessageHandler);

    // 创建客户端
    pClient = new NatNetClient();
    if (!pClient) {
        std::cerr << "[ERROR] 创建NatNet客户端失败" << std::endl;
        return false;
    }

    // 注册帧数据回调
    pClient->SetFrameReceivedCallback(DataHandler, pClient);
    std::cout << "[INFO] NatNet客户端初始化成功" << std::endl;
    return true;
}


void InitAndRunNatNetClient(const NatNetConfig& natnet_config, const PointCloudConfig& point_cloud_config) {
    NatNetClient* pClient = nullptr;
    
    sDataDescriptions* pDataDefs = nullptr;
    FILE* pOutputFile = nullptr;

    // 1. 初始化客户端
    if (!NatNetClient_Init(pClient)) {
        g_natnet_running = false;
        return;
    }
    g_pClient = pClient;

 
}

bool ResetNatNetClient(const NatNetConfig& natnet_config, const PointCloudConfig& point_cloud_config) {
    // 停止当前线程
    g_natnet_running = false;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // 清空指令队列
    {
        std::lock_guard<std::mutex> lock(g_cmd_queue_mutex);
        while (!g_natnet_cmd_queue.empty()) {
            g_natnet_cmd_queue.pop();
        }
    }

    // 启动新线程
    try {
        g_natnet_running = true;
        std::thread natnet_thread(InitAndRunNatNetClient, natnet_config, point_cloud_config);
        natnet_thread.detach();
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] 重置NatNet线程失败: " << e.what() << std::endl;
        return false;
    }
}

// -------------------------- 主函数 --------------------------
int main(int argc, char* argv[]) {
    // 1. 读取JSON配置
    GlobalConfig global_config;
    if (!LoadGlobalConfigFromJson("/home/ubuntu/test/test_01/config/confiig.json", global_config)) {
        return -1;
    }

    // 2. 初始化机器人
    RobotState robot_state;
    InitRobotVariables(robot_state, global_config.robot_cfg);
    if (!GetRobotCurrentState(robot_state)) {
        std::cerr << "[WARN] 获取机器人初始状态失败" << std::endl;
    }
    std::cout << "\n[INFO] 机器人初始化成功: " << robot_state.robot_model << std::endl;
    std::cout << "[INFO] 连接状态: " << (robot_state.is_connected ? "已连接" : "未连接") << std::endl;
    std::cout << "[INFO] 关节数量: " << robot_state.joint_count << std::endl;

    // 3. 启动NatNet线程
    g_natnet_running = true;
    std::thread natnet_thread(InitAndRunNatNetClient, global_config.natnet_cfg, global_config.point_cloud_cfg);
    natnet_thread.detach();

    // 4. 主控制台循环
    std::cout << "\n=====================================" << std::endl;
    std::cout << "指令说明:" << std::endl;
    std::cout << "q - 退出系统" << std::endl;
    std::cout << "r - 重置NatNet连接" << std::endl;
    std::cout << "e - 切换调试模式" << std::endl;
    std::cout << "=====================================\n" << std::endl;

    char input_cmd = 0;
    bool main_running = true;
    while (main_running) {
        // 读取控制台输入（非阻塞需自行扩展）
        if (std::cin >> input_cmd) {
            switch (tolower(input_cmd)) {
                case 'q':
                    std::cout << "[INFO] 收到退出指令，正在关闭系统..." << std::endl;
                    g_natnet_running = false;
                    main_running = false;
                    break;
                case 'r':
                    std::cout << "[INFO] 发送重置指令..." << std::endl;
                    ResetNatNetClient(global_config.natnet_cfg, global_config.point_cloud_cfg);
                    break;
                case 'e':
                    g_debug_mode = !g_debug_mode;
                    std::cout << "[INFO] 调试模式已" << (g_debug_mode ? "开启" : "关闭") << std::endl;
                    break;
                default:
                    std::cout << "[WARN] 未知指令，请输入q/r/e" << std::endl;
                    break;
            }
        }

        // 获取关节状态
        RobotJointStatus joint_status;
        if (GetRobotJointStatus(joint_status) && g_debug_mode) {
            std::cout << "\n[DEBUG] 关节状态时间戳: " << joint_status.timestamp << std::endl;
            for (size_t i = 0; i < joint_status.joint_angles.size(); i++) {
                std::cout << "关节" << i+1 << ": " << joint_status.joint_angles[i] << "rad, "
                          << (joint_status.joint_valid[i] ? "有效" : "无效") << std::endl;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // 等待线程清理
    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::cout << "[INFO] 系统已正常退出" << std::endl;
    return 0;
}
