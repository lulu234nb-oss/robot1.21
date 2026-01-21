// 引入项目公共头文件
#include "optitrack_common.h"   // 全局数据结构（标记点、机器臂位姿）
#include "optitrack_client.h"   // OptiTrack客户端类
#include "motion_mapping.h"     // 运动映射函数

// 引入系统头文件
#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include <string>  // 用于拼接system命令字符串

// 主函数：极简流程（函数调用 + 核心循环）
int main()
{
    // 1. 声明核心对象与变量（极简版）
    OptiTrackClient optiTrackClient;          // OptiTrack客户端实例
    std::vector<OptiTrackMarker> markers;     // 存储动捕标记点数据
    RobotArmPose targetRobotPose;             // 存储映射后的机器臂目标位姿
    const int loopDelayMs = 10;               // 循环延迟（10ms，对应100Hz控制频率）

    // 2. 初始化OptiTrack客户端（仅保留核心调用，失败直接退出）
    std::cout << "连接OptiTrack动捕系统..." << std::endl;
    if (!optiTrackClient.init())
    {
        std::cerr << "OptiTrack初始化失败！" << std::endl;
        return -1;
    }
    std::cout << "OptiTrack连接成功，进入控制循环..." << std::endl;

    // 3. 核心控制循环（极简：采集→映射→system发送命令）
    while (true)
    {
        // 3.1 步骤1：调用OptiTrack函数，获取最新标记点数据
        if (!optiTrackClient.getLatestMarkers(markers) || markers.empty())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(loopDelayMs));
            continue;
        }

        // 3.2 步骤2：调用运动映射函数，转换为机器臂位姿
        if (!mapMarkerToRobotPose(markers[0], targetRobotPose) || !targetRobotPose.isValid)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(loopDelayMs));
            continue;
        }

        // 3.3 步骤3：拼接机械臂控制命令，用system()函数发送
        // 【关键】：替换为你的机械臂实际控制命令格式
        // 示例：拼接笛卡尔坐标控制命令（x/y/z为映射后的位姿数据）
        std::string robotCmd = "echo \"move_robot " + std::to_string(targetRobotPose.x) +
                               " " + std::to_string(targetRobotPose.y) +
                               " " + std::to_string(targetRobotPose.z) + "\" | nc 192.168.1.200 30003";
        
        // 调用system()执行命令，发送给机械臂
        int systemRet = system(robotCmd.c_str());
        if (systemRet == -1)
        {
            std::cerr << "system函数执行失败，命令发送异常" << std::endl;
        }

        // 3.4 控制循环频率，避免系统负载过高
        std::this_thread::sleep_for(std::chrono::milliseconds(loopDelayMs));
    }

    // 4. 简化版：无需复杂资源释放（循环为死循环，可通过Ctrl+C强制退出）
    optiTrackClient.close();
    return 0;
}
