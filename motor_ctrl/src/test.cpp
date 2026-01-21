/**
 * @file OptiTrack_Mocap_Test_Client_Unicast.cpp
 * @brief OptiTrack NatNet 单播模式专属测试客户端
 * @适配环境：Ubuntu（NatNet SDK 4.0）
 * @编译标准：C++11及以上
 * @核心模式：单播（Unicast），禁用组播相关冗余逻辑
 * @功能：演示单播模式下初始化、指定IP连接、获取动捕数据、安全退出的完整流程
 */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <termios.h>
#include <iostream>
#include <string.h>

// 引入你的封装头文件（请根据实际文件路径调整）
#include "../include/SampleClient.hpp"

// ===================== 单播模式配置项（用户可根据实际环境修改）=====================
#define UNICAST_SERVER_IP "192.168.41.66."  // 动捕服务器IP（必填，单播核心）
#define UNICAST_LOCAL_IP  "192.168.41.2"   // 本地客户端IP（可选，自动绑定则填nullptr）
#define UNICAST_FRAME_DELAY 10000           // 帧数据打印延时（10ms，对应100Hz，可调整）
#define UNICAST_EXIT_KEY    'q'             // 退出程序按键

/**
 * @brief 非阻塞键盘输入检测（Ubuntu环境，优化单播模式下的退出响应）
 * @return 按下的字符，无输入返回0
 */
char non_blocking_getch()
{
    char buf = 0;
    struct termios old = {0};
    struct termios newt = {0};

    // 获取当前终端属性
    if (tcgetattr(STDIN_FILENO, &old) < 0)
    {
        perror("[Unicast] tcgetattr failed (终端属性获取失败)");
        return 0;
    }

    // 复制旧属性，修改为非阻塞模式（优化响应速度，适配单播高频数据）
    newt = old;
    newt.c_lflag &= ~(ICANON | ECHO);  // 关闭规范模式（不等待回车）、关闭回显
    newt.c_cc[VMIN] = 0;               // 最小读取字符数为0（非阻塞）
    newt.c_cc[VTIME] = 1;              // 读取超时时间（100ms，平衡CPU占用和退出响应）

    // 应用新终端属性
    if (tcsetattr(STDIN_FILENO, TCSANOW, &newt) < 0)
    {
        perror("[Unicast] tcsetattr failed (终端属性设置失败)");
        return 0;
    }

    // 读取键盘输入（单播模式下无额外开销）
    read(STDIN_FILENO, &buf, 1);

    // 恢复原始终端属性（避免终端异常）
    tcsetattr(STDIN_FILENO, TCSADRAIN, &old);

    return buf;
}

/**
 * @brief 格式化打印单播模式下的动捕数据（优化输出效率，突出单播数据稳定性）
 * @param mocapData 动捕数据结构体
 */
/**
 * @brief 格式化打印单播模式下的动捕数据（修正：移除trackingValid，使用params判断追踪有效性）
 * @param mocapData 动捕数据结构体
 */
void print_unicast_mocap_data(const OptiTrackLatestMocapData* mocapData)
{
    if (mocapData == nullptr)
    {
        printf("[Unicast] 无效的动捕数据指针\n");
        return;
    }

    // 打印单播模式标识和基础帧信息（简化冗余输出，提升高频打印效率）
    printf("\n========================================");
    printf("\n[Unicast Mode] Frame #%d (Timestamp: %.6f)", 
           mocapData->iFrame, mocapData->fTimestamp);

    // 打印刚体数据（修正：使用params判断追踪有效性）
    if (mocapData->nRigidBodies > 0 && mocapData->pRigidBodies != nullptr)
    {
        printf("\n[Rigid Bodies (Unicast)] Count: %d", mocapData->nRigidBodies);
        for (int i = 0; i < mocapData->nRigidBodies; i++)
        {
            const sRigidBodyData& rb = mocapData->pRigidBodies[i];
            // 核心修正：通过params & 0x01判断追踪有效性
            bool is_tracking_valid = (rb.params & 0x01) != 0;
            printf("\n  Rigid %d | ID: %d | Pos: (%.3f, %.3f, %.3f) | Rot: (%.3f, %.3f, %.3f, %.3f) | Track: %s",
                   i, rb.ID, rb.x, rb.y, rb.z, rb.qx, rb.qy, rb.qz, rb.qw,
                   is_tracking_valid ? "√" : "×");
        }
    }
    else
    {
        printf("\n[Rigid Bodies (Unicast)] Count: 0 (无有效刚体数据)");
    }

    // 打印标记点数量（单播模式下可选，简化输出避免CPU占用过高）
    printf("\n[Labeled Markers (Unicast)] Count: %d", mocapData->nLabeledMarkers);
    printf("\n========================================");
}


/**
 * @brief 单播模式连接校验（额外增加单播专属容错，确保连接稳定性）
 * @return 校验通过返回0，失败返回非0
 */
int unicast_connection_check()
{
    if (!OptiTrack_NatNet_IsConnected())
    {
        fprintf(stderr, "[Unicast] 错误：当前未建立单播连接\n");
        return -1;
    }

    printf("[Unicast] 单播连接状态正常，已准备接收数据\n");
    return 0;
}

int main(int argc, char* argv[])
{
    printf("========================================");
    printf("\nOptiTrack NatNet 单播模式测试客户端");
    printf("\n适配SDK 4.0 | Ubuntu环境 | C++11");
    printf("\n单播配置：服务器IP=%s | 本地IP=%s", UNICAST_SERVER_IP, UNICAST_LOCAL_IP);
    printf("\n按 '%c' 退出程序", UNICAST_EXIT_KEY);
    printf("\n========================================\n");

    // 步骤1：初始化NatNet客户端（单播模式通用，无额外配置）
    int ret = OptiTrack_NatNet_Init();
    if (ret != 0)
    {
        fprintf(stderr, "[Unicast] 错误：NatNet客户端初始化失败，返回码：%d\n", ret);
        return -1;
    }
    printf("[Unicast] NatNet客户端初始化成功\n");

    // 步骤2：单播模式专属连接（跳过自动发现，直接指定IP连接，提升单播效率）
    // 核心优化：serverIndex=-1 禁用自动发现，直接使用自定义单播IP
    // 明确指定连接类型为 ConnectionType_Unicast，避免默认值歧义
    ret = OptiTrack_NatNet_Connect(-1,                  // 禁用自动发现（单播推荐直接指定IP）
                                   UNICAST_SERVER_IP,   // 单播服务器IP（必填，需与动捕服务器一致）
                                   UNICAST_LOCAL_IP,    // 本地客户端IP（可选，nullptr则自动绑定）
                                   ConnectionType_Unicast); // 强制单播模式，禁用组播
    if (ret != 0)
    {
        fprintf(stderr, "[Unicast] 错误：单播连接失败，返回码：%d\n", ret);
        fprintf(stderr, "[Unicast] 排查指引：1. 服务器IP是否正确 2. 服务器是否开启单播 3. 网络是否互通 4. 端口是否未被占用\n");
        OptiTrack_NatNet_Release();
        return -1;
    }
    printf("[Unicast] 成功建立与服务器 %s 的单播连接\n", UNICAST_SERVER_IP);

    // 步骤3：单播连接状态校验（额外容错，确保数据接收正常）
    ret = unicast_connection_check();
    if (ret != 0)
    {
        OptiTrack_NatNet_Release();
        return -1;
    }

    // 步骤4：（可选）打开单播模式数据输出文件（优化文件名，标注单播）
    ret = OptiTrack_NatNet_OpenOutputFile("Unicast_Mocap_Output.pts");
    if (ret != 0)
    {
        printf("[Unicast] 警告：输出文件打开失败，将继续接收数据但不保存\n");
    }
    else
    {
        printf("[Unicast] 输出文件打开成功，数据保存至 Unicast_Mocap_Output.pts\n");
    }

    // 步骤5：循环获取单播模式下的最新动捕数据（优化循环效率，降低CPU占用）
    OptiTrackLatestMocapData latest_mocap_data;
    memset(&latest_mocap_data, 0, sizeof(OptiTrackLatestMocapData));
    printf("[Unicast] 开始接收单播动捕数据（按 '%c' 退出）...\n", UNICAST_EXIT_KEY);

    while (true)
    {
        // 检测退出指令（单播模式下快速响应，不阻塞数据接收）
        char key = non_blocking_getch();
        if (key == UNICAST_EXIT_KEY || key == toupper(UNICAST_EXIT_KEY))
        {
            printf("\n[Unicast] 检测到退出指令，即将停止接收数据\n");
            break;
        }

        // 获取最新单播动捕数据（封装接口已保证线程安全，单播模式下数据更稳定）
        ret = OptiTrack_NatNet_GetLatestMocapData(&latest_mocap_data);
        if (ret != 0)
        {
            fprintf(stderr, "[Unicast] 警告：获取单播动捕数据失败，返回码：%d\n", ret);
            usleep(UNICAST_FRAME_DELAY);  // 失败时延时重试，避免频繁报错
            continue;
        }

        // 打印动捕数据（优化后的输出函数，提升单播高频数据打印效率）
        print_unicast_mocap_data(&latest_mocap_data);

        // 单播模式延时控制（适配动捕帧率，避免CPU占用过高，可根据实际帧率调整）
        usleep(UNICAST_FRAME_DELAY);
    }

    // 步骤6：断开单播连接并释放资源（封装接口已处理单播专属清理）
    OptiTrack_NatNet_Disconnect();
    OptiTrack_NatNet_Release();
    printf("[Unicast] OptiTrack NatNet 单播模式测试客户端正常退出\n");

    return 0;
}
