#ifndef NATNET_CLIENT_WRAPPER_H
#define NATNET_CLIENT_WRAPPER_H

#include <NatNetTypes.h>
#include <NatNetCAPI.h>
#include <NatNetClient.h>
#include <string>
#include <vector>

// 客户端上下文（替代原全局变量，支持多实例）
typedef struct _NatNetClientContext {
    NatNetClient* pClient;                  // NatNet客户端实例
    FILE* outputFile;                       // 可选：输出文件（NULL则不写入文件）
    void (*dataCallback)(sFrameOfMocapData*, void*); // 用户自定义数据回调
    void* callbackUserData;                 // 回调透传的用户数据
    sNatNetClientConnectParams connectParams; // 连接参数
    sServerDescription serverDesc;          // 服务器信息
    bool isConnected;                       // 连接状态
} NatNetClientContext;

/**
 * @brief 创建NatNet客户端上下文
 * @return 上下文指针（失败返回NULL）
 */
NatNetClientContext* NatNetClient_Create();

/**
 * @brief 初始化NatNet客户端（设置日志、回调等）
 * @param ctx 客户端上下文
 * @return 0=成功，非0=失败（参考NatNet ErrorCode）
 */
int NatNetClient_Init(NatNetClientContext* ctx);

/**
 * @brief 连接NatNet服务器
 * @param ctx 客户端上下文
 * @param serverIP 服务器IP（NULL则自动发现）
 * @param localIP 本地绑定IP（NULL则自动）
 * @param connType 连接类型（默认Unicast）
 * @return 0=成功，非0=失败
 */
int NatNetClient_Connect(NatNetClientContext* ctx, 
                         const char* serverIP = nullptr, 
                         const char* localIP = nullptr, 
                         ConnectionType connType = ConnectionType_Unicast);

/**
 * @brief 设置动捕数据回调（用户自定义处理逻辑）
 * @param ctx 客户端上下文
 * @param callback 数据回调函数
 * @param userData 回调透传的用户数据
 */
void NatNetClient_SetDataCallback(NatNetClientContext* ctx, 
                                  void (*callback)(sFrameOfMocapData* data, void* userData), 
                                  void* userData);

/**
 * @brief 停止客户端并断开连接
 * @param ctx 客户端上下文
 */
void NatNetClient_Stop(NatNetClientContext* ctx);

/**
 * @brief 销毁客户端上下文（释放资源）
 * @param ctx 客户端上下文
 */
void NatNetClient_Destroy(NatNetClientContext* ctx);

/**
 * @brief 打印NatNet版本信息
 */
void NatNetClient_PrintVersion();

#endif // NATNET_CLIENT_WRAPPER_H
