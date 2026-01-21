#include "../include/SampleClient.hpp"
#include <cstdio>
#include <cstring>
#include <vector>

#ifdef _WIN32
#include <conio.h>
#else
#include <unistd.h>
#include <termios.h>
#endif

// 全局日志回调（转发到控制台，可自定义）
void NATNET_CALLCONV MessageHandler(Verbosity msgType, const char* msg) {
    switch (msgType) {
        case Verbosity_Error:   fprintf(stderr, "[NatNet Error] %s\n", msg); break;
        case Verbosity_Warning: fprintf(stdout, "[NatNet Warning] %s\n", msg); break;
        case Verbosity_Info:    fprintf(stdout, "[NatNet Info] %s\n", msg); break;
        default:                fprintf(stdout, "[NatNet Log] %s\n", msg); break;
    }
}

// 内部数据回调（转发到用户自定义回调）
void NATNET_CALLCONV InternalDataHandler(sFrameOfMocapData* data, void* pUserData) {
    if (!pUserData) return;
    NatNetClientContext* ctx = (NatNetClientContext*)pUserData;
    
    // 1. 可选：写入文件（原SampleClient的逻辑）
    if (ctx->outputFile) {
        _WriteFrame(ctx->outputFile, data);
    }
    
    // 2. 转发到用户自定义回调
    if (ctx->dataCallback) {
        ctx->dataCallback(data, ctx->callbackUserData);
    }
}

// 原SampleClient的文件写入辅助函数（保留）
void _WriteHeader(FILE* fp, sDataDescriptions* pBodyDefs) {
    if (!fp || !pBodyDefs) return;
    fprintf(fp, "DataDescriptions: %d\n", pBodyDefs->nDataDescriptions);
    for (int i = 0; i < pBodyDefs->nDataDescriptions; i++) {
        sDataDescription& desc = pBodyDefs->arrDataDescriptions[i];
        fprintf(fp, "Desc %d: Type=%d\n", i, desc.type);
        if (desc.type == Descriptor_MarkerSet) {
            sMarkerSetDescription* pMS = desc.Data.MarkerSetDescription;
            fprintf(fp, "MarkerSet: %s (Markers: %d)\n", pMS->szName, pMS->nMarkers);
            for (int j = 0; j < pMS->nMarkers; j++) {
                fprintf(fp, "Marker %d: %s\n", j, pMS->szMarkerNames[j]);
            }
        } else if (desc.type == Descriptor_RigidBody) {
            sRigidBodyDescription* pRB = desc.Data.RigidBodyDescription;
            fprintf(fp, "RigidBody: %s (ID: %d, ParentID: %d)\n", pRB->szName, pRB->ID, pRB->parentID);
        }
    }
    fprintf(fp, "Frame,Time,NumMarkers,NumRigidBodies\n");
}

void _WriteFrame(FILE* fp, sFrameOfMocapData* data) {
    if (!fp || !data) return;
    fprintf(fp, "%d,%.3f,%d,%d\n", 
            data->iFrame, 
            data->fTimestamp, 
            data->nMarkerSets, 
            data->nRigidBodies);
    
    // 写入刚体数据（示例，可扩展Marker/骨骼数据）
    for (int i = 0; i < data->nRigidBodies; i++) {
        sRigidBodyData& rb = data->RigidBodies[i];
        fprintf(fp, "RigidBody %d: Pos(%.3f,%.3f,%.3f) Rot(%.3f,%.3f,%.3f,%.3f)\n",
                rb.ID,
                rb.x, rb.y, rb.z,
                rb.qx, rb.qy, rb.qz, rb.qw);
    }
}

void _WriteFooter(FILE* fp) {
    if (fp) fprintf(fp, "EndOfData\n");
}

// ------------------- 接口实现 -------------------
NatNetClientContext* NatNetClient_Create() {
    NatNetClientContext* ctx = new NatNetClientContext();
    memset(ctx, 0, sizeof(NatNetClientContext));
    ctx->pClient = nullptr;
    ctx->outputFile = nullptr;
    ctx->dataCallback = nullptr;
    ctx->callbackUserData = nullptr;
    ctx->isConnected = false;
    memset(&ctx->connectParams, 0, sizeof(sNatNetClientConnectParams));
    memset(&ctx->serverDesc, 0, sizeof(sServerDescription));
    return ctx;
}

int NatNetClient_Init(NatNetClientContext* ctx) {
    if (!ctx) return ErrorCode_Internal;

    // 1. 初始化NatNet版本日志
    unsigned char ver[4];
    NatNet_GetVersion(ver);
    printf("NatNet Client Wrapper (NatNet ver. %d.%d.%d.%d)\n", ver[0], ver[1], ver[2], ver[3]);

    // 2. 设置全局日志回调
    NatNet_SetLogCallback(MessageHandler);

    // 3. 创建NatNetClient实例
    if (ctx->pClient) delete ctx->pClient;
    ctx->pClient = new NatNetClient();
    if (!ctx->pClient) return  ErrorCode_Other;

    // 4. 设置帧数据回调（绑定到内部处理函数，透传上下文）
    ctx->pClient->SetFrameReceivedCallback(InternalDataHandler, ctx);

    return ErrorCode_OK;
}

int NatNetClient_Connect(NatNetClientContext* ctx, const char* serverIP, const char* localIP, ConnectionType connType) {
    if (!ctx || !ctx->pClient) return ErrorCode_Internal;
    
    if (ctx->isConnected) return ErrorCode_Other;

    // 1. 配置连接参数
    ctx->connectParams.connectionType = connType;
    if (serverIP) ctx->connectParams.serverAddress = const_cast<char*>(serverIP);
    if (localIP) ctx->connectParams.localAddress = const_cast<char*>(localIP);
    ctx->connectParams.multicastAddress = NATNET_DEFAULT_MULTICAST_ADDRESS;

    // 2. 连接服务器
    int ret = ctx->pClient->Connect(ctx->connectParams);
    if (ret != ErrorCode_OK) {
        fprintf(stderr, "Failed to connect to NatNet server (code: %d)\n", ret);
        return ret;
    }

    // 3. 获取服务器信息
    memset(&ctx->serverDesc, 0, sizeof(sServerDescription));
    ret = ctx->pClient->GetServerDescription(&ctx->serverDesc);
    if (ret != ErrorCode_OK) {
        fprintf(stderr, "Failed to get server description (code: %d)\n", ret);
        ctx->pClient->Disconnect();
        return ret;
    }

    // 4. （可选）获取数据描述并写入文件头
    if (ctx->outputFile) {
        sDataDescriptions* pDataDefs = nullptr;
        ret = ctx->pClient->GetDataDescriptionList(&pDataDefs);
        if (ret == ErrorCode_OK && pDataDefs) {
            _WriteHeader(ctx->outputFile, pDataDefs);
            NatNet_FreeDataDescriptions(pDataDefs);
        }
    }

    ctx->isConnected = true;
    printf("Connected to NatNet server successfully\n");
    return ErrorCode_OK;
}

void NatNetClient_SetDataCallback(NatNetClientContext* ctx, 
                                  void (*callback)(sFrameOfMocapData*, void*), 
                                  void* userData) {
    if (ctx) {
        ctx->dataCallback = callback;
        ctx->callbackUserData = userData;
    }
}

void NatNetClient_Stop(NatNetClientContext* ctx) {
    if (!ctx) return;

    // 1. 断开连接
    if (ctx->pClient && ctx->isConnected) {
        ctx->pClient->Disconnect();
        ctx->isConnected = false;
    }

    // 2. 关闭输出文件
    if (ctx->outputFile) {
        _WriteFooter(ctx->outputFile);
        fclose(ctx->outputFile);
        ctx->outputFile = nullptr;
    }
}

void NatNetClient_Destroy(NatNetClientContext* ctx) {
    if (!ctx) return;

    // 停止客户端
    NatNetClient_Stop(ctx);

    // 释放NatNetClient实例
    if (ctx->pClient) {
        delete ctx->pClient;
        ctx->pClient = nullptr;
    }

    // 释放上下文
    delete ctx;
}

void NatNetClient_PrintVersion() {
    unsigned char ver[4];
    NatNet_GetVersion(ver);
    printf("NatNet SDK Version: %d.%d.%d.%d\n", ver[0], ver[1], ver[2], ver[3]);
}

// 跨平台getch（原SampleClient的辅助函数，可选保留）
#ifndef _WIN32
char getch() {
    struct termios oldt, newt;
    char ch;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    ch = getchar();
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    return ch;
}
#endif
