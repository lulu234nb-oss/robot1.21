/* 
Copyright © 2012 NaturalPoint Inc.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License. */

#pragma once

#include <inttypes.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include <functional>
#include <memory>

#ifdef _WIN32
#   include <conio.h>
#else
#   include <unistd.h>
#   include <termios.h>
#endif

#include <NatNetTypes.h>
#include <NatNetCAPI.h>
#include <NatNetClient.h>

#ifndef _WIN32
char getch();
#endif

class NatNetClientWrapper
{
public:
    // 回调函数类型定义
    using DataCallback = std::function<void(sFrameOfMocapData* data)>;
    using MessageCallback = std::function<void(Verbosity msgType, const char* msg)>;
    using ServerDiscoveredCallback = std::function<void(const sNatNetDiscoveredServer* pDiscoveredServer)>;
    
    // 配置结构体
    struct Config {
        std::string serverAddress = "127.0.0.1";
        std::string localAddress = "127.0.0.1";
        std::string multicastAddress = NATNET_DEFAULT_MULTICAST_ADDRESS;
        ConnectionType connectionType = ConnectionType_Unicast;
        std::string outputFilename = "Client-output.pts";
    };

    NatNetClientWrapper();
    ~NatNetClientWrapper();

    // 基础功能
    bool initialize();
    bool connect(const Config& config);
    bool disconnect();
    bool isConnected() const;
    
    // 服务器发现
    bool discoverServers(int timeoutMs = 5000);
    const std::vector<sNatNetDiscoveredServer>& getDiscoveredServers() const;
    
    // 数据流控制
    bool startDataStream();
    bool stopDataStream();
    
    // 获取信息
    sServerDescription getServerDescription() const;
    std::vector<sDataDescriptions*> getDataDescriptions();
    float getFrameRate() const;
    int getAnalogSamplesPerMocapFrame() const;
    
    // 回调设置
    void setDataCallback(DataCallback callback);
    void setMessageCallback(MessageCallback callback);
    void setServerDiscoveredCallback(ServerDiscoveredCallback callback);
    
    // 文件操作
    bool openOutputFile(const std::string& filename);
    void closeOutputFile();
    
    // 运行循环（用于命令行应用）
    void run(bool autoConnect = true);
    
private:
    // 私有成员变量
    std::unique_ptr<NatNetClient> client_;
    FILE* outputFile_ = nullptr;
    Config config_;
    
    std::vector<sNatNetDiscoveredServer> discoveredServers_;
    sServerDescription serverDescription_;
    int analogSamplesPerMocapFrame_ = 0;
    
    // 回调函数
    DataCallback dataCallback_;
    MessageCallback messageCallback_;
    ServerDiscoveredCallback serverDiscoveredCallback_;
    
    // 私有方法
    bool internalConnect();
    void writeHeader(sDataDescriptions* pBodyDefs);
    void writeFrame(sFrameOfMocapData* data);
    void writeFooter();
    
    // 静态回调函数（用于C API）
    static void NATNET_CALLCONV staticDataHandler(sFrameOfMocapData* data, void* pUserData);
    static void NATNET_CALLCONV staticMessageHandler(Verbosity msgType, const char* msg);
    static void NATNET_CALLCONV staticServerDiscoveredCallback(const sNatNetDiscoveredServer* pDiscoveredServer, void* pUserContext);
};