#include "../../include/SampleClient.hpp"

NatNetClientWrapper::NatNetClientWrapper()
{
    // 初始化
}

NatNetClientWrapper::~NatNetClientWrapper()
{
    disconnect();
    closeOutputFile();
    
    if (client_)
    {
        client_->Disconnect();
    }
}

bool NatNetClientWrapper::initialize()
{
    unsigned char ver[4];
    NatNet_GetVersion(ver);
    printf("NatNet Client Wrapper (NatNet ver. %d.%d.%d.%d)\n", 
           ver[0], ver[1], ver[2], ver[3]);
    
    // 安装日志回调
    NatNet_SetLogCallback(staticMessageHandler, this);
    
    // 创建客户端
    client_ = std::make_unique<NatNetClient>();
    
    // 设置数据回调
    client_->SetFrameReceivedCallback(staticDataHandler, this);
    
    return true;
}

bool NatNetClientWrapper::connect(const Config& config)
{
    config_ = config;
    return internalConnect();
}

bool NatNetClientWrapper::disconnect()
{
    if (client_ && isConnected())
    {
        void* response;
        int nBytes;
        client_->SendMessageAndWait("Disconnect", &response, &nBytes);
        client_->Disconnect();
        return true;
    }
    return false;
}

bool NatNetClientWrapper::isConnected() const
{
    return client_ && serverDescription_.HostPresent;
}

bool NatNetClientWrapper::discoverServers(int timeoutMs)
{
    discoveredServers_.clear();
    
    NatNetDiscoveryHandle discovery;
    if (NatNet_CreateAsyncServerDiscovery(&discovery, staticServerDiscoveredCallback) != ErrorCode_OK)
    {
        return false;
    }
    
#ifdef _WIN32
    Sleep(timeoutMs);
#else
    usleep(timeoutMs * 1000);
#endif
    
    NatNet_FreeAsyncServerDiscovery(discovery);
    return !discoveredServers_.empty();
}

const std::vector<sNatNetDiscoveredServer>& NatNetClientWrapper::getDiscoveredServers() const
{
    return discoveredServers_;
}

bool NatNetClientWrapper::startDataStream()
{
    if (!client_ || !isConnected())
        return false;
    
    // 这里可以添加特定的数据流控制命令
    return true;
}

bool NatNetClientWrapper::stopDataStream()
{
    if (!client_)
        return false;
    
    // 这里可以添加停止数据流的命令
    return true;
}

sServerDescription NatNetClientWrapper::getServerDescription() const
{
    return serverDescription_;
}

std::vector<sDataDescriptions*> NatNetClientWrapper::getDataDescriptions()
{
    std::vector<sDataDescriptions*> descriptions;
    
    if (!client_ || !isConnected())
        return descriptions;
    
    sDataDescriptions* pDataDefs = nullptr;
    ErrorCode result = client_->GetDataDescriptionList(&pDataDefs);
    
    if (result == ErrorCode_OK && pDataDefs != nullptr)
    {
        descriptions.push_back(pDataDefs);
    }
    
    return descriptions;
}

float NatNetClientWrapper::getFrameRate() const
{
    if (!client_ || !isConnected())
        return 0.0f;
    
    void* pResult;
    int nBytes;
    ErrorCode ret = client_->SendMessageAndWait("FrameRate", &pResult, &nBytes);
    
    if (ret == ErrorCode_OK)
    {
        return *((float*)pResult);
    }
    
    return 0.0f;
}

int NatNetClientWrapper::getAnalogSamplesPerMocapFrame() const
{
    return analogSamplesPerMocapFrame_;
}

void NatNetClientWrapper::setDataCallback(DataCallback callback)
{
    dataCallback_ = callback;
}

void NatNetClientWrapper::setMessageCallback(MessageCallback callback)
{
    messageCallback_ = callback;
}

void NatNetClientWrapper::setServerDiscoveredCallback(ServerDiscoveredCallback callback)
{
    serverDiscoveredCallback_ = callback;
}

bool NatNetClientWrapper::openOutputFile(const std::string& filename)
{
    closeOutputFile();
    outputFile_ = fopen(filename.c_str(), "w");
    return outputFile_ != nullptr;
}

void NatNetClientWrapper::closeOutputFile()
{
    if (outputFile_)
    {
        writeFooter();
        fclose(outputFile_);
        outputFile_ = nullptr;
    }
}

void NatNetClientWrapper::run(bool autoConnect)
{
    bool running = true;
    
    while (running)
    {
        printf("\nOptions:\n");
        printf("1. Discover servers\n");
        printf("2. Connect to server\n");
        printf("3. Get data descriptions\n");
        printf("4. Start/Stop recording\n");
        printf("5. Disconnect\n");
        printf("q. Quit\n");
        printf("Select option: ");
        
        int c = getch();
        printf("%c\n", c);
        
        switch (c)
        {
            case '1':
                discoverServers();
                break;
            case '2':
                if (!discoveredServers_.empty())
                {
                    printf("Select server (1-%zu): ", discoveredServers_.size());
                    int serverChoice = getch() - '1';
                    if (serverChoice >= 0 && serverChoice < discoveredServers_.size())
                    {
                        // 自动配置连接参数
                        Config config;
                        const auto& server = discoveredServers_[serverChoice];
                        config.serverAddress = server.serverAddress;
                        config.localAddress = server.localAddress;
                        
                        if (server.serverDescription.ConnectionMulticast)
                        {
                            config.connectionType = ConnectionType_Multicast;
                            char multicastAddr[kNatNetIpv4AddrStrLenMax];
                            snprintf(multicastAddr, sizeof(multicastAddr),
                                     "%" PRIu8 ".%" PRIu8".%" PRIu8".%" PRIu8"",
                                     server.serverDescription.ConnectionMulticastAddress[0],
                                     server.serverDescription.ConnectionMulticastAddress[1],
                                     server.serverDescription.ConnectionMulticastAddress[2],
                                     server.serverDescription.ConnectionMulticastAddress[3]);
                            config.multicastAddress = multicastAddr;
                        }
                        else
                        {
                            config.connectionType = ConnectionType_Unicast;
                        }
                        
                        connect(config);
                    }
                }
                else
                {
                    printf("No servers discovered. Run discovery first.\n");
                }
                break;
            case '3':
                {
                    auto descriptions = getDataDescriptions();
                    printf("Got %zu data descriptions\n", descriptions.size());
                    // 清理内存
                    for (auto desc : descriptions)
                    {
                        NatNet_FreeDescriptions(desc);
                    }
                }
                break;
            case '4':
                // 开始/停止记录数据
                break;
            case '5':
                disconnect();
                break;
            case 'q':
                running = false;
                break;
            default:
                printf("Invalid option\n");
                break;
        }
    }
}

bool NatNetClientWrapper::internalConnect()
{
    if (!client_)
        return false;
    
    // 断开现有连接
    client_->Disconnect();
    
    // 设置连接参数
    sNatNetClientConnectParams connectParams;
    connectParams.connectionType = config_.connectionType;
    connectParams.serverAddress = config_.serverAddress.c_str();
    connectParams.localAddress = config_.localAddress.c_str();
    connectParams.multicastAddress = config_.multicastAddress.c_str();
    connectParams.serverCommandPort = 1510;  // 默认端口
    connectParams.serverDataPort = 1511;     // 默认端口
    
    // 连接服务器
    int retCode = client_->Connect(connectParams);
    if (retCode != ErrorCode_OK)
    {
        printf("Unable to connect to server. Error code: %d\n", retCode);
        return false;
    }
    
    // 获取服务器描述
    memset(&serverDescription_, 0, sizeof(serverDescription_));
    ErrorCode ret = client_->GetServerDescription(&serverDescription_);
    if (ret != ErrorCode_OK || !serverDescription_.HostPresent)
    {
        printf("Unable to get server description.\n");
        return false;
    }
    
    printf("Connected to server: %s\n", serverDescription_.szHostComputerName);
    printf("Application: %s (ver. %d.%d.%d.%d)\n", 
           serverDescription_.szHostApp,
           serverDescription_.HostAppVersion[0],
           serverDescription_.HostAppVersion[1],
           serverDescription_.HostAppVersion[2],
           serverDescription_.HostAppVersion[3]);
    
    // 获取帧率
    void* pResult;
    int nBytes;
    ret = client_->SendMessageAndWait("FrameRate", &pResult, &nBytes);
    if (ret == ErrorCode_OK)
    {
        float frameRate = *((float*)pResult);
        printf("Mocap Framerate: %3.2f\n", frameRate);
    }
    
    // 获取模拟采样率
    ret = client_->SendMessageAndWait("AnalogSamplesPerMocapFrame", &pResult, &nBytes);
    if (ret == ErrorCode_OK)
    {
        analogSamplesPerMocapFrame_ = *((int*)pResult);
        printf("Analog Samples Per Mocap Frame: %d\n", analogSamplesPerMocapFrame_);
    }
    
    return true;
}

void NatNetClientWrapper::writeHeader(sDataDescriptions* pBodyDefs)
{
    if (!outputFile_ || !pBodyDefs || pBodyDefs->nDataDescriptions == 0)
        return;
    
    if (pBodyDefs->arrDataDescriptions[0].type != Descriptor_MarkerSet)
        return;
    
    sMarkerSetDescription* pMS = pBodyDefs->arrDataDescriptions[0].Data.MarkerSetDescription;
    
    fprintf(outputFile_, "<MarkerSet>\n\n");
    fprintf(outputFile_, "<Name>\n%s\n</Name>\n\n", pMS->szName);
    
    fprintf(outputFile_, "<Markers>\n");
    for (int i = 0; i < pMS->nMarkers; i++)
    {
        fprintf(outputFile_, "%s\n", pMS->szMarkerNames[i]);
    }
    fprintf(outputFile_, "</Markers>\n\n");
    
    fprintf(outputFile_, "<Data>\n");
    fprintf(outputFile_, "Frame#\t");
    for (int i = 0; i < pMS->nMarkers; i++)
    {
        fprintf(outputFile_, "M%dX\tM%dY\tM%dZ\t", i, i, i);
    }
    fprintf(outputFile_, "\n");
}

void NatNetClientWrapper::writeFrame(sFrameOfMocapData* data)
{
    if (!outputFile_)
        return;
    
    fprintf(outputFile_, "%d", data->iFrame);
    for (int i = 0; i < data->MocapData->nMarkers; i++)
    {
        fprintf(outputFile_, "\t%.5f\t%.5f\t%.5f", 
                data->MocapData->Markers[i][0], 
                data->MocapData->Markers[i][1], 
                data->MocapData->Markers[i][2]);
    }
    fprintf(outputFile_, "\n");
}

void NatNetClientWrapper::writeFooter()
{
    if (!outputFile_)
        return;
    
    fprintf(outputFile_, "</Data>\n\n");
    fprintf(outputFile_, "</MarkerSet>\n");
}

// 静态回调函数
void NATNET_CALLCONV NatNetClientWrapper::staticDataHandler(sFrameOfMocapData* data, void* pUserData)
{
    NatNetClientWrapper* wrapper = static_cast<NatNetClientWrapper*>(pUserData);
    if (wrapper && wrapper->dataCallback_)
    {
        wrapper->dataCallback_(data);
    }
    
    // 默认数据打印
    printf("FrameID: %d, Timestamp: %3.2lf\n", data->iFrame, data->fTimestamp);
    
    // 写入文件
    if (wrapper && wrapper->outputFile_)
    {
        wrapper->writeFrame(data);
    }
}

void NATNET_CALLCONV NatNetClientWrapper::staticMessageHandler(Verbosity msgType, const char* msg)
{
    // 默认消息处理
    if (msgType < Verbosity_Info)
        return;
    
    const char* prefix = "";
    switch (msgType)
    {
        case Verbosity_Debug: prefix = "[DEBUG]"; break;
        case Verbosity_Info: prefix = "[INFO]"; break;
        case Verbosity_Warning: prefix = "[WARN]"; break;
        case Verbosity_Error: prefix = "[ERROR]"; break;
        default: prefix = "[?????]"; break;
    }
    
    printf("%s: %s\n", prefix, msg);
}

void NATNET_CALLCONV NatNetClientWrapper::staticServerDiscoveredCallback(
    const sNatNetDiscoveredServer* pDiscoveredServer, void* pUserContext)
{
    NatNetClientWrapper* wrapper = static_cast<NatNetClientWrapper*>(pUserContext);
    if (wrapper)
    {
        wrapper->discoveredServers_.push_back(*pDiscoveredServer);
        
        if (wrapper->serverDiscoveredCallback_)
        {
            wrapper->serverDiscoveredCallback_(pDiscoveredServer);
        }
        
        // 默认打印
        char serverHotkey = '.';
        if (wrapper->discoveredServers_.size() < 9)
        {
            serverHotkey = static_cast<char>('1' + wrapper->discoveredServers_.size());
        }
        
        printf("[%c] %s %d.%d at %s ",
               serverHotkey,
               pDiscoveredServer->serverDescription.szHostApp,
               pDiscoveredServer->serverDescription.HostAppVersion[0],
               pDiscoveredServer->serverDescription.HostAppVersion[1],
               pDiscoveredServer->serverAddress);
        
        if (pDiscoveredServer->serverDescription.bConnectionInfoValid)
        {
            printf("(%s)\n", pDiscoveredServer->serverDescription.ConnectionMulticast ? "multicast" : "unicast");
        }
        else
        {
            printf("(Legacy server)\n");
        }
    }
}