#include <iostream>
#include <cstring>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <stdint.h>

// -------------------------- 配置参数（适配Motive 2.3） --------------------------
#define NATNET_MULTICAST_IP "239.255.42.99"  // Motive 2.3默认组播IP
#define MOTIVE_SERVER_IP "192.168.41.66"     // 动捕主机IP
#define LOCAL_UBUNTU_IP "192.168.41.2"       // Ubuntu主机IP
#define NATNET_DATA_PORT 1511                // Motive 2.3默认UDP数据端口
#define BUFFER_SIZE 8192                     // 接收缓冲区大小
#define MAX_RIGID_BODIES 16                  // 最大支持解析16个刚体

// -------------------------- 关键：取消结构体内存对齐（解决数据偏移问题） --------------------------
#pragma pack(push, 1)  // 强制按1字节对齐，禁用编译器内存填充优化

// NatNet 2.x/3.0 协议头部（Motive 2.3使用，包含协议标识）
struct NatNetProtocolHeader {
    char signature[4];       // 协议标识，固定为"NatN"（NatNet前4个字符）
    uint16_t versionMajor;   // 主版本号（Motive 2.3对应2或3）
    uint16_t versionMinor;   // 次版本号
};

// NatNet 2.x/3.0 帧头结构（Motive 2.3对应，需字节序转换）
struct NatNetFrameHeader {
    uint16_t frameNumber;    // 帧号（16位，需ntohs转换）
    uint32_t timestamp;      // 时间戳（毫秒，32位，需ntohl转换）
    uint16_t rigidBodyCount; // 刚体数量（16位，需ntohs转换）
};

// NatNet 2.x/3.0 刚体数据结构（Motive 2.3对应）
struct NatNetRigidBody {
    int32_t id;              // 刚体ID（32位，需ntohl转换）
    float position[3];       // 三维位置（x, y, z，米，浮点型无需字节序转换）
    float quaternion[4];     // 四元数姿态（w, x, y, z，浮点型无需字节序转换）
    uint8_t trackedState;    // 跟踪状态（1=正常，0=丢失，8位无需转换）
};

#pragma pack(pop)  // 恢复默认内存对齐

// -------------------------- 核心函数：初始化组播UDP Socket --------------------------
int initUdpSocket() {
    // 1. 创建UDP Socket
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        perror("错误：创建UDP Socket失败");
        return -1;
    }

    // 2. 绑定本地端口（接收所有网卡的组播数据）
    struct sockaddr_in localAddr;
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    localAddr.sin_port = htons(NATNET_DATA_PORT);

    if (bind(sockfd, (struct sockaddr*)&localAddr, sizeof(localAddr)) < 0) {
        perror("错误：绑定UDP端口失败");
        close(sockfd);
        return -1;
    }

    // 3. 加入Motive 2.3默认组播组
    struct ip_mreq mreq;
    memset(&mreq, 0, sizeof(mreq));
    if (inet_pton(AF_INET, NATNET_MULTICAST_IP, &mreq.imr_multiaddr) <= 0) {
        perror("错误：组播IP格式无效");
        close(sockfd);
        return -1;
    }
    if (inet_pton(AF_INET, LOCAL_UBUNTU_IP, &mreq.imr_interface) <= 0) {
        perror("错误：本地IP格式无效");
        close(sockfd);
        return -1;
    }
    if (setsockopt(sockfd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
        perror("错误：加入组播组失败");
        close(sockfd);
        return -1;
    }

    std::cout << "组播UDP Socket初始化成功，已加入组播组：" << NATNET_MULTICAST_IP << std::endl;
    return sockfd;
}

// -------------------------- 核心函数：解析Motive 2.3 NatNet数据（含字节序转换） --------------------------
void parseMotive23Data(char* buffer, int recvLen) {
    // 1. 校验数据包最小长度（至少包含协议头部+帧头）
    const int MIN_PACKET_LEN = sizeof(NatNetProtocolHeader) + sizeof(NatNetFrameHeader);
    if (recvLen < MIN_PACKET_LEN) {
        return;
    }

    // 2. 解析并校验NatNet协议头部
    NatNetProtocolHeader* protoHeader = (NatNetProtocolHeader*)buffer;
    if (strncmp(protoHeader->signature, "NatN", 4) != 0) {
        // 非有效NatNet数据包，直接过滤
        return;
    }

    // 3. 解析帧头（关键：进行字节序转换，大端→小端）
    NatNetFrameHeader* frameHeader = (NatNetFrameHeader*)(buffer + sizeof(NatNetProtocolHeader));
    uint16_t frameNumber = ntohs(frameHeader->frameNumber);        // 16位数据字节序转换
    uint32_t timestamp = ntohl(frameHeader->timestamp);            // 32位数据字节序转换
    uint16_t rigidBodyCount = ntohs(frameHeader->rigidBodyCount);  // 16位数据字节序转换

    // 4. 校验刚体数量合理性
    if (rigidBodyCount == 0 || rigidBodyCount > MAX_RIGID_BODIES) {
        return;
    }

    // 5. 打印帧信息（有效数据）
    std::cout << "\n==================== 帧信息 ====================" << std::endl;
    std::cout << "帧号：" << frameNumber << std::endl;
    std::cout << "时间戳：" << timestamp << " 毫秒" << std::endl;
    std::cout << "刚体数量：" << rigidBodyCount << std::endl;

    // 6. 解析刚体数据（定位到刚体数据起始位置，浮点型无需字节序转换）
    NatNetRigidBody* rigidBodies = (NatNetRigidBody*)(buffer + sizeof(NatNetProtocolHeader) + sizeof(NatNetFrameHeader));
    std::cout << "\n==================== 刚体数据 ====================" << std::endl;

    for (int i = 0; i < rigidBodyCount; i++) {
        // 刚体ID为32位整数，需进行字节序转换
        int32_t rigidId = ntohl(rigidBodies[i].id);

        std::cout << "--- 刚体 " << i+1 << " ---" << std::endl;
        std::cout << "刚体ID：" << rigidId << std::endl;
        std::cout << "跟踪状态：" << (rigidBodies[i].trackedState ? "正常" : "丢失") << std::endl;
        std::cout << "三维位置：(" << rigidBodies[i].position[0] << ", " 
                  << rigidBodies[i].position[1] << ", " 
                  << rigidBodies[i].position[2] << ") 米" << std::endl;
        std::cout << "四元数姿态：(" << rigidBodies[i].quaternion[0] << ", " 
                  << rigidBodies[i].quaternion[1] << ", " 
                  << rigidBodies[i].quaternion[2] << ", " 
                  << rigidBodies[i].quaternion[3] << ")" << std::endl;
    }
}

// -------------------------- 主函数：接收并解析Motive 2.3数据 --------------------------
int main() {
    std::cout << "==================== 开始测试Motive 2.3数据流 ====================" << std::endl;
    int sockfd = initUdpSocket();
    if (sockfd < 0) {
        std::cerr << "致命错误：UDP Socket初始化失败，无法继续运行" << std::endl;
        return -1;
    }

    char buffer[BUFFER_SIZE];
    struct sockaddr_in senderAddr;
    socklen_t senderAddrLen = sizeof(senderAddr);
    std::cout << "等待接收Motive 2.3数据...（按Ctrl+C停止）" << std::endl;

    while (true) {
        // 接收UDP数据包
        int recvLen = recvfrom(sockfd, buffer, BUFFER_SIZE, 0, (struct sockaddr*)&senderAddr, &senderAddrLen);
        if (recvLen < 0) {
            perror("错误：接收数据包失败");
            continue;
        }

        // 过滤非动捕主机的数据包
        char senderIp[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &senderAddr.sin_addr, senderIp, INET_ADDRSTRLEN);
        if (strcmp(senderIp, MOTIVE_SERVER_IP) != 0) {
            continue;
        }

        // 解析有效NatNet数据包
        parseMotive23Data(buffer, recvLen);
    }

    close(sockfd);
    return 0;
}
