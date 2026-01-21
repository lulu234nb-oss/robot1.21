# 最低CMake版本要求（兼容大部分Ubuntu环境，可根据实际环境提升）
cmake_minimum_required(VERSION 3.10)

# 项目名称（自定义，可修改）
project(OptiTrack_Mocap_Test)

# 1. 指定C++编译标准（必须C++11及以上，适配封装代码中的std::mutex/std::atomic）
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON) # 强制使用指定的C++标准，不兼容则报错

# 2. 配置头文件搜索路径（对应原Makefile的 -I../../include）
include_directories(
    ../../include  # NatNet SDK头文件路径（和原Makefile一致）
    ./             # 当前目录（确保能找到封装头文件OptiTrack_NatNet_Data_Receiver.h）
)

# 3. 配置库文件搜索路径（对应原Makefile的 -L../../lib）
link_directories(
    ../../lib  # NatNet SDK库文件路径（和原Makefile一致）
)

# 4. 定义可执行文件，同时添加两个源文件（SampleClient.cpp + test.cpp）
add_executable(
    test_client  # 生成的可执行文件名称（和之前编译命令的输出名称一致）
    SampleClient.cpp  # 封装实现文件
    test.cpp           # 测试客户端文件
)

# 5. 链接依赖库（对应原Makefile的 -lNatNet，补充线程库pthread）
target_link_libraries(
    test_client
    NatNet  # NatNet SDK核心库（对应原Makefile的 -lNatNet）
    pthread # 线程库（适配封装代码中的std::mutex/std::atomic，原Makefile未提及但必须添加）
)

# 6. 可选：配置清理目标（对应原Makefile的clean，删除可执行文件）
add_custom_target(
    clean_all
    COMMAND rm -f ${CMAKE_BINARY_DIR}/test_client
    COMMENT "清理生成的可执行文件test_client"
)
