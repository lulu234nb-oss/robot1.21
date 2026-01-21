#include <iostream>
#include <cstdlib>   
#include <string>    
#include <sys/wait.h>

using namespace std;

int main(int argc, char** argv)
{
    // 关键修改：用bash -c 包裹完整命令，解决source无法执行的问题
    // 注意：外层用双引号，内部YAML用单引号，避免引号嵌套冲突；环境路径保持你的原始路径
    const char* pub_cmd = "bash -c \"source /home/ubuntu/data/param/ros2_setup.bash && source /home/ubuntu/ros2ws/install/setup.bash && ros2 topic pub /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition '{header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''''}, cmds: [{name: 11, pos: -0.6, spd: 0.3, cur: 3.0}]}' --once\"";

    cout << "发布指令..." << endl;
    cout << "执行的命令：" << pub_cmd << endl;
    int ret = system(pub_cmd);

    // 提取真实退出码
    int real_exit_code = WEXITSTATUS(ret);
    if(real_exit_code == 0)
    {
        cout << "手臂指令发布成功！" << endl;
    }
    else
    {
        cout << "手臂指令发布失败，system返回码：" << ret << endl;
        cout << "命令真实退出码：" << real_exit_code << endl;
    }

    return 0;
}
