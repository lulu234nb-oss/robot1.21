#!/bin/bash

# 加载ROS2环境（确保环境正确加载，优先识别消息类型和话题）
source /home/ubuntu/data/param/ros2_setup.bash
source /home/ubuntu/ros2ws/install/setup.bash

# 定义通用参数（统一配置，便于后续调整）
ARM_SPEED=0.2
ARM_CURRENT=3.0
GRIPPER_SPEED=50.0
GRIPPER_EFFORT=30.0

# 定义夹爪控制话题
LEFT_GRIPPER_CMD="/inspire_gripper/left_command"
RIGHT_GRIPPER_CMD="/inspire_gripper/right_command"

echo "===== 开始执行一键归位 ====="
echo "1. 手臂关节归位（左臂11-17，右臂21-27）..."

# 核心优化：采用单引号+变量拼接，保证YAML格式完整，ROS2能正确解析
# 直接罗列11-17、21-27所有关节，统一归位到0.0
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
# 左臂关节 11-17 归位
- name: 11
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 12
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 13
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 14
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 15
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 16
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 17
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
# 右臂关节 21-27 归位
- name: 21
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 22
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 23
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 24
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 25
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 26
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: 27
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
# 延长休眠时间，确保所有关节（14个）都完成归位动作
sleep 5

# 2. 夹爪张开归位
echo "2. 夹爪张开归位..."
ros2 topic pub -1 "$LEFT_GRIPPER_CMD" sensor_msgs/msg/JointState 'header: {}
name: ["MOTOR_GRIPPER_LEFT"]
position: [0.0]
velocity: ['"$GRIPPER_SPEED"']
effort: ['"$GRIPPER_EFFORT"']
' &

ros2 topic pub -1 "$RIGHT_GRIPPER_CMD" sensor_msgs/msg/JointState 'header: {}
name: ["MOTOR_GRIPPER_RIGHT"]
position: [0.0]
velocity: ['"$GRIPPER_SPEED"']
effort: ['"$GRIPPER_EFFORT"']
' &

wait

echo "===== 一键归位执行完毕（左臂11-17、右臂21-27已归零，夹爪已张开）====="
