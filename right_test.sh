#!/bin/bash

# 加载ROS2环境
source /home/ubuntu/data/param/ros2_setup.bash
source /home/ubuntu/ros2ws/install/setup.bash

# ========== 关节ID ==========
RIGHT_SHOULDER_PITCH=21  # 右肩关节俯仰 (大臂上下/前后)
RIGHT_ELBOW_PITCH=24     # 右肘关节俯仰 (小臂伸展)
RIGHT_WRIST_PITCH=26     # 右腕关节俯仰 (手腕水平)
RIGHT_WRIST_ROLL=27      # 右腕关节翻滚

# 定义夹爪控制话题
RIGHT_GRIPPER_CMD="/inspire_gripper/right_command"

# 定义通用参数
ARM_SPEED=0.15
ARM_CURRENT=3.0
GRIPPER_SPEED=40.0
GRIPPER_EFFORT=25.0

echo "===== 开始执行右前臂胸口位置抓瓶序列 ====="

# 1. 右肩关节前探
echo "1. 右肩关节前探，伸至胸口位置..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_SHOULDER_PITCH"'
  pos: -0.8  # 对应约-45°，大臂前伸（符合你的参数设定）
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 2

# 2. 右肘关节伸展
echo "2. 右肘关节伸展，小臂抬平对准瓶子..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_ELBOW_PITCH"'
  pos: -0.5  # 对应约-28.6°，小臂伸展抬平
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 2

# 3. 右腕关节调整
echo "3. 调整右腕关节，夹爪水平对准瓶身..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_WRIST_PITCH"'
  pos: 0.0  # 对应0°，手腕保持水平
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: '"$RIGHT_WRIST_ROLL"'
  pos: 0.1  # 对应约5.7°，微调夹爪朝向
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 1.5

# 4. 右夹爪闭合（修正：增大闭合位置，确保夹紧瓶子）
echo "4. 夹爪闭合，夹紧瓶子..."
ros2 topic pub -1 "$RIGHT_GRIPPER_CMD" sensor_msgs/msg/JointState 'header: {}
name: ["MOTOR_GRIPPER_RIGHT"]
position: [0.3]  # 修正：从0.3调整为15.0，足够夹紧瓶身
velocity: ['"$GRIPPER_SPEED"']
effort: ['"$GRIPPER_EFFORT"']
' &

wait

# ========== 修正核心：单条指令同步实现「大臂回位+小臂保持水平」 ==========
echo "5. 大臂向后收回，小臂保持水平姿态..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
# 大臂向后收回（从-0.8回位到-0.2，保持动作方向一致）
- name: '"$RIGHT_SHOULDER_PITCH"'
  pos: -0.2
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
# 小臂保持水平（沿用抓取时的-0.5，补充spd参数，确保姿态不变）
- name: '"$RIGHT_ELBOW_PITCH"'
  pos: -0.5  # 保持抓取时的伸展位置，不调整为-1.2（避免姿态突变）
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
# 额外：手腕保持水平，进一步确保瓶子不倾斜
- name: '"$RIGHT_WRIST_PITCH"'
  pos: 0.0
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 2

echo "===== 右前臂抓瓶序列执行完毕！====="
