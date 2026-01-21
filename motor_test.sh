#!/bin/bash

# 加载ROS2环境
source /home/ubuntu/data/param/ros2_setup.bash
source /home/ubuntu/ros2ws/install/setup.bash

# ========== 修正1：根据最新活动表，使用正确的关节ID ==========
# 右臂关节ID
RIGHT_SHOULDER_PITCH=21  # 右肩关节俯仰（活动范围：-170°~+170°）
RIGHT_SHOULDER_ROLL=22   # 右肩关节翻滚（活动范围：-150°~+15°）
RIGHT_SHOULDER_YAW=23    # 右肩关节偏航（活动范围：-170°~+170°）
RIGHT_ELBOW_PITCH=24     # 右肘关节俯仰（活动范围：-150°~+15°）
RIGHT_WRIST_YAW=25       # 右腕关节偏航（活动范围：-170°~+170°）
RIGHT_WRIST_PITCH=26     # 右腕关节俯仰（活动范围：-45°~+60°）
RIGHT_WRIST_ROLL=27      # 右腕关节翻滚（活动范围：-75°~+95°）

# 定义夹爪控制话题
RIGHT_GRIPPER_CMD="/inspire_gripper/right_command"

# 定义通用参数
ARM_SPEED=0.15
ARM_CURRENT=3.0
GRIPPER_SPEED=40.0
GRIPPER_EFFORT=25.0

echo "===== 开始执行右前臂胸口位置抓瓶序列 ====="

# ========== 修正2：根据最新活动范围，调整关节位置参数 ==========

# 1. 右肩关节前探（核心动作）
echo "1. 右肩关节前探，伸至胸口位置..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_SHOULDER_PITCH"'
  pos: -0.8  # 对应约45°，在-170°~+170°范围内
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 2

# 2. 右肘关节伸展（小臂向前伸直）
echo "2. 右肘关节伸展，小臂抬平对准瓶子..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_ELBOW_PITCH"'
  pos: -0.5  # 对应约-28.6°，在-150°~+15°范围内
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 2

# 3. 右腕关节调整（手腕抬平）
echo "3. 调整右腕关节，夹爪水平对准瓶身..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_WRIST_PITCH"'
  pos: 0.0  # 对应0°，在-45°~+60°范围内
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
- name: '"$RIGHT_WRIST_ROLL"'
  pos: 0.1  # 对应约5.7°，在-75°~+95°范围内
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 1.5

# 4. 右夹爪闭合
echo "4. 夹爪闭合，夹紧瓶子..."
ros2 topic pub -1 "$RIGHT_GRIPPER_CMD" sensor_msgs/msg/JointState 'header: {}
name: ["MOTOR_GRIPPER_RIGHT"]
position: [15.0]
velocity: ['"$GRIPPER_SPEED"']
effort: ['"$GRIPPER_EFFORT"']
' &

wait

# 5. 轻微回拉
echo "5. 轻微回拉手臂，离开胸口前方..."
ros2 topic pub -1 /arm/cmd_pos bodyctrl_msgs/msg/CmdSetMotorPosition 'header: {}
cmds:
- name: '"$RIGHT_SHOULDER_PITCH"'
  pos: 0.2
  spd: '"$ARM_SPEED"'
  cur: '"$ARM_CURRENT"'
'
sleep 2

echo "===== 右前臂抓瓶序列执行完毕！====="
