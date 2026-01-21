#include"../include/arm_controller.hpp"

// ===================== 3. 优化后的控制命令封装函数（精准参数校验） =====================
/**
 * @brief 双臂关节 - 位置模式控制（精准关节参数限幅）
 */
int armSetPosition(uint16_t joint_id, float pos, float spd, float cur) {
    // 1. 获取关节参数+限幅（原有逻辑，无修改）
    JointParam joint_info = ArmJointParam::getJointParam(joint_id);
    float clamped_pos = clampValue(pos, joint_info.min_angle_rad, joint_info.max_angle_rad);
    float clamped_spd = clampValue(spd, 0.0f, joint_info.max_speed);
    float clamped_cur = clampValue(cur, CommonLimit::CURRENT_MIN, CommonLimit::CURRENT_MAX);

    std::string cmd = fmt::format(
        "{} {} {} {} "
        "'{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: \"\"}}, "
        "cmds: [{{name: {}, pos: {:.6f}, spd: {:.6f}, cur: {:.6f}}}]}}'",
        Ros2CmdConfig::CMD_PREFIX,
        Ros2CmdConfig::PUB_MODE_ONCE,
        TopicName::ARM_CMD_POS,          // 复用TopicName位置话题
        Ros2CmdConfig::MSG_TYPE_CMD_SET_MOTOR_POSITION,
        joint_id, clamped_pos, clamped_spd, clamped_cur
    );

    return system(cmd.c_str());
}


/**
 * @brief 双臂关节 - 力位混合模式控制（精准关节参数限幅）
 */
int armForcePositionControl(uint16_t joint_id, float kp, float kd, float pos, float spd, float tor) {
    // 1. 获取当前关节的专属精准参数
    JointParam joint_info = ArmJointParam::getJointParam(joint_id);
    
    // 2. 精准参数限幅（Kp/Kd、角度、速度、力矩分别限幅）
    float clamped_kp = clampValue(kp, joint_info.kp_min, joint_info.kp_max);
    float clamped_kd = clampValue(kd, joint_info.kd_min, joint_info.kd_max);
    float clamped_pos = clampValue(pos, joint_info.min_angle_rad, joint_info.max_angle_rad);
    float clamped_spd = clampValue(spd, 0.0f, joint_info.max_speed); // 速度下限为0
    float clamped_tor = clampValue(tor, CommonLimit::CURRENT_MIN, CommonLimit::CURRENT_MAX); // 力矩沿用电流范围

    // 3. 拼接ROS2命令并执行
    std::string cmd = fmt::format(
        "ros2 topic pub -1 {} bodyctrl_msgs/msg/CmdMotorCtrl "
        "'{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: \"\"}}, "
        "cmds: [{{name: {}, kp: {:.6f}, kd: {:.6f}, pos: {:.6f}, spd: {:.6f}, tor: {:.6f}}}]}}'",
        TopicName::ARM_CMD_CTRL, joint_id, clamped_kp, clamped_kd, clamped_pos, clamped_spd, clamped_tor
    );
    return system(cmd.c_str());
}

/**
 * @brief 双臂关节 - 速度模式控制（精准关节参数限幅）
 */
int armSetSpeed(uint16_t joint_id, float spd, float cur) {
    // 1. 获取关节参数+限幅（原有逻辑，无修改）
    JointParam joint_info = ArmJointParam::getJointParam(joint_id);
    float clamped_spd = clampValue(spd, 0.0f, joint_info.max_speed);
    float clamped_cur = clampValue(cur, CommonLimit::CURRENT_MIN, CommonLimit::CURRENT_MAX);

    // 2. 优化后的cmd拼接（规范fmt::format，完全复用常量）
    std::string cmd = fmt::format(
        "{} {} {} {} "
        "'{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: \"\"}}, "
        "cmds: [{{name: {}, spd: {:.6f}, cur: {:.6f}}}]}}'",
        Ros2CmdConfig::CMD_PREFIX,        // 固定命令前缀：ros2 topic pub
        Ros2CmdConfig::PUB_MODE_ONCE,     // 发布模式：--once
        TopicName::ARM_CMD_VEL,           // 复用TopicName中的速度话题（无硬编码）
        Ros2CmdConfig::MSG_TYPE_CMD_SET_MOTOR_SPEED, // 复用消息类型（无硬编码）
        joint_id, clamped_spd, clamped_cur
    );

    return system(cmd.c_str());
}


/**
 * @brief 双臂关节 - 电流模式控制（带参数限幅）
 */
int armSetCurrent(uint16_t joint_id, float cur_tor) {
    // 电流参数限幅（通用范围）
    float clamped_cur_tor = clampValue(cur_tor, CommonLimit::CURRENT_MIN, CommonLimit::CURRENT_MAX);

    std::string cmd = fmt::format(
        "ros2 topic pub -1 {} bodyctrl_msgs/msg/CmdSetMotorCurTor "
        "'{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: \"\"}}, "
        "cmds: [{{name: {}, cur_tor: {:.6f}, ctrl_status: 0}}]}}'",
        TopicName::ARM_CMD_CURRENT, joint_id, clamped_cur_tor
    );
    return system(cmd.c_str());
}

/**
 * @brief 双臂关节 - 标零（保持原有逻辑，无修改）
 */
int armSetZero(const std::vector<uint16_t>& joint_ids) {
    if (joint_ids.empty()) return -1;
    std::string id_str;
    for (size_t i = 0; i < joint_ids.size(); ++i) {
        id_str += std::to_string(joint_ids[i]);
        if (i != joint_ids.size() - 1) id_str += ",";
    }

    // 规范fmt::format拼接（无硬编码话题）
    std::string cmd = fmt::format(
        "{} {} {} {} "
        "'{{data: \"{}\"}}'",
        Ros2CmdConfig::CMD_PREFIX,
        Ros2CmdConfig::PUB_MODE_ONCE,
        TopicName::ARM_CMD_SET_ZERO,      // 复用TopicName标零话题
        Ros2CmdConfig::MSG_TYPE_STD_STRING,
        id_str
    );

    return system(cmd.c_str());
}


/**
 * @brief 夹爪控制（带参数限幅，保持原有逻辑）
 */
int gripperControl(uint16_t gripper_id, float pos, float vel, float effort) {
    // 1. 获取夹爪话题（复用TopicName，无硬编码）
    const char* gripper_topic = (gripper_id == MotorID::MOTOR_GRIPPER_LEFT) 
        ? TopicName::GRIPPER_LEFT_CMD 
        : TopicName::GRIPPER_RIGHT_CMD;

    float clamped_pos = clampValue(pos, CommonLimit::GRIPPER_MIN, CommonLimit::GRIPPER_MAX);
    float clamped_vel = clampValue(vel, CommonLimit::GRIPPER_MIN, CommonLimit::GRIPPER_MAX);
    float clamped_effort = clampValue(effort, CommonLimit::GRIPPER_MIN, CommonLimit::GRIPPER_MAX);

  
    std::string cmd = fmt::format(
        "{} {} {} {} "
        "'{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: \"\"}}, "
        "position: [{:.2f}], velocity: [{:.2f}], effort: [{:.2f}}}'",
        Ros2CmdConfig::CMD_PREFIX,
        Ros2CmdConfig::PUB_MODE_ONCE,
        gripper_topic,                   // 复用TopicName夹爪话题
        Ros2CmdConfig::MSG_TYPE_SENSOR_JOINT_STATE,
        clamped_pos, clamped_vel, clamped_effort
    );

    return system(cmd.c_str());
}

// 其余函数（头部控制、节点启动等）保持原有逻辑，如需优化头部参数可参考双臂方式
int headSetPosition(uint16_t joint_id, float pos, float spd, float cur) {
    // 头部关节暂用保守范围（可参考双臂方式补充精准参数）
    float clamped_pos = clampValue(pos, angleToRad(-180.0f), angleToRad(180.0f));
    float clamped_spd = clampValue(spd, 0.0f, 5.0f);
    float clamped_cur = clampValue(cur, CommonLimit::CURRENT_MIN, CommonLimit::CURRENT_MAX);

    std::string cmd = fmt::format(
        "ros2 topic pub -1 {} bodyctrl_msgs/msg/CmdSetMotorPosition "
        "'{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: \"\"}}, "
        "cmds: [{{name: {}, pos: {:.6f}, spd: {:.6f}, cur: {:.6f}}}]}}'",
        TopicName::HEAD_CMD_POS, joint_id, clamped_pos, clamped_spd, clamped_cur
    );
    return system(cmd.c_str());
}

// 其余未展示函数（headForcePositionControl、gripperSetMode等）保持原有实现，此处省略
