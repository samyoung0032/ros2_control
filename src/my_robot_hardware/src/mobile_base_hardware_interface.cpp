#include "my_robot_hardware/mobile_base_hardware_interface.hpp"

#include <cmath>
#include <iostream>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace mobile_base_interface {
hardware_interface::CallbackReturn MobileBaseInterface::on_init(const hardware_interface::HardwareInfo& info) {
    RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "MobileBaseInterface::on_init");

    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    // info = info_;
    auto type = info.type;
    RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "type: %s", type.c_str());

    // 验证硬件信息
    if (info.joints.size() != 2) {
        RCLCPP_ERROR(rclcpp::get_logger("MobileBaseInterface"), "Expected 2 joints, got %zu", info.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 初始化硬件参数
    xl330_id_ = std::stoi(info.hardware_parameters.at("motor_id"));
    xl330_port_name_ = info.hardware_parameters.at("port_name");

    // 初始化状态和命令变量
    hw_states_position_right_ = 0.0;
    hw_states_velocity_right_ = 0.0;
    hw_commands_velocity_right_ = 0.0;

    hw_states_position_left_ = 0.0;
    hw_states_velocity_left_ = 0.0;
    hw_commands_velocity_left_ = 0.0;

    return hardware_interface::CallbackReturn::SUCCESS;
}
// Lifecycle methods
hardware_interface::CallbackReturn MobileBaseInterface::on_configure(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "MobileBaseInterface::on_configure");

    xl330_driver_ = std::make_shared<XL330Driver>(xl330_port_name_);
    if (xl330_driver_->init() != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("MobileBaseInterface"), "Failed to initialize XL330 driver");
        std::cout << "Failed to initialize XL330 driver" << std::endl;
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 我的版本SystemInterface 中 没有joint_command_interfaces_ 和 joint_state_interfaces_
    // 需要用info中的joints取提取构造

    // for (const auto& [name, descr] : joint_command_interfaces_) {
    //     RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "Command interface name: %s", name.c_str());
    // }

    // for (const auto& [name, descr] : joint_state_interfaces_) {
    //     RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "State interface name: %s", name.c_str());
    // }

    return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn MobileBaseInterface::on_activate(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    xl330_driver_->activateWithVelocityMode(xl330_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn MobileBaseInterface::on_deactivate(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    xl330_driver_->deactivate(xl330_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

// SystemInterface methods
hardware_interface::return_type MobileBaseInterface::read(const rclcpp::Time& time, const rclcpp::Duration& period) {
    (void)time;

    // 读取电机速度
    double velocity = xl330_driver_->getVelocityRadianPerSec(xl330_id_);
    if (std::abs(velocity) < 0.03) {
        velocity = 0.0;
    }

    // 更新状态
    hw_states_velocity_right_ = velocity;
    hw_states_position_right_ += velocity * period.seconds();

    hw_states_velocity_left_ = velocity;
    hw_states_position_left_ += velocity * period.seconds();

    return hardware_interface::return_type::OK;
}
hardware_interface::return_type MobileBaseInterface::write(const rclcpp::Time& time, const rclcpp::Duration& period) {
    (void)time;
    (void)period;

    // 写入电机速度
    double velocity_right = hw_commands_velocity_right_;
    double velocity_left = hw_commands_velocity_left_;

    if (xl330_driver_) {
        xl330_driver_->setTargetVelocityRadianPerSec(xl330_id_, velocity_right);
        xl330_driver_->setTargetVelocityRadianPerSec(xl330_id_, -1.0 * velocity_left);
    } else {
        RCLCPP_ERROR(rclcpp::get_logger("MobileBaseInterface"), "XL330 driver not initialized");
    }
    RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "hw_commands_velocity_right_: %f",
                hw_commands_velocity_right_);
    RCLCPP_INFO(rclcpp::get_logger("MobileBaseInterface"), "hw_commands_velocity_left_: %f",
                hw_commands_velocity_left_);

    return hardware_interface::return_type::OK;
}

// 导出配置
std::vector<hardware_interface::StateInterface> MobileBaseInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    // 添加右轮状态接口
    state_interfaces.emplace_back(
        hardware_interface::StateInterface("base_right_wheel_joint", "position", &hw_states_position_right_));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface("base_right_wheel_joint", "velocity", &hw_states_velocity_right_));

    // 添加左轮状态接口
    state_interfaces.emplace_back(
        hardware_interface::StateInterface("base_left_wheel_joint", "position", &hw_states_position_left_));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface("base_left_wheel_joint", "velocity", &hw_states_velocity_left_));

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> MobileBaseInterface::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    // 添加右轮命令接口
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface("base_right_wheel_joint", "velocity", &hw_commands_velocity_right_));

    // 添加左轮命令接口
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface("base_left_wheel_joint", "velocity", &hw_commands_velocity_left_));

    return command_interfaces;
}

}  // namespace mobile_base_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mobile_base_interface::MobileBaseInterface, hardware_interface::SystemInterface)
