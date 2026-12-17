#pragma once

#include "hardware_interface/system_interface.hpp"
#include "my_robot_hardware/xl330_driver.hpp"

namespace arm_hardware {
class ArmHardwareInterface : public hardware_interface::SystemInterface
{
    // SystemInterface methods
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

    // Lifecycle methods
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& pre) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& pre) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& pre) override;

    // SystemInterface methods
    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    // 导出接口方法

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

   private:
    std::shared_ptr<XL330Driver> xl330_driver_;

    int xl330_id_;
    std::string xl330_port_name_;

    // 状态和命令变量
    double hw_states_position_;
    double hw_commands_position_;
};
}  // namespace arm_hardware
