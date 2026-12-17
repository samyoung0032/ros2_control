#pragma once

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "xl330_driver.hpp"

namespace mobile_base_interface {

class MobileBaseInterface : public hardware_interface::SystemInterface
{
   public:
    // SystemInterface methods - 必须实现on_init
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

    // Lifecycle methods
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& pre) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& pre) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& pre) override;

    // SystemInterface methods
    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    // export interface methods
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

   private:
    std::shared_ptr<XL330Driver> xl330_driver_;

    int xl330_id_;
    std::string xl330_port_name_;
    // 状态和指令变量 - 双电机分别定义
    double hw_states_position_right_;
    double hw_states_velocity_right_;
    double hw_commands_velocity_right_;

    double hw_states_position_left_;
    double hw_states_velocity_left_;
    double hw_commands_velocity_left_;
};
}  // namespace mobile_base_interface
