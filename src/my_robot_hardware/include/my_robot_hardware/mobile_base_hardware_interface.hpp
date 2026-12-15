#ifndef MOBILE_BASE_HARDWARE_INTERFACE_HPP
#define MOBILE_BASE_HARDWARE_INTERFACE_HPP

#include <hardware_interface/system_interface.hpp>

#include "my_robot_hardware/xl330_driver.hpp"

namespace mobile_base_hardware {
// MobileBaseHardwareInterface
class MobileBaseHardwareInterface : public hardware_interface::SystemInterface
{
   public:
    // SystemInterface methods 实现on_init
    // hardware_interface::CallbackReturn on_init(
    // const hardware_interface::HardwareComponentInterfaceParams& params) override;

    // Lifecycle methods
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& pre) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& pre) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& pre) override;

    // SystemInterface methods
    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

   private:
    std::shared_ptr<XL330Driver> xl330_driver_;
    int left_motor_id_;
    int right_motor_id_;
    std::string port_;
};

}  // namespace mobile_base_hardware
#endif  // MOBILE_BASE_HARDWARE_INTERFACE_HPP
