#include "my_robot_hardware/mobile_base_hardware_interface.hpp"

namespace mobile_base_hardware {

hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_init(const hardware_interface::HardwareInfo& info) {
    if (hardware_interface::StateInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    info_ = info;
    left_motor_id_ = std::stoi(info_.hardware_parameters["left_motor_id"]);

    right_motor_id_ = std::stoi(info_.hardware_parameters["right_motor_id"]);
    port_ = info_.hardware_parameters["dynamixel_port"];
    xl330_driver_ = std::make_shared<XL330Driver>(port_);
}
hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_configure(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    if (xl330_driver_->init() != 0) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_activate(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    // initial state
    set_state("left_wheel_joint/velocity", 0.0);
    set_state("right_wheel_joint/velocity", 0.0);
    set_state("left_wheel_joint/position", 0.0);
    set_state("right_wheel_joint/position", 0.0);

    xl330_driver_->activateWithVelocityMode(left_motor_id_);
    xl330_driver_->activateWithVelocityMode(right_motor_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_deactivate(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    xl330_driver_->deactivate(left_motor_id_);
    xl330_driver_->deactivate(right_motor_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MobileBaseHardwareInterface::read(const rclcpp::Time& time,
                                                                  const rclcpp::Duration& period) {
    (void)time;
    double left_vel = xl330_driver_->getVelocityRadianPerSec(left_motor_id_);
    double right_vel = xl330_driver_->getVelocityRadianPerSec(right_motor_id_);
    set_state("left_wheel_joint/velocity", left_vel);
    set_state("right_wheel_joint/velocity", right_vel);
    set_state("left_wheel_joint/position", get_state("left_wheel_joint/position") + left_vel * period.seconds());
    set_state("right_wheel_joint/position", get_state("right_wheel_joint/position") + right_vel * period.seconds());

    return hardware_interface::return_type::OK;
}
hardware_interface::return_type MobileBaseHardwareInterface::write(const rclcpp::Time& time,
                                                                   const rclcpp::Duration& period) {
    (void)time;
    (void)period;
    xl330_driver_->setTargetVelocityRadianPerSec(left_motor_id_, get_command("left_wheel_joint/velocity"));
    xl330_driver_->setTargetVelocityRadianPerSec(right_motor_id_, get_command("right_wheel_joint/velocity"));

    return hardware_interface::return_type::OK;
}
}  // namespace mobile_base_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(mobile_base_hardware::MobileBaseHardwareInterface, hardware_interface::SystemInterface);
