#include "my_robot_hardware/arm_hardware_interface.hpp"

#include "rclcpp/rclcpp.hpp"
namespace arm_hardware {

hardware_interface::CallbackReturn ArmHardwareInterface::on_init(const hardware_interface::HardwareInfo& info) {
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(rclcpp::get_logger("ArmHardwareInterface"), "ArmHardwareInterface::on_init() failed");
        return hardware_interface::CallbackReturn::ERROR;
    }
    // info = info_;
    auto name = info.name;
    RCLCPP_INFO(rclcpp::get_logger("ArmHardwareInterface"), "ArmHardwareInterface::on_init() hardware_info: %s",
                name.c_str());

    xl330_id_ = std::stoi(info.hardware_parameters.at("id"));
    xl330_port_name_ = info.hardware_parameters.at("port_name");

    hw_states_position_ = 0.0;
    hw_commands_position_ = 0.0;

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_configure(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    xl330_driver_ = std::make_shared<XL330Driver>(xl330_port_name_);

    if (xl330_driver_->init() != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("ArmHardwareInterface"), "Failed to initialize XL330 driver");
        return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_activate(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    xl330_driver_->activateWithPositionMode(xl330_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_deactivate(const rclcpp_lifecycle::State& pre) {
    (void)pre;
    xl330_driver_->deactivate(xl330_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ArmHardwareInterface::read(const rclcpp::Time& time, const rclcpp::Duration& period) {
    (void)time;
    (void)period;
    double position = xl330_driver_->getPositionRadian(xl330_id_);

    hw_states_position_ = position;

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmHardwareInterface::write(const rclcpp::Time& time, const rclcpp::Duration& period) {
    (void)time;
    (void)period;
    xl330_driver_->setTargetPositionRadian(xl330_id_, hw_commands_position_);
    return hardware_interface::return_type::OK;
}

std::vector<hardware_interface::StateInterface> ArmHardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    state_interfaces.emplace_back(hardware_interface::StateInterface("arm_joint1", "position", &hw_states_position_));
    state_interfaces.emplace_back(hardware_interface::StateInterface("arm_joint2", "position", &hw_states_position_));

    return state_interfaces;
}
std::vector<hardware_interface::CommandInterface> ArmHardwareInterface::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    command_interfaces.emplace_back(
        hardware_interface::CommandInterface("arm_joint1", "position", &hw_commands_position_));
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface("arm_joint2", "position", &hw_commands_position_));
    return command_interfaces;
}
}  // namespace arm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(arm_hardware::ArmHardwareInterface, hardware_interface::SystemInterface);
