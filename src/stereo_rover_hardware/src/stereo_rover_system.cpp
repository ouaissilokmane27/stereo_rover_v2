#include "stereo_rover_hardware/stereo_rover_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace stereo_rover_hardware
{

hardware_interface::CallbackReturn StereoRoverSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Initialiser les vecteurs pour 2 roues (gauche, droite)
  hw_positions_.assign(2, 0.0);
  hw_velocities_.assign(2, 0.0);
  hw_commands_.assign(2, 0.0);

  // Lire les paramètres (hardcodé ici ou lus depuis l'URDF)
  port_ = "/dev/ttyUSB0"; 
  if (info.hardware_parameters.count("port") > 0) {
    port_ = info.hardware_parameters.at("port");
  }

  baud_rate_ = 115200;
  if (info.hardware_parameters.count("baud_rate") > 0) {
    baud_rate_ = std::stoi(info.hardware_parameters.at("baud_rate"));
  }

  enc_ticks_per_rev_ = 341.2; // 11 PPR * 31.02 ratio pour JGA370 approximatif
  if (info.hardware_parameters.count("enc_ticks_per_rev") > 0) {
    enc_ticks_per_rev_ = std::stod(info.hardware_parameters.at("enc_ticks_per_rev"));
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> StereoRoverSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_positions_[0]));
  state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[0]));
  
  state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[1].name, hardware_interface::HW_IF_POSITION, &hw_positions_[1]));
  state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[1]));

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> StereoRoverSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[0]));
  command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[1]));

  return command_interfaces;
}

hardware_interface::CallbackReturn StereoRoverSystemHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("StereoRoverSystemHardware"), "Activation...");
  try {
    comms_.setup(port_, baud_rate_, 1000);
  } catch(const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("StereoRoverSystemHardware"), "Failed to connect to %s: %s", port_.c_str(), e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn StereoRoverSystemHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("StereoRoverSystemHardware"), "Désactivation...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type StereoRoverSystemHardware::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!comms_.connected()) return hardware_interface::return_type::OK;

  long enc1 = 0, enc2 = 0;
  comms_.read_encoder_values(enc1, enc2);

  double rad_per_tick = (2.0 * M_PI) / enc_ticks_per_rev_;
  
  double new_pos1 = enc1 * rad_per_tick;
  double new_pos2 = enc2 * rad_per_tick;

  hw_velocities_[0] = (new_pos1 - hw_positions_[0]) / period.seconds();
  hw_velocities_[1] = (new_pos2 - hw_positions_[1]) / period.seconds();

  hw_positions_[0] = new_pos1;
  hw_positions_[1] = new_pos2;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type StereoRoverSystemHardware::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!comms_.connected()) return hardware_interface::return_type::OK;

  // Convertir hw_commands_ (rad/s) en vitesses linéaires (m/s) pour l'Arduino
  // Rayon de la roue: 0.0625 m
  float val1 = hw_commands_[0] * 0.0625;
  float val2 = hw_commands_[1] * 0.0625;

  comms_.set_motor_values(val1, val2);

  return hardware_interface::return_type::OK;
}

} // namespace stereo_rover_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  stereo_rover_hardware::StereoRoverSystemHardware, hardware_interface::SystemInterface)
