#ifndef STEREO_ROVER_HARDWARE_STEREO_ROVER_SYSTEM_HPP
#define STEREO_ROVER_HARDWARE_STEREO_ROVER_SYSTEM_HPP

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "stereo_rover_hardware/arduino_comms.hpp"
#include <vector>
#include <string>

namespace stereo_rover_hardware
{

class StereoRoverSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(StereoRoverSystemHardware)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  ArduinoComms comms_;

  // Paramètres
  std::string port_;
  int baud_rate_;
  double enc_ticks_per_rev_;
  double wheel_radius_;

  // État
  std::vector<double> hw_commands_;
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
};

} // namespace stereo_rover_hardware

#endif // STEREO_ROVER_HARDWARE_STEREO_ROVER_SYSTEM_HPP
