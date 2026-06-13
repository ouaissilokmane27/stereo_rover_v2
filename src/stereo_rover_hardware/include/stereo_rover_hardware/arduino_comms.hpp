#ifndef STEREO_ROVER_HARDWARE_ARDUINO_COMMS_HPP
#define STEREO_ROVER_HARDWARE_ARDUINO_COMMS_HPP

#include <string>
#include <vector>
#include <sstream>

namespace stereo_rover_hardware
{

class ArduinoComms
{
public:
  ArduinoComms() = default;
  ~ArduinoComms();

  void setup(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms);
  void read_encoder_values(long &lt, long &rt);
  void set_motor_values(float val_1, float val_2);

  bool connected() const { return serial_fd_ != -1; }

private:
  int serial_fd_ = -1;
  std::string buffer_;
};

} // namespace stereo_rover_hardware

#endif // STEREO_ROVER_HARDWARE_ARDUINO_COMMS_HPP
