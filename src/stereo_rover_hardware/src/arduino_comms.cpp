#include "stereo_rover_hardware/arduino_comms.hpp"
#include <iostream>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <stdexcept>

namespace stereo_rover_hardware
{

ArduinoComms::~ArduinoComms()
{
  if (serial_fd_ != -1) {
    close(serial_fd_);
  }
}

void ArduinoComms::setup(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms)
{
  (void)timeout_ms; // Simplification pour cet exemple
  serial_fd_ = open(serial_device.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (serial_fd_ < 0) {
    throw std::runtime_error("Erreur ouverture port série: " + serial_device);
  }

  struct termios tty;
  if (tcgetattr(serial_fd_, &tty) != 0) {
    throw std::runtime_error("Erreur tcgetattr");
  }

  speed_t speed = B115200;
  switch (baud_rate) {
    case 9600: speed = B9600; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
  }
  cfsetospeed(&tty, speed);
  cfsetispeed(&tty, speed);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;     // 8-bit chars
  tty.c_iflag &= ~IGNBRK;         // disable break processing
  tty.c_lflag = 0;                // no signaling chars, no echo, no canonical processing
  tty.c_oflag = 0;                // no remapping, no delays
  tty.c_cc[VMIN]  = 0;            // read doesn't block
  tty.c_cc[VTIME] = 5;            // 0.5 seconds read timeout

  tty.c_iflag &= ~(IXON | IXOFF | IXANY); // shut off xon/xoff ctrl
  tty.c_cflag |= (CLOCAL | CREAD);// ignore modem controls, enable reading
  tty.c_cflag &= ~(PARENB | PARODD);      // shut off parity
  tty.c_cflag |= 0;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    throw std::runtime_error("Erreur tcsetattr");
  }
}

void ArduinoComms::read_encoder_values(long &lt, long &rt)
{
  if (serial_fd_ == -1) return;
  
  char buf[256];
  memset(buf, 0, sizeof(buf));
  int n = read(serial_fd_, buf, sizeof(buf)-1);
  if (n > 0) {
    buffer_ += buf;
    
    // Process all full lines in the buffer
    size_t pos;
    while ((pos = buffer_.find('\n')) != std::string::npos) {
      std::string line = buffer_.substr(0, pos);
      buffer_.erase(0, pos + 1);
      
      // Parse Arduino output: ODOM:lv=0.299,rv=0.301,lt=1234,rt=1235
      if (line.find("ODOM:") == 0) {
        size_t lt_pos = line.find("lt=");
        size_t rt_pos = line.find("rt=");
        if (lt_pos != std::string::npos && rt_pos != std::string::npos) {
          try {
            lt = std::stol(line.substr(lt_pos + 3));
            rt = std::stol(line.substr(rt_pos + 3));
          } catch (...) {
            // Ignore parse errors from corrupted lines
          }
        }
      }
    }
  }
}

void ArduinoComms::set_motor_values(float val_1, float val_2)
{
  if (serial_fd_ == -1) return;
  
  // Format Arduino input: L:0.300,R:0.300\n
  std::stringstream ss;
  ss << "L:" << val_1 << ",R:" << val_2 << "\n";
  std::string cmd = ss.str();
  write(serial_fd_, cmd.c_str(), cmd.size());
}

} // namespace stereo_rover_hardware
