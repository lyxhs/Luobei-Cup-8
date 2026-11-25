// serial_sender.cpp - 串口发送（Linux termios）
// zephyr3185ovo  2026-11-19  v1.0.0

#include "serial_sender.h"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <iostream>

// 波特率转 termios 常量
static speed_t to_speed(int baudrate) {
  switch (baudrate) {
    case 9600:   return B9600;
    case 57600:  return B57600;
    case 115200: return B115200;
    default:     return B115200;
  }
}

SerialSender::SerialSender() : fd_(-1) {}

SerialSender::~SerialSender() { close(); }

bool SerialSender::open(const std::string &device, int baudrate) {
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
  if (fd_ < 0) {
    std::cerr << "[Serial] 打开串口失败: " << device << std::endl;
    return false;
  }
  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) {
    close();
    return false;
  }
  // 8N1
  cfsetospeed(&tty, to_speed(baudrate));
  cfsetispeed(&tty, to_speed(baudrate));
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close();
    return false;
  }
  return true;
}

void SerialSender::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

// 发一帧：0xAA 数据 0x55
bool SerialSender::sendFrame(unsigned char data) {
  if (fd_ < 0) {
    return false;
  }
  const unsigned char frame[3] = {0xAA, data, 0x55};
  return ::write(fd_, frame, 3) == 3;
}

bool SerialSender::sendColor(const std::string &color) {
  unsigned char code = 0x00;
  if (color == "RED") {
    code = 0x01;
  } else if (color == "YELLOW") {
    code = 0x02;
  } else if (color == "GREEN") {
    code = 0x03;
  }
  return sendFrame(code);
}

bool SerialSender::sendDigit(const std::string &digit) {
  if (digit.empty()) {
    return false;
  }
  return sendFrame(static_cast<unsigned char>(0x20 + (digit[0] - '0')));
}
