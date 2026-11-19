/**
 * @file    serial_sender.cpp
 * @brief   串口发送模块实现（Linux termios）
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 */
#include "serial_sender.h"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cstring>
#include <iostream>

// 把整数波特率转成 termios 的速度常量（static：仅本文件可见，不用 namespace）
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
  // O_RDWR: 读写; O_NOCTTY: 不把该端口当控制终端; O_NDELAY: 非阻塞
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
  if (fd_ < 0) {
    std::cerr << "[Serial] 打开串口失败: " << device << std::endl;
    return false;
  }

  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) {
    std::cerr << "[Serial] 获取串口参数失败" << std::endl;
    close();
    return false;
  }

  // 8N1：8 数据位、无校验、1 停止位
  cfsetospeed(&tty, to_speed(baudrate));
  cfsetispeed(&tty, to_speed(baudrate));
  tty.c_cflag |= (CLOCAL | CREAD);  // 忽略调制解调器控制线，启用接收
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;               // 8 位数据
  tty.c_cflag &= ~PARENB;           // 无校验
  tty.c_cflag &= ~CSTOPB;           // 1 停止位

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    std::cerr << "[Serial] 设置串口参数失败" << std::endl;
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

bool SerialSender::sendFrame(unsigned char data) {
  if (fd_ < 0) {
    return false;
  }
  // 帧：0xAA(帧头) + data + 0x55(帧尾)
  const unsigned char frame[3] = {0xAA, data, 0x55};
  const ssize_t n = ::write(fd_, frame, sizeof(frame));
  return n == static_cast<ssize_t>(sizeof(frame));
}

bool SerialSender::sendColor(const std::string &color) {
  unsigned char code = 0x00;  // 默认灭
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
  // 数字编码：0x20 + 数字值（'2' -> 0x22）
  const unsigned char code = static_cast<unsigned char>(0x20 + (digit[0] - '0'));
  return sendFrame(code);
}
