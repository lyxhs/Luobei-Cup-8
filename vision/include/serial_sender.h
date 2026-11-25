// serial_sender.h - 串口发送，把识别结果发给电控
// zephyr3185ovo  2026-11-19  v1.0.0
#ifndef SERIAL_SENDER_H_
#define SERIAL_SENDER_H_

#include <string>

class SerialSender {
 public:
  SerialSender();
  ~SerialSender();

  bool open(const std::string &device, int baudrate = 115200);
  void close();
  bool sendColor(const std::string &color);
  bool sendDigit(const std::string &digit);

 private:
  bool sendFrame(unsigned char data);
  int fd_;
};

#endif  // SERIAL_SENDER_H_
