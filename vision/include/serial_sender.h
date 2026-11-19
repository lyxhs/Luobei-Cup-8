/**
 * @file    serial_sender.h
 * @brief   串口发送模块：把视觉识别结果发给电控 STM32
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 通信协议（与电控组约定，可按需修改）：
 *   帧格式：0xAA <数据> 0x55
 *   颜色：0x01=红 0x02=黄 0x03=绿 0x00=灭
 *   数字：0x20 + 数字值（如 2 -> 0x22）
 */
#ifndef SERIAL_SENDER_H_
#define SERIAL_SENDER_H_

#include <string>

class SerialSender {
 public:
  SerialSender();
  ~SerialSender();

  /**
   * @brief 打开串口。
   * @param device   串口设备路径（如 "/dev/ttyUSB0"）。
   * @param baudrate 波特率（默认 115200）。
   * @return 成功返回 true，失败返回 false。
   */
  bool open(const std::string &device, int baudrate = 115200);

  /** @brief 关闭串口。 */
  void close();

  /**
   * @brief 发送颜色识别结果。
   * @param color 颜色字符串 "RED"/"YELLOW"/"GREEN"/"NONE"。
   * @return 成功返回 true。
   */
  bool sendColor(const std::string &color);

  /**
   * @brief 发送数字识别结果。
   * @param digit 数字字符串（如 "2"）。
   * @return 成功返回 true。
   */
  bool sendDigit(const std::string &digit);

 private:
  /**
   * @brief 发送一帧数据（帧头 + 数据 + 帧尾）。
   * @param data 数据字节。
   */
  bool sendFrame(unsigned char data);

  int fd_;  // 串口文件描述符，-1 表示未打开
};

#endif  // SERIAL_SENDER_H_
