// 偽の CanBus、SerialPort、HalfDuplexSerial（rabcl_esp32 のヘッダはそのまま、中身だけ差し替える）を、テストから触る口
#ifndef FAKE_IO_HPP_
#define FAKE_IO_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

#include <driver/uart.h>
#include <rabcl_esp32/can_bus.hpp>

namespace fake_io
{

struct CanRecord
{
  std::vector<rabcl_esp32::CanFrame> sent;  // ファームウェアが送ったもの。読んだ側が消す
  std::deque<rabcl_esp32::CanFrame> received;  // ファームウェアに届くもの
};

struct SerialRecord
{
  std::vector<uint8_t> sent;
  std::deque<uint8_t> received;
};

// 送られたバイト列を受け、応答を返す。返事が無ければ空
using HalfDuplexHandler = std::function<std::vector<uint8_t>(const std::vector<uint8_t> &)>;

void Reset();
CanRecord & Can(const rabcl_esp32::CanBus & bus);
SerialRecord & Serial(uart_port_t port);
void SetHalfDuplexHandler(HalfDuplexHandler handler);

}  // namespace fake_io

#endif  // FAKE_IO_HPP_
