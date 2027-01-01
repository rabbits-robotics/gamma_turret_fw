#include "fake_io.hpp"

#include <algorithm>
#include <map>
#include <utility>

#include <rabcl_esp32/half_duplex_serial.hpp>
#include <rabcl_esp32/serial_port.hpp>

#include "fake_rtos.hpp"

namespace
{

std::map<const rabcl_esp32::CanBus *, fake_io::CanRecord> g_can;
std::map<int, fake_io::SerialRecord> g_serial;
fake_io::HalfDuplexHandler g_half_duplex;

}  // namespace

namespace fake_io
{

void Reset()
{
  g_can.clear();
  g_serial.clear();
  g_half_duplex = nullptr;
}

CanRecord & Can(const rabcl_esp32::CanBus & bus)
{
  return g_can[&bus];
}

SerialRecord & Serial(uart_port_t port)
{
  return g_serial[port];
}

void SetHalfDuplexHandler(HalfDuplexHandler handler)
{
  g_half_duplex = std::move(handler);
}

}  // namespace fake_io

namespace rabcl_esp32
{

// --- CanBus ---

CanBus::CanBus(const CanBusConfig & config)
: config_(config)
{
}

CanBus::~CanBus() = default;

esp_err_t CanBus::Start()
{
  return ESP_OK;
}

esp_err_t CanBus::Send(const CanFrame & frame, TickType_t)
{
  g_can[this].sent.push_back(frame);
  return ESP_OK;
}

bool CanBus::Receive(CanFrame & frame, TickType_t)
{
  auto & received = g_can[this].received;
  if (received.empty()) {
    fake_rtos::Block();
  }
  if (received.empty()) {
    return false;
  }
  frame = received.front();
  received.pop_front();
  return true;
}

// --- SerialPort ---

SerialPort::SerialPort(const SerialPortConfig & config)
: config_(config)
{
}

SerialPort::~SerialPort() = default;

esp_err_t SerialPort::Start()
{
  started_ = true;
  return ESP_OK;
}

int SerialPort::Read(uint8_t * buf, size_t len, TickType_t)
{
  auto & received = g_serial[config_.port].received;
  if (received.empty()) {
    fake_rtos::Block();
  }
  const size_t n = std::min(len, received.size());
  std::copy_n(received.begin(), n, buf);
  received.erase(received.begin(), received.begin() + static_cast<std::ptrdiff_t>(n));
  return static_cast<int>(n);
}

int SerialPort::Write(const uint8_t * buf, size_t len)
{
  auto & sent = g_serial[config_.port].sent;
  sent.insert(sent.end(), buf, buf + len);
  return static_cast<int>(len);
}

// --- HalfDuplexSerial ---

HalfDuplexSerial::HalfDuplexSerial(const HalfDuplexSerialConfig & config)
: config_(config)
{
}

HalfDuplexSerial::~HalfDuplexSerial() = default;

esp_err_t HalfDuplexSerial::Start()
{
  started_ = true;
  return ESP_OK;
}

int HalfDuplexSerial::Transfer(
  const uint8_t * tx, size_t tx_len, uint8_t * rx, size_t rx_len, uint32_t)
{
  if (!g_half_duplex) {
    return 0;
  }
  const std::vector<uint8_t> reply = g_half_duplex(std::vector<uint8_t>(tx, tx + tx_len));
  const size_t n = std::min(rx_len, reply.size());
  std::copy_n(reply.begin(), n, rx);
  return static_cast<int>(n);
}

}  // namespace rabcl_esp32
