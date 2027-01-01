#include "trace.hpp"

#include <fstream>
#include <iomanip>

namespace
{

constexpr int64_t WINDOW_US = 100000;
constexpr uint32_t FNV_OFFSET = 2166136261u;
constexpr uint32_t FNV_PRIME = 16777619u;

const char * const STREAM_NAMES[] = {
  "yaw", "pitch", "roll", "wheel_fr", "wheel_fl", "wheel_br", "wheel_bl",
  "leg_fr", "leg_fl", "leg_br", "leg_bl", "can_unknown",
  "pc_joint_state", "pc_motor_command", "pc_system", "pc_other", "esc_pulse", "load_mode", "servo"};
static_assert(
  sizeof(STREAM_NAMES) / sizeof(STREAM_NAMES[0]) == static_cast<size_t>(Stream::COUNT));

void Hash(uint32_t & hash, uint8_t byte)
{
  hash = (hash ^ byte) * FNV_PRIME;
}

}  // namespace

const char * StreamName(Stream stream)
{
  return STREAM_NAMES[static_cast<size_t>(stream)];
}

Digest MakeDigest(const Trace & trace)
{
  Digest digest;
  for (const Event & event : trace) {
    const auto key = std::make_pair(event.stream, event.time_us / WINDOW_US);
    uint32_t & hash = digest.emplace(key, FNV_OFFSET).first->second;
    for (int i = 0; i < 8; ++i) {
      Hash(hash, static_cast<uint8_t>(event.time_us >> (8 * i)));
    }
    Hash(hash, static_cast<uint8_t>(event.data.size()));
    for (const uint8_t byte : event.data) {
      Hash(hash, byte);
    }
  }
  return digest;
}

bool ReadDigest(const std::string & path, Digest & digest)
{
  std::ifstream in(path);
  std::string name;
  int64_t window;
  uint32_t hash;
  digest.clear();
  while (in >> name >> std::dec >> window >> std::hex >> hash) {
    size_t i = 0;
    while (i < static_cast<size_t>(Stream::COUNT) && name != STREAM_NAMES[i]) {
      ++i;
    }
    if (i == static_cast<size_t>(Stream::COUNT)) {
      return false;
    }
    digest[{static_cast<Stream>(i), window}] = hash;
  }
  return in.eof() && !digest.empty();
}

bool WriteDigest(const std::string & path, const Digest & digest)
{
  std::ofstream out(path, std::ios::binary);
  for (const auto & [key, hash] : digest) {
    out << StreamName(key.first) << ' ' << std::dec << key.second << ' ' << std::hex <<
      std::setw(8) << std::setfill('0') << hash << '\n';
  }
  return out.good();
}

bool WriteTrace(const std::string & path, const Trace & trace)
{
  std::ofstream out(path, std::ios::binary);
  for (const Event & event : trace) {
    out << std::dec << event.time_us << ' ' << StreamName(event.stream) << std::hex;
    for (const uint8_t byte : event.data) {
      out << ' ' << std::setw(2) << std::setfill('0') << static_cast<int>(byte);
    }
    out << '\n';
  }
  return out.good();
}
