// ファームウェアの外に出たものの記録
#ifndef TRACE_HPP_
#define TRACE_HPP_

#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "robot.hpp"

enum class Stream : uint8_t
{
  CAN_FIRST = 0,  // CAN_FIRST + 関節番号
  CAN_UNKNOWN = robot::JOINT_COUNT,
  PC_JOINT_STATE,
  PC_MOTOR_COMMAND,
  PC_SYSTEM,
  PC_OTHER,
  ESC_PULSE,
  LOAD_MODE,
  SERVO,
  COUNT
};

struct Event
{
  int64_t time_us;
  Stream stream;
  std::vector<uint8_t> data;  // CAN は ID（4 バイト、リトルエンディアン）+ DLC + データ。UART は種別 + 中身
};

using Trace = std::vector<Event>;

inline Stream CanStream(robot::Joint joint)
{
  return static_cast<Stream>(static_cast<uint8_t>(Stream::CAN_FIRST) + joint);
}

const char * StreamName(Stream stream);

// 列と、100 ms ごとの区切りの番号 → その中身のハッシュ（FNV-1a、32 bit）
using Digest = std::map<std::pair<Stream, int64_t>, uint32_t>;

Digest MakeDigest(const Trace & trace);
bool ReadDigest(const std::string & path, Digest & digest);  // 無いか、読めなければ false
bool WriteDigest(const std::string & path, const Digest & digest);
bool WriteTrace(const std::string & path, const Trace & trace);  // 1 行に 1 つ: 時刻 [us]、列、中身（16 進）

#endif  // TRACE_HPP_
