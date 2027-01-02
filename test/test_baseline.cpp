// 制御の出力を、移す前の基準（baseline/）と比べる。
// 基準を書き直すのは GAMMA_BASELINE_WRITE=1 のときだけ。動きを変えると決めたとき以外は、書き直さない
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <string>

#include "firmware_rig.hpp"
#include "scenarios.hpp"
#include "trace.hpp"

class Baseline : public ::testing::TestWithParam<std::string>
{
};

TEST_P(Baseline, Matches)
{
  FirmwareRig rig;
  RunScenario(GetParam(), rig);
  const Digest actual = MakeDigest(rig.GetTrace());
  ASSERT_FALSE(actual.empty());
  const std::string path = std::string(BASELINE_DIR) + "/" + GetParam() + ".txt";
  if (std::getenv("GAMMA_BASELINE_WRITE") != nullptr) {
    ASSERT_TRUE(WriteDigest(path, actual));
    GTEST_SKIP() << "基準を書いた: " << path;
  }
  Digest expected;
  ASSERT_TRUE(ReadDigest(path, expected)) << "基準が無い: " << path;
  if (actual == expected) {
    return;
  }
  // 列ごとに、最初に違った所を出す
  Digest all = expected;
  all.insert(actual.begin(), actual.end());
  const char * last = nullptr;
  for (const auto & [key, hash] : all) {
    const auto a = actual.find(key);
    const auto e = expected.find(key);
    const bool same = a != actual.end() && e != expected.end() && a->second == e->second;
    if (!same && StreamName(key.first) != last) {
      last = StreamName(key.first);
      ADD_FAILURE() << last << ": " << key.second * 100 << " ms から違う";
    }
  }
  std::filesystem::create_directories(TRACE_DIR);
  const std::string trace_path = std::string(TRACE_DIR) + "/" + GetParam() + ".txt";
  WriteTrace(trace_path, rig.GetTrace());
  ADD_FAILURE() << "全部の記録: " << trace_path;
}

INSTANTIATE_TEST_SUITE_P(
  Scenarios, Baseline, ::testing::ValuesIn(ScenarioNames()),
  [](const ::testing::TestParamInfo<std::string> & info) {return info.param;});
