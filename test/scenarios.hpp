// 基準を取る入力の並び。移す前と後で同じものを流す
#ifndef SCENARIOS_HPP_
#define SCENARIOS_HPP_

#include <string>
#include <vector>

#include "firmware_rig.hpp"

const std::vector<std::string> & ScenarioNames();
void RunScenario(const std::string & name, FirmwareRig & rig);  // 知らない名前は例外

#endif  // SCENARIOS_HPP_
