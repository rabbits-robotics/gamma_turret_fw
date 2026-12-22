#include "comm.hpp"

#include <cstring>

#include <esp_timer.h>

namespace proto = rabcl::protocol;

namespace
{

class Lock
{
public:
  explicit Lock(SemaphoreHandle_t m) : m_(m) {xSemaphoreTake(m_, portMAX_DELAY);}
  ~Lock() {xSemaphoreGive(m_);}

private:
  SemaphoreHandle_t m_;
};

}  // namespace

Comm::Comm(const rabcl_esp32::SerialPortConfig & config) : port_(config) {}

Comm::~Comm()
{
  if (tx_task_ != nullptr) {
    vTaskDelete(tx_task_);
  }
  if (rx_task_ != nullptr) {
    vTaskDelete(rx_task_);
  }
  if (mutex_ != nullptr) {
    vSemaphoreDelete(mutex_);
  }
}

esp_err_t Comm::Start()
{
  if (started_) {
    return ESP_ERR_INVALID_STATE;
  }
  mutex_ = xSemaphoreCreateMutex();
  if (mutex_ == nullptr) {
    return ESP_ERR_NO_MEM;
  }
  const esp_err_t err = port_.Start();
  if (err != ESP_OK) {
    return err;
  }
  if (xTaskCreate(RxTaskEntry, "comm_rx", TASK_STACK, this, 5, &rx_task_) != pdPASS ||
    xTaskCreate(TxTaskEntry, "comm_tx", TASK_STACK, this, 4, &tx_task_) != pdPASS)
  {
    return ESP_ERR_NO_MEM;
  }
  started_ = true;
  return ESP_OK;
}

// --- 上り ---

void Comm::SetJointState(const proto::JointState & state)
{
  if (state.id >= robot::JOINT_COUNT) {
    return;
  }
  Lock lock(mutex_);
  joints_[state.id] = state;
  joint_present_[state.id] = true;
}

void Comm::SetImu(const proto::Imu & imu)
{
  Lock lock(mutex_);
  imu_ = imu;
  imu_present_ = true;
}

void Comm::ClearImu()
{
  Lock lock(mutex_);
  imu_present_ = false;
}

void Comm::SetMotorCommands(const proto::MotorCommand * cmds, uint8_t count)
{
  if (count > proto::MAX_MOTOR_COMMANDS) {
    count = proto::MAX_MOTOR_COMMANDS;
  }
  Lock lock(mutex_);
  for (uint8_t i = 0; i < count; ++i) {
    motor_cmds_[i] = cmds[i];
  }
  motor_cmd_count_ = count;
}

// --- 下り ---

bool Comm::GetJointCmd(uint8_t id, proto::JointCmd & cmd) const
{
  if (id >= robot::JOINT_COUNT) {
    return false;
  }
  Lock lock(mutex_);
  if (!joint_cmd_present_[id]) {
    return false;
  }
  cmd = joint_cmd_[id];
  return true;
}

bool Comm::GetChassisVel(proto::ChassisVel & vel) const
{
  Lock lock(mutex_);
  if (!chassis_vel_present_) {
    return false;
  }
  vel = chassis_vel_;
  return true;
}

bool Comm::GetBodyPose(proto::BodyPose & pose) const
{
  Lock lock(mutex_);
  if (!body_pose_present_) {
    return false;
  }
  pose = body_pose_;
  return true;
}

int64_t Comm::last_rx_time_us() const
{
  Lock lock(mutex_);
  return last_rx_time_us_;
}

bool Comm::GetMode(uint8_t id, uint8_t & value) const
{
  if (id >= robot::MODE_COUNT) {
    return false;
  }
  Lock lock(mutex_);
  if (!mode_present_[id]) {
    return false;
  }
  value = modes_[id];
  return true;
}

void Comm::ClearMode(uint8_t id)
{
  if (id >= robot::MODE_COUNT) {
    return;
  }
  Lock lock(mutex_);
  mode_present_[id] = false;
}

void Comm::ClearJointGains(uint8_t id)
{
  if (id >= robot::JOINT_COUNT) {
    return;
  }
  Lock lock(mutex_);
  joint_cmd_[id].kp = 0.0f;
  joint_cmd_[id].kd = 0.0f;
}

// --- 送信タスク ---

void Comm::TxTaskEntry(void * arg)
{
  static_cast<Comm *>(arg)->TxTask();
}

void Comm::TxTask()
{
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t loops = 0;
  while (true) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TX_PERIOD_MS));
    ++loops;

    SendJointStates();
    SendMotorCommands();

    bool imu_present;
    proto::Imu imu;
    {
      Lock lock(mutex_);
      imu_present = imu_present_;
      imu = imu_;
    }
    if (imu_present) {
      Send(tx_buf_, proto::EncodeImu(imu, tx_buf_, sizeof(tx_buf_)));
    }

    // 最初の周回でも送る。PC は SYSTEM の uptime で fw の再起動を知るので、起動の 1 秒後まで待たせない
    if (loops % INFO_PERIOD_LOOPS == 1) {
      proto::Info info = {};
      info.protocol_version = proto::VERSION;
      info.joint_count = robot::JOINT_COUNT;
      std::memcpy(info.firmware_id, robot::FIRMWARE_ID, sizeof(info.firmware_id));
      Send(tx_buf_, proto::EncodeInfo(info, tx_buf_, sizeof(tx_buf_)));

      proto::System system = {};
      system.bus_voltage = 0.0f;  // v1.0 基板に電圧測定なし
      system.error_flags = error_flags_;
      system.uptime_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
      Send(tx_buf_, proto::EncodeSystem(system, tx_buf_, sizeof(tx_buf_)));
    }
  }
}

void Comm::SendJointStates()
{
  // 持っている関節だけを、1 メッセージ MAX_JOINT_STATES 個ずつに分けて送る
  proto::JointState batch[proto::MAX_JOINT_STATES];
  uint8_t n = 0;
  for (uint8_t id = 0; id < robot::JOINT_COUNT; ++id) {
    {
      Lock lock(mutex_);
      if (!joint_present_[id]) {
        continue;
      }
      batch[n++] = joints_[id];
    }
    if (n == proto::MAX_JOINT_STATES) {
      Send(tx_buf_, proto::EncodeJointState(batch, n, tx_buf_, sizeof(tx_buf_)));
      n = 0;
    }
  }
  if (n > 0) {
    Send(tx_buf_, proto::EncodeJointState(batch, n, tx_buf_, sizeof(tx_buf_)));
  }
}

void Comm::SendMotorCommands()
{
  // Tick が置いた分を 1 フレームで送り、空にする（次の Tick まで送らない）
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  uint8_t count;
  {
    Lock lock(mutex_);
    count = motor_cmd_count_;
    for (uint8_t i = 0; i < count; ++i) {
      cmds[i] = motor_cmds_[i];
    }
    motor_cmd_count_ = 0;
  }
  if (count == 0) {
    return;
  }
  Send(tx_buf_, proto::EncodeMotorCommand(cmds, count, tx_buf_, sizeof(tx_buf_)));
  motor_command_frames_ = motor_command_frames_ + 1;
}

void Comm::Send(const uint8_t * buf, size_t len)
{
  if (len > 0) {
    port_.Write(buf, len);
  }
}

// --- 受信タスク ---

void Comm::RxTaskEntry(void * arg)
{
  static_cast<Comm *>(arg)->RxTask();
}

void Comm::RxTask()
{
  while (true) {
    const int n = port_.Read(rx_buf_, sizeof(rx_buf_), pdMS_TO_TICKS(20));
    if (n > 0) {
      parser_.Feed(rx_buf_, static_cast<size_t>(n), OnFrame, this);
    }
  }
}

void Comm::OnFrame(proto::Type type, const uint8_t * payload, uint8_t len, void * ctx)
{
  static_cast<Comm *>(ctx)->HandleFrame(type, payload, len);
}

void Comm::HandleFrame(proto::Type type, const uint8_t * payload, uint8_t len)
{
  rx_frames_ = rx_frames_ + 1;
  switch (type) {
    case proto::Type::CHASSIS_VEL: {
        proto::ChassisVel vel;
        if (proto::DecodeChassisVel(payload, len, vel)) {
          Lock lock(mutex_);
          chassis_vel_ = vel;
          chassis_vel_present_ = true;
          last_rx_time_us_ = esp_timer_get_time();
        }
        break;
      }
    case proto::Type::BODY_POSE: {
        proto::BodyPose pose;
        if (proto::DecodeBodyPose(payload, len, pose)) {
          Lock lock(mutex_);
          body_pose_ = pose;
          body_pose_present_ = true;
          last_rx_time_us_ = esp_timer_get_time();
        }
        break;
      }
    case proto::Type::JOINT_CMD: {
        proto::JointCmd cmds[proto::MAX_JOINT_CMDS];
        uint8_t count = 0;
        if (proto::DecodeJointCmd(payload, len, cmds, proto::MAX_JOINT_CMDS, count)) {
          Lock lock(mutex_);
          last_rx_time_us_ = esp_timer_get_time();
          for (uint8_t i = 0; i < count; ++i) {
            if (cmds[i].id < robot::JOINT_COUNT) {
              joint_cmd_[cmds[i].id] = cmds[i];
              joint_cmd_present_[cmds[i].id] = true;
            }
          }
        }
        break;
      }
    case proto::Type::MODE: {
        proto::ModeCmd modes[robot::MODE_COUNT * 2];
        uint8_t count = 0;
        if (proto::DecodeMode(payload, len, modes, sizeof(modes) / sizeof(modes[0]), count)) {
          Lock lock(mutex_);
          last_rx_time_us_ = esp_timer_get_time();
          for (uint8_t i = 0; i < count; ++i) {
            if (modes[i].id < robot::MODE_COUNT) {
              modes_[modes[i].id] = modes[i].value;
              mode_present_[modes[i].id] = true;
            }
          }
        }
        break;
      }
    default:
      // 上りの種別が来たら（ループバック試験）受信数だけ数える
      break;
  }
}
