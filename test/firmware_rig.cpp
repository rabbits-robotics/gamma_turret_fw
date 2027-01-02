#include "firmware_rig.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rabcl/protocol/parser.hpp>
#include <rabcl/utils/utils.hpp>

#include "can_sched.hpp"
#include "comm.hpp"
#include "control.hpp"
#include "fake_io.hpp"
#include "fake_rtos.hpp"
#include "feeder_task.hpp"
#include "imu.hpp"

namespace
{

// main.cpp の MakePcSerialConfig と同じポート
rabcl_esp32::SerialPortConfig PcSerialConfig()
{
  rabcl_esp32::SerialPortConfig config;
  config.port = board::PC_UART_PORT;
  return config;
}

void Check(bool ok, const char * what)
{
  if (!ok) {
    throw std::runtime_error(std::string("FirmwareRig: ") + what);
  }
}

void RunTask(const char * name)
{
  Check(fake_rtos::RunTask(name), name);
}

// 送った CAN の ID から関節を引く。無ければ ROLL（モータが無い関節）
robot::Joint JointForCommandId(robot::Bus bus, uint32_t id)
{
  for (uint8_t j = 0; j < robot::JOINT_COUNT; ++j) {
    const robot::JointSpec & spec = robot::JOINTS[j];
    if (spec.bus == bus && (spec.can_id == id ||
      (spec.motor == robot::MotorType::DM2325 && spec.can_id + board::DM_VELOCITY_CMD_BASE == id)))
    {
      return static_cast<robot::Joint>(j);
    }
  }
  return robot::ROLL;
}

}  // namespace

struct FirmwareRig::Impl
{
  struct Bus
  {
    robot::Bus id;
    rabcl_esp32::CanBus can;
    const char * rx_task;
    const char * tx_timer;
    std::vector<rabcl_esp32::CanFrame> replies;  // 次の枠で届く返事
  };

  explicit Impl(bool motors_powered)
  : can1{robot::Bus::CAN1, rabcl_esp32::CanBus({}), "can1_rx", "can1_tx", {}},
    can2{robot::Bus::CAN2, rabcl_esp32::CanBus({}), "can2_rx", "can2_tx", {}},
    comm(PcSerialConfig()),
    controller(comm, imu),
    feeder(controller),
    rx1(can1.can, robot::Bus::CAN1, controller, comm, can1.rx_task),
    rx2(can2.can, robot::Bus::CAN2, controller, comm, can2.rx_task),
    sched1(can1.can, controller, robot::CAN1_ORDER, robot::CAN1_JOINT_COUNT, robot::CAN1_SLOT_US, can1.tx_timer),
    sched2(can2.can, controller, robot::CAN2_ORDER, robot::CAN2_JOINT_COUNT, robot::CAN2_SLOT_US, can2.tx_timer)
  {
    static_assert(robot::CAN1_SLOT_US == STEP_US && robot::CAN2_SLOT_US == STEP_US);
    for (uint8_t j = 0; j < robot::JOINT_COUNT; ++j) {
      motors.emplace_back(static_cast<robot::Joint>(j));
      motors.back().SetPowered(motors_powered);
    }
    fake_io::SetHalfDuplexHandler(
      [this](const std::vector<uint8_t> & packet) {
        trace.push_back({now_us, Stream::SERVO, packet});
        return servo.OnPacket(packet);
      });
    Check(comm.Start() == ESP_OK, "comm");
    Check(feeder.Start() == ESP_OK, "feeder");
    Check(rx1.Start() == ESP_OK && rx2.Start() == ESP_OK, "can rx");
    Check(sched1.Start() == ESP_OK && sched2.Start() == ESP_OK, "can tx");
    // どのタスクも、最初に待つところまで進めておく
    for (const char * task : {"comm_rx", "comm_tx", "feeder", can1.rx_task, can2.rx_task}) {
      RunTask(task);
    }
  }

  ~Impl()
  {
    fake_io::SetHalfDuplexHandler(nullptr);
  }

  void Receive(Bus & bus)
  {
    if (bus.replies.empty()) {
      return;
    }
    auto & received = fake_io::Can(bus.can).received;
    received.insert(received.end(), bus.replies.begin(), bus.replies.end());
    bus.replies.clear();
    RunTask(bus.rx_task);
  }

  void Transmit(Bus & bus)
  {
    Check(fake_rtos::FireTimer(bus.tx_timer), bus.tx_timer);
    auto & sent = fake_io::Can(bus.can).sent;
    for (const rabcl_esp32::CanFrame & frame : sent) {
      const robot::Joint joint = JointForCommandId(bus.id, frame.id);
      std::vector<uint8_t> data = {
        static_cast<uint8_t>(frame.id), static_cast<uint8_t>(frame.id >> 8),
        static_cast<uint8_t>(frame.id >> 16), static_cast<uint8_t>(frame.id >> 24), frame.dlc};
      data.insert(data.end(), frame.data, frame.data + 8);
      if (joint == robot::ROLL || frame.ext || frame.rtr) {
        trace.push_back({now_us, Stream::CAN_UNKNOWN, std::move(data)});
        continue;
      }
      trace.push_back({now_us, CanStream(joint), std::move(data)});
      if (const auto reply = motors[joint].OnFrame(frame, now_us)) {
        bus.replies.push_back(*reply);
      }
    }
    sent.clear();
  }

  // ImuTask の Publish と同じ時点の値を入れる。IMU は首の先にあるので、胴体の向きに首の角度を足す
  void PublishImu()
  {
    if (!imu_running) {
      return;
    }
    const auto yaw = controller.GetStatus(robot::YAW);
    const auto pitch = controller.GetStatus(robot::PITCH);
    ImuState state;
    state.neck_yaw = controller.yaw_angle();
    state.neck_pitch = controller.pitch_angle();
    state.attitude.yaw = rabcl::Utils::WrapPi(body.yaw + state.neck_yaw);
    state.attitude.pitch = body.pitch + state.neck_pitch;
    state.attitude.roll = body.roll;
    state.gyro[1] = pitch.info.velocity_;
    state.gyro[2] = body_yaw_rate + yaw.info.velocity_;
    state.valid = true;
    state.time_us = now_us;
    imu.Set(state);
  }

  void RecordPc()
  {
    auto & sent = fake_io::Serial(board::PC_UART_PORT).sent;
    parser.Feed(sent.data(), sent.size(), OnPcFrame, this);
    sent.clear();
  }

  static void OnPcFrame(rabcl::protocol::Type type, const uint8_t * payload, uint8_t len, void * ctx)
  {
    auto * self = static_cast<Impl *>(ctx);
    Stream stream = Stream::PC_OTHER;
    if (type == rabcl::protocol::Type::JOINT_STATE) {
      stream = Stream::PC_JOINT_STATE;
    } else if (type == rabcl::protocol::Type::MOTOR_COMMAND) {
      stream = Stream::PC_MOTOR_COMMAND;
    } else if (type == rabcl::protocol::Type::SYSTEM) {
      stream = Stream::PC_SYSTEM;
    }
    std::vector<uint8_t> data = {static_cast<uint8_t>(type)};
    data.insert(data.end(), payload, payload + len);
    self->trace.push_back({self->now_us, stream, std::move(data)});
  }

  void Step()
  {
    now_us += STEP_US;
    fake_rtos::SetTime(now_us);
    body.yaw = rabcl::Utils::WrapPi(body.yaw + body_yaw_rate * (STEP_US / 1e6f));
    Receive(can1);
    Receive(can2);
    Transmit(can1);
    Transmit(can2);
    if (now_us % TICK_US != 0) {
      return;
    }
    if (!fake_io::Serial(board::PC_UART_PORT).received.empty()) {
      RunTask("comm_rx");
    }
    PublishImu();
    controller.Tick(now_us);
    // main.cpp の ControlTask が ESC に書く値
    const uint32_t pulse = controller.fire_pulse_us();
    trace.push_back(
      {now_us, Stream::ESC_PULSE, {static_cast<uint8_t>(pulse), static_cast<uint8_t>(pulse >> 8)}});
    trace.push_back({now_us, Stream::LOAD_MODE, {controller.load_mode()}});
    servo.Advance(TICK_US / 1e6f);
    RunTask("feeder");
    RunTask("comm_tx");
    RecordPc();
  }

  int64_t now_us = 0;
  Trace trace;
  std::vector<FakeMotor> motors;
  FakeServo servo;
  rabcl::protocol::Parser parser;
  rabcl::Attitude body = {0.0f, 0.0f, 0.0f};
  float body_yaw_rate = 0.0f;
  bool imu_running = false;

  Bus can1;
  Bus can2;
  Comm comm;
  ImuStore imu;
  Controller controller;
  FeederTask feeder;
  CanReceiver rx1;
  CanReceiver rx2;
  CanScheduler sched1;
  CanScheduler sched2;
};

FirmwareRig::FirmwareRig(bool motors_powered)
{
  fake_rtos::Reset();
  fake_io::Reset();
  impl_ = std::make_unique<Impl>(motors_powered);
}

FirmwareRig::~FirmwareRig() = default;

void FirmwareRig::Run(int64_t duration_us)
{
  const int64_t end_us = impl_->now_us + duration_us;
  while (impl_->now_us < end_us) {
    impl_->Step();
  }
}

void FirmwareRig::Stall(int64_t duration_us)
{
  Check(duration_us % TICK_US == 0, "stall");
  impl_->now_us += duration_us;
  impl_->body.yaw = rabcl::Utils::WrapPi(
    impl_->body.yaw + impl_->body_yaw_rate * (static_cast<float>(duration_us) / 1e6f));
  fake_rtos::SetTime(impl_->now_us);
}

void FirmwareRig::SendPc(const uint8_t * data, size_t len)
{
  auto & received = fake_io::Serial(board::PC_UART_PORT).received;
  received.insert(received.end(), data, data + len);
}

void FirmwareRig::SetBody(const rabcl::Attitude & body, float yaw_rate)
{
  impl_->body = body;
  impl_->body_yaw_rate = yaw_rate;
  impl_->imu_running = true;
}

void FirmwareRig::ClearImu()
{
  impl_->imu_running = false;
  impl_->imu.Set(ImuState{});
}

rabcl::Attitude FirmwareRig::GetBody() const
{
  return impl_->body;
}

FakeMotor & FirmwareRig::GetMotor(robot::Joint joint)
{
  return impl_->motors[joint];
}

FakeServo & FirmwareRig::GetServo()
{
  return impl_->servo;
}

int64_t FirmwareRig::GetNowUs() const
{
  return impl_->now_us;
}

const Trace & FirmwareRig::GetTrace() const
{
  return impl_->trace;
}
