// SPDX-License-Identifier: Apache-2.0

#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "upkie/cpp/exceptions/PositionCommandError.h"
#include "upkie/cpp/interfaces/Interface.h"
#include "upkie/cpp/interfaces/default_action.h"

namespace upkie::cpp::interfaces {

using exceptions::PositionCommandError;

inline const std::vector<std::string> joint_names() noexcept {
  return {
      "left_hip",  "left_knee",  "left_wheel",
      "right_hip", "right_knee", "right_wheel",
  };
}

class SmallInterface : public Interface {
 public:
  using Interface::Interface;

  void reset(const Dictionary& config) override {}

  void cycle(std::function<void(const moteus::Output&)> callback) final {}

  void observe(Dictionary& observation) const override {}
};

class InterfaceTest : public ::testing::Test {
 protected:
  //! Set up a new test fixture
  void SetUp() override { interface_ = std::make_unique<SmallInterface>(); }

 protected:
  //! Actuation interface
  std::unique_ptr<Interface> interface_;

  //! Servo commands placeholder
  std::vector<moteus::ServoCommand> commands_;

  //! Servo replies placeholder
  std::vector<moteus::ServoReply> replies_;

  //! Data buffer to call interface_->cycle()
  moteus::Data data_;
};

TEST_F(InterfaceTest, CommandsAreInitialized) {
  ASSERT_EQ(interface_->commands().size(), 6);
}

TEST_F(InterfaceTest, RepliesAreInitialized) {
  ASSERT_EQ(interface_->replies().size(), 6);
}

TEST_F(InterfaceTest, DataIsInitialized) {
  ASSERT_EQ(interface_->data().commands.data(), interface_->commands().data());
  ASSERT_EQ(interface_->data().replies.data(), interface_->replies().data());
}

TEST_F(InterfaceTest, WriteStopCommands) {
  for (auto& command : interface_->commands()) {
    command.mode = moteus::Mode::kFault;
  }
  interface_->write_stop_commands();
  for (const auto& command : interface_->commands()) {
    ASSERT_EQ(command.mode, moteus::Mode::kStopped);
  }
}

TEST_F(InterfaceTest, ExpectFillsDictionaryKeys) {
  Dictionary action;
  interface_->reset_action(action);
  ASSERT_TRUE(action.has("servo"));
  const Dictionary& servo = action("servo");
  for (const auto& joint_name : joint_names()) {
    ASSERT_TRUE(servo.has(joint_name));
    ASSERT_TRUE(servo(joint_name).has("position"));
    ASSERT_TRUE(servo(joint_name).has("velocity"));
    ASSERT_TRUE(servo(joint_name).has("kp_scale"));
    ASSERT_TRUE(servo(joint_name).has("kd_scale"));
    ASSERT_TRUE(servo(joint_name).has("maximum_torque"));
    ASSERT_TRUE(servo(joint_name).has("ki_scale"));
  }
}

TEST_F(InterfaceTest, ThrowIfMissingServoAction) {
  Dictionary action;
  action("servo")("left_hip")("position") = 0.0;
  action("servo")("left_knee")("position") = 0.0;
  // nothing for "right_hip" orr "right_knee"
  ASSERT_THROW(interface_->write_position_commands(action),
               PositionCommandError);
}

TEST_F(InterfaceTest, ForwardPositionCommands) {
  Dictionary action;
  action("servo")("left_hip")("position") = M_PI;        // rad
  action("servo")("left_knee")("position") = 2 * M_PI;   // rad
  action("servo")("left_wheel")("position") = 0.0;       // rad
  action("servo")("right_hip")("position") = M_PI;       // rad
  action("servo")("right_knee")("position") = 2 * M_PI;  // rad
  action("servo")("right_wheel")("position") = 0.0;      // rad

  interface_->write_position_commands(action);
  for (const auto& command : interface_->commands()) {
    ASSERT_EQ(command.mode, moteus::Mode::kPosition);
  }
  const auto& commands = interface_->commands();
  ASSERT_DOUBLE_EQ(commands[0].position.position, 0.5);  // rev
  ASSERT_DOUBLE_EQ(commands[1].position.position, 1.0);  // rev
  ASSERT_DOUBLE_EQ(commands[2].position.position, 0.0);  // rev
  ASSERT_DOUBLE_EQ(commands[3].position.position, 0.5);  // rev
  ASSERT_DOUBLE_EQ(commands[4].position.position, 1.0);  // rev
  ASSERT_DOUBLE_EQ(commands[5].position.position, 0.0);  // rev
}

TEST_F(InterfaceTest, SkipIfNoActionAtAll) {
  Dictionary action;
  ASSERT_NO_THROW(interface_->write_position_commands(action));
  ASSERT_EQ(interface_->commands()[0].mode, moteus::Mode::kStopped);
  ASSERT_EQ(interface_->commands()[1].mode, moteus::Mode::kStopped);
  ASSERT_EQ(interface_->commands()[2].mode, moteus::Mode::kStopped);
  ASSERT_EQ(interface_->commands()[3].mode, moteus::Mode::kStopped);
  ASSERT_EQ(interface_->commands()[4].mode, moteus::Mode::kStopped);
  ASSERT_EQ(interface_->commands()[5].mode, moteus::Mode::kStopped);
}

TEST_F(InterfaceTest, ThrowIfNoPosition) {
  Dictionary action;
  // all servos, but without any position command
  action("servo")("left_hip")("velocity") = 1.5;
  action("servo")("left_knee")("velocity") = 1.5;
  action("servo")("left_wheel")("velocity") = 1.5;
  action("servo")("right_hip")("velocity") = 1.5;
  action("servo")("right_knee")("velocity") = 1.5;
  action("servo")("right_wheel")("velocity") = 1.5;
  ASSERT_THROW(interface_->write_position_commands(action),
               PositionCommandError);
}

TEST_F(InterfaceTest, ForwardVelocityCommands) {
  Dictionary action;
  for (const auto& servo_name : joint_names()) {
    action("servo")(servo_name)("position") = 2 * M_PI;  // rad
    action("servo")(servo_name)("velocity") = M_PI;      // rad/s
  }
  interface_->write_position_commands(action);
  for (const auto& command : interface_->commands()) {
    ASSERT_EQ(command.mode, moteus::Mode::kPosition);
    ASSERT_EQ(command.position.position, 1.0);
    ASSERT_EQ(command.position.velocity, 0.5);
  }
}

TEST_F(InterfaceTest, MaximumTorques) {
  Dictionary action;
  constexpr double kFeasibleTorque = 0.5;        // N⋅m
  constexpr double kUnfeasisbleTorque = 1000.0;  // N⋅m
  for (auto servo_name : joint_names()) {
    action("servo")(servo_name)("position") = 0.0;  // rad
    action("servo")(servo_name)("maximum_torque") = kFeasibleTorque;
  }
  interface_->write_position_commands(action);
  for (const auto& command : interface_->commands()) {
    ASSERT_EQ(command.mode, moteus::Mode::kPosition);
    ASSERT_EQ(command.position.maximum_torque, kFeasibleTorque);
  }
  for (auto servo_name : joint_names()) {
    action("servo")(servo_name)("maximum_torque") = kUnfeasisbleTorque;
    ASSERT_THROW(interface_->write_position_commands(action),
                 PositionCommandError);
    action("servo")(servo_name)("maximum_torque") = kFeasibleTorque;
    ASSERT_NO_THROW(interface_->write_position_commands(action));
  }
}

TEST_F(InterfaceTest, ForwardFeedforwardTorques) {
  Dictionary action;
  for (const auto& servo_name : joint_names()) {
    action("servo")(servo_name)("position") = 0.0;             // rad
    action("servo")(servo_name)("feedforward_torque") = 0.42;  // N⋅m
  }
  interface_->write_position_commands(action);
  for (const auto& command : interface_->commands()) {
    ASSERT_DOUBLE_EQ(command.position.feedforward_torque, 0.42);
  }
  ASSERT_EQ(static_config::position_resolution().feedforward_torque,
            moteus::Resolution::kFloat);
}

TEST_F(InterfaceTest, GainScalesAreNotBounded) {
  Dictionary action;
  for (const auto& servo_name : joint_names()) {
    action("servo")(servo_name)("position") = 0.0;  // rad
    action("servo")(servo_name)("kp_scale") = 7.5;
    action("servo")(servo_name)("kd_scale") = 12.0;
  }
  interface_->write_position_commands(action);
  for (const auto& command : interface_->commands()) {
    ASSERT_DOUBLE_EQ(command.position.kp_scale, 7.5);
    ASSERT_DOUBLE_EQ(command.position.kd_scale, 12.0);
  }
}

//! Action holding all joints at zero with a given ki_scale and ilimit
inline Dictionary integral_action(double ki_scale, double ilimit) {
  Dictionary action;
  for (const auto& servo_name : joint_names()) {
    action("servo")(servo_name)("position") = 0.0;  // rad
    action("servo")(servo_name)("ki_scale") = ki_scale;
    action("servo")(servo_name)("ilimit") = ilimit;
    action("servo")(servo_name)("maximum_torque") = 1.0;
  }
  return action;
}

//! Observation where all joints are at a given position
inline Dictionary integral_observation(double time, double position) {
  Dictionary observation;
  observation("time") = time;
  for (const auto& servo_name : joint_names()) {
    observation("servo")(servo_name)("position") = position;
  }
  return observation;
}

TEST_F(InterfaceTest, IntegratorAccumulates) {
  // Target 0, measured -0.1 rad, ki = 2 N⋅m/(rad⋅s), dt = 1 ms
  const Dictionary action = integral_action(2.0, 1.0);
  interface_->write_position_commands(action, integral_observation(0.0, -0.1));
  // First call only initializes the time
  ASSERT_DOUBLE_EQ(interface_->integral_torque("left_knee"), 0.0);
  for (int i = 1; i <= 10; ++i) {
    interface_->write_position_commands(action,
                                        integral_observation(i * 1e-3, -0.1));
  }
  // 10 steps of 2.0 * 0.1 * 1e-3 = 2e-4 N⋅m
  ASSERT_NEAR(interface_->integral_torque("left_knee"), 2e-3, 1e-12);
  for (const auto& command : interface_->commands()) {
    ASSERT_NEAR(command.position.feedforward_torque, 2e-3, 1e-12);
  }
}

TEST_F(InterfaceTest, IntegratorAddsToFeedforward) {
  Dictionary action = integral_action(2.0, 1.0);
  for (const auto& servo_name : joint_names()) {
    action("servo")(servo_name)("feedforward_torque") = 0.1;
  }
  interface_->write_position_commands(action, integral_observation(0.0, -0.1));
  interface_->write_position_commands(action, integral_observation(1e-3, -0.1));
  for (const auto& command : interface_->commands()) {
    ASSERT_NEAR(command.position.feedforward_torque, 0.1 + 2e-4, 1e-12);
  }
}

TEST_F(InterfaceTest, IntegratorIsClampedToIlimit) {
  const Dictionary action = integral_action(1000.0, 0.05);
  for (int i = 0; i < 100; ++i) {
    interface_->write_position_commands(action,
                                        integral_observation(i * 1e-3, -1.0));
  }
  ASSERT_DOUBLE_EQ(interface_->integral_torque("left_hip"), 0.05);
  ASSERT_DOUBLE_EQ(interface_->commands()[0].position.feedforward_torque, 0.05);
}

TEST_F(InterfaceTest, IntegratorTimestepIsClamped) {
  const Dictionary action = integral_action(1.0, 10.0);
  interface_->write_position_commands(action, integral_observation(0.0, -1.0));
  // A one-second gap counts as kMaxIntegratorTimestep
  interface_->write_position_commands(action, integral_observation(1.0, -1.0));
  ASSERT_NEAR(interface_->integral_torque("left_hip"),
              default_action::kMaxIntegratorTimestep, 1e-12);
}

TEST_F(InterfaceTest, IntegratorResets) {
  Dictionary action = integral_action(2.0, 1.0);
  interface_->write_position_commands(action, integral_observation(0.0, -0.1));
  interface_->write_position_commands(action, integral_observation(1e-3, -0.1));
  ASSERT_GT(interface_->integral_torque("left_hip"), 0.0);

  // ki_scale = 0 resets
  action("servo")("left_hip")("ki_scale") = 0.0;
  interface_->write_position_commands(action, integral_observation(2e-3, -0.1));
  ASSERT_DOUBLE_EQ(interface_->integral_torque("left_hip"), 0.0);
  ASSERT_GT(interface_->integral_torque("left_knee"), 0.0);

  // NaN position target resets
  action("servo")("left_knee")("position") =
      std::numeric_limits<double>::quiet_NaN();
  interface_->write_position_commands(action, integral_observation(3e-3, -0.1));
  ASSERT_DOUBLE_EQ(interface_->integral_torque("left_knee"), 0.0);

  // Stop commands reset everything
  interface_->write_stop_commands();
  ASSERT_DOUBLE_EQ(interface_->integral_torque("right_hip"), 0.0);
}

TEST_F(InterfaceTest, IntegratorDisabledWithoutObservation) {
  const Dictionary action = integral_action(2.0, 1.0);
  interface_->write_position_commands(action);
  interface_->write_position_commands(action);
  ASSERT_DOUBLE_EQ(interface_->integral_torque("left_hip"), 0.0);
}

TEST_F(InterfaceTest, ThrowOnNegativeKiScale) {
  const Dictionary action = integral_action(-1.0, 1.0);
  ASSERT_THROW(
      interface_->write_position_commands(action, integral_observation(0, 0)),
      PositionCommandError);
}

}  // namespace upkie::cpp::interfaces
