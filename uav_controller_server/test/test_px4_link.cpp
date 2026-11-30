// CommandRetry (PX4 command answers) and the readiness checks (battery, estimator).
#include <gtest/gtest.h>

#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>

#include "uav_controller_server/px4_link.hpp"

using px4_msgs::msg::BatteryStatus;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using uav_controller_server::CommandRetry;
using uav_controller_server::VehicleHealth;

namespace
{
constexpr uint32_t kArm = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
}

TEST(CommandRetry, WaitsForTheAnswerThenRetriesAtTheMinimumInterval)
{
  CommandRetry r(1.0, 8.0, 1.5);
  EXPECT_TRUE(r.due(kArm, 0.0));
  r.sent(kArm, 0.0);
  EXPECT_FALSE(r.due(kArm, 0.5));  // waiting for the ack
  EXPECT_FALSE(r.acked(kArm, VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED, 0.1));  // no news
  EXPECT_FALSE(r.due(kArm, 0.9));
  EXPECT_TRUE(r.due(kArm, 1.0));
  EXPECT_TRUE(r.refusals().empty());
}

TEST(CommandRetry, RefusalsBackOffAndAreReportedOnce)
{
  CommandRetry r(1.0, 8.0, 1.5);
  double t = 0.0;
  std::vector<double> sends;
  int news = 0;
  while (t < 30.0) {
    if (r.due(kArm, t)) {
      r.sent(kArm, t);
      sends.push_back(t);
      news += r.acked(kArm, VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED, t + 0.05);
    }
    t += 0.05;
  }
  // 1 s, then 2, 4, 8, 8, ... between tries: far fewer than one a second.
  ASSERT_GE(sends.size(), 4u);
  EXPECT_NEAR(sends[1] - sends[0], 2.0, 0.06);
  EXPECT_NEAR(sends[2] - sends[1], 4.0, 0.06);
  EXPECT_NEAR(sends[3] - sends[2], 8.0, 0.06);
  EXPECT_LE(sends.size(), 6u);
  EXPECT_EQ(news, 1);  // the same refusal is logged once
  ASSERT_EQ(r.refusals().size(), 1u);
  EXPECT_NE(r.refusals()[0].find("ARM: DENIED"), std::string::npos);
  // Accepted at last: news again, and back to the short interval.
  r.sent(kArm, t);
  EXPECT_TRUE(r.acked(kArm, VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED, t));
  EXPECT_TRUE(r.refusals().empty());
  EXPECT_TRUE(r.due(kArm, t + 1.0));
}

TEST(CommandRetry, NoAnswerCountsAsARefusal)
{
  CommandRetry r(1.0, 8.0, 1.5);
  r.sent(kArm, 0.0);
  EXPECT_FALSE(r.due(kArm, 1.4));
  EXPECT_FALSE(r.due(kArm, 1.6));  // timed out: now waits 2 s from the send
  EXPECT_TRUE(r.due(kArm, 2.0));
  ASSERT_EQ(r.refusals().size(), 1u);
  EXPECT_NE(r.refusals()[0].find("no answer"), std::string::npos);
  // Answers to commands this server never sent are ignored.
  EXPECT_FALSE(r.acked(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 2, 2.0));
}

TEST(Readiness, BatteryAndEstimator)
{
  VehicleHealth h;
  EXPECT_FALSE(uav_controller_server::notReadyToFly(h, 0.3f, BatteryStatus::WARNING_LOW));
  h.battery_received = true;
  h.battery_remaining = 0.25f;
  auto why = uav_controller_server::notReadyToFly(h, 0.3f, BatteryStatus::WARNING_LOW);
  ASSERT_TRUE(why);
  EXPECT_NE(why->find("25 %"), std::string::npos);
  h.battery_remaining = 0.8f;
  h.battery_warning = BatteryStatus::WARNING_LOW;
  EXPECT_TRUE(uav_controller_server::notReadyToFly(h, 0.3f, BatteryStatus::WARNING_LOW));
  // Refusing only from critical on: a low warning is let through.
  EXPECT_FALSE(uav_controller_server::notReadyToFly(h, 0.3f, BatteryStatus::WARNING_CRITICAL));
  // Charging is a state, not a severity.
  h.battery_warning = BatteryStatus::WARNING_CHARGING;
  EXPECT_FALSE(uav_controller_server::notReadyToFly(h, 0.3f, BatteryStatus::WARNING_LOW));
  h.battery_warning = BatteryStatus::WARNING_NONE;
  // The estimator: only judged once vehicle_local_position arrives.
  h.xy_valid = false;
  EXPECT_FALSE(uav_controller_server::cannotNavigate(h));
  h.position_received = true;
  ASSERT_TRUE(uav_controller_server::cannotNavigate(h));
  EXPECT_EQ(*uav_controller_server::notReadyToFly(h, 0.3f, BatteryStatus::WARNING_LOW),
    "no valid position estimate");
  h.xy_valid = true;
  h.v_z_valid = false;
  EXPECT_EQ(*uav_controller_server::cannotNavigate(h), "no valid velocity estimate");
}

TEST(Engage, TakesOverAVehicleAlreadyFlyingInAnotherMode)
{
  using uav_controller_server::EngageState;
  using uav_controller_server::mayEngage;
  EngageState s;
  // Not before the external mode is registered.
  EXPECT_FALSE(mayEngage(s));
  s.registered = true;
  // On the ground, disarmed: select the mode, then arm.
  EXPECT_TRUE(mayEngage(s));
  // Armed on the ground in another mode: the pilot is in charge.
  s.armed = true;
  EXPECT_FALSE(mayEngage(s));
  // PX4's Takeoff mode is flying (the mode's own executor, or a takeoff from the shell).
  s.airborne = true;
  s.taking_off = true;
  EXPECT_FALSE(mayEngage(s));
  // Hovering in Hold after that takeoff: take over in the air.
  s.taking_off = false;
  EXPECT_TRUE(mayEngage(s));
  // Never while PX4's failsafe flies the vehicle.
  s.failsafe = true;
  EXPECT_FALSE(mayEngage(s));
  // OFFBOARD: once PX4 has had a setpoint stream for a while, armed or not.
  EngageState o;
  o.external_mode = false;
  o.setpoints_streamed = 9;
  EXPECT_FALSE(mayEngage(o));
  o.setpoints_streamed = 10;
  EXPECT_TRUE(mayEngage(o));
}
