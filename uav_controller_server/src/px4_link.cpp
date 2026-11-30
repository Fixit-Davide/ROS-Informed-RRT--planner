#include "uav_controller_server/px4_link.hpp"

#include <algorithm>

#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>

namespace uav_controller_server
{

using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;

std::string commandName(uint32_t command)
{
  switch (command) {
    case VehicleCommand::VEHICLE_CMD_DO_SET_MODE: return "SET_MODE";
    case VehicleCommand::VEHICLE_CMD_SET_NAV_STATE: return "SET_NAV_STATE";
    case VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM: return "ARM";
    default: return "command " + std::to_string(command);
  }
}

std::string ackResultName(uint8_t result)
{
  switch (result) {
    case VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED: return "ACCEPTED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED: return "TEMPORARILY_REJECTED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED: return "DENIED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_UNSUPPORTED: return "UNSUPPORTED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_FAILED: return "FAILED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS: return "IN_PROGRESS";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_CANCELLED: return "CANCELLED";
    default: return "result " + std::to_string(result);
  }
}

namespace
{
constexpr uint8_t kNoAnswer = 0xff;  // last_result of a command PX4 did not answer
bool refused(uint8_t r)
{
  return r != VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED &&
         r != VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS;
}
}  // namespace

bool CommandRetry::due(uint32_t command, double t)
{
  auto it = status_.find(command);
  if (it == status_.end()) {return true;}
  Status & s = it->second;
  if (s.waiting && t - s.last_sent > ack_timeout_) {
    // No answer: back off as for a refusal.
    s.waiting = false;
    s.last_result = kNoAnswer;
    ++s.refusals;
    s.interval = std::min(max_interval_, std::max(min_interval_, 2.0 * s.interval));
  }
  return !s.waiting && t - s.last_sent >= s.interval;
}

void CommandRetry::sent(uint32_t command, double t)
{
  Status & s = status_[command];
  s.last_sent = t;
  s.waiting = true;
  if (s.interval <= 0.0) {s.interval = min_interval_;}
}

bool CommandRetry::acked(uint32_t command, uint8_t result, double /*t*/)
{
  auto it = status_.find(command);
  if (it == status_.end()) {return false;}  // not ours (another component's command)
  Status & s = it->second;
  s.waiting = false;
  const std::optional<uint8_t> before = s.last_result;
  s.last_result = result;
  if (refused(result)) {
    ++s.refusals;
    s.interval = std::min(max_interval_, std::max(min_interval_, 2.0 * s.interval));
    return before != result;
  }
  s.interval = min_interval_;
  const bool news = before && refused(*before);
  s.refusals = 0;
  return news;
}

void CommandRetry::reset() {status_.clear();}

std::vector<std::string> CommandRetry::refusals() const
{
  std::vector<std::string> out;
  for (const auto & [cmd, s] : status_) {
    if (!s.last_result || !refused(*s.last_result)) {continue;}
    const std::string what = *s.last_result == kNoAnswer ? "no answer" : ackResultName(*s.last_result);
    out.push_back(
      commandName(cmd) + ": " + what +
      (s.refusals > 1 ? " (" + std::to_string(s.refusals) + " times)" : ""));
  }
  return out;
}

std::optional<std::string> notReadyToFly(
  const VehicleHealth & h, float min_remaining, uint8_t min_warning_refused)
{
  using px4_msgs::msg::BatteryStatus;
  if (h.battery_received) {
    // CHARGING is a state, not a severity: it never refuses a flight by itself.
    if (h.battery_warning != BatteryStatus::WARNING_CHARGING &&
      h.battery_warning >= min_warning_refused && h.battery_warning != BatteryStatus::WARNING_NONE)
    {
      return "battery warning " + std::to_string(h.battery_warning);
    }
    if (h.battery_remaining >= 0.f && h.battery_remaining < min_remaining) {
      return "battery at " + std::to_string(static_cast<int>(h.battery_remaining * 100.f + 0.5f)) +
             " % (below " + std::to_string(static_cast<int>(min_remaining * 100.f + 0.5f)) + " %)";
    }
  }
  if (auto why = cannotNavigate(h)) {return why;}
  return std::nullopt;
}

bool mayEngage(const EngageState & s)
{
  if (!s.external_mode) {return s.setpoints_streamed >= 10;}
  if (!s.registered) {return false;}
  if (!s.armed) {return true;}
  return s.airborne && !s.taking_off && !s.failsafe;
}

std::optional<std::string> cannotNavigate(const VehicleHealth & h)
{
  if (!h.position_received) {return std::nullopt;}  // only odometry: trust it
  if (!h.xy_valid || !h.z_valid) {return std::string("no valid position estimate");}
  if (!h.v_xy_valid || !h.v_z_valid) {return std::string("no valid velocity estimate");}
  return std::nullopt;
}

}  // namespace uav_controller_server
