// What the controller makes of PX4's own state, without ROS: the answers to its commands
// (VehicleCommandAck) and whether the vehicle is fit to navigate (battery, estimator,
// failsafe). Kept apart from the server so it can be unit tested.
#ifndef UAV_CONTROLLER_SERVER__PX4_LINK_HPP_
#define UAV_CONTROLLER_SERVER__PX4_LINK_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace uav_controller_server
{

std::string commandName(uint32_t command);
std::string ackResultName(uint8_t result);

// When a PX4 command (set mode, arm) may be sent again. A command is sent at most every
// min_interval; PX4's refusal (denied, failed, temporarily rejected, unsupported) doubles
// that wait up to max_interval, so a vehicle that cannot arm is not spammed, and the reason
// is kept for the log and the diagnostics. Acceptance resets it. No answer within
// ack_timeout counts as a refusal too (the link or PX4 is not there).
class CommandRetry
{
public:
  CommandRetry(double min_interval = 1.0, double max_interval = 8.0, double ack_timeout = 1.5)
  : min_interval_(min_interval), max_interval_(max_interval), ack_timeout_(ack_timeout) {}

  bool due(uint32_t command, double t);
  void sent(uint32_t command, double t);
  // Returns true when this answer is news worth logging (a refusal different from the last
  // one for this command, or the first acceptance after refusals).
  bool acked(uint32_t command, uint8_t result, double t);
  void reset();

  struct Status
  {
    double last_sent{-1.0};
    double interval{0.0};
    bool waiting{false};               // sent, no answer yet
    std::optional<uint8_t> last_result;
    uint32_t refusals{0};
  };
  const std::map<uint32_t, Status> & status() const {return status_;}
  // "ARM: DENIED (3 times)", ...; empty when the last answer to every command was accepted.
  std::vector<std::string> refusals() const;

private:
  double min_interval_, max_interval_, ack_timeout_;
  std::map<uint32_t, Status> status_;
};

// The part of PX4's state that decides whether the controller may fly on.
struct VehicleHealth
{
  bool battery_received{false};
  float battery_remaining{-1.f};       // 0..1, < 0 unknown
  uint8_t battery_warning{0};          // BatteryStatus::WARNING_*
  bool position_received{false};
  bool xy_valid{true}, z_valid{true}, v_xy_valid{true}, v_z_valid{true};
  bool land_received{false};
  bool landed{true};
  bool failsafe{false};                // VehicleStatus::failsafe
  std::vector<std::string> failsafe_reasons;  // from FailsafeFlags
};

// Why a new flight (arming, takeoff) should not start, if it should not: battery below
// min_remaining or at a warning >= min_warning_refused, or no valid position estimate.
std::optional<std::string> notReadyToFly(
  const VehicleHealth & h, float min_remaining, uint8_t min_warning_refused);
// Why the vehicle cannot navigate now, if it cannot: no valid position or velocity estimate.
std::optional<std::string> cannotNavigate(const VehicleHealth & h);

// What decides whether auto_arm may ask PX4 for the controller's mode now.
struct EngageState
{
  bool external_mode{true};   // the controller's own PX4 mode (else OFFBOARD)
  bool registered{false};     // the external mode is registered with PX4
  int setpoints_streamed{0};  // OFFBOARD: setpoints sent so far
  bool armed{false};
  bool airborne{false};       // PX4's land detector
  bool taking_off{false};     // PX4's Takeoff mode flies the vehicle
  bool failsafe{false};       // PX4's failsafe flies the vehicle
};

// OFFBOARD: once PX4 has received a setpoint stream for a while (it refuses the mode
// before). The external mode, once registered: disarmed (the controller arms next, and
// the mode's executor flies PX4's Takeoff mode), or already flying in another mode, as
// after a takeoff from the RC or the PX4 shell: then the mode takes over in the air. Not
// during PX4's own takeoff (the executor's, or someone else's: it hands over itself), nor
// while PX4's failsafe flies the vehicle, nor armed on the ground in another mode.
bool mayEngage(const EngageState & s);

}  // namespace uav_controller_server

#endif  // UAV_CONTROLLER_SERVER__PX4_LINK_HPP_
