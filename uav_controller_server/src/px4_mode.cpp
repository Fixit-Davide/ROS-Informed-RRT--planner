#include "uav_controller_server/px4_mode.hpp"

#include <chrono>
#include <exception>
#include <utility>

#include <px4_ros2/components/events.hpp>
#include <px4_ros2/components/health_and_arming_checks.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/components/wait_for_fmu.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/vehicle_state/home_position.hpp>
#include <px4_ros2/vehicle_state/land_detected.hpp>

using namespace std::chrono_literals;

namespace uav_controller_server
{

class Px4ExternalMode::Mode : public px4_ros2::ModeBase
{
public:
  Mode(rclcpp::Node & node, const std::string & name, Px4ExternalMode & owner, float rate_hz)
  : ModeBase(node, Settings(name)), owner_(owner)
  {
    setpoint_ = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
    setSetpointUpdateRate(rate_hz);
  }

  void checkArmingAndRunConditions(px4_ros2::HealthAndArmingCheckReporter & reporter) override
  {
    std::optional<std::string> why;
    {
      std::lock_guard<std::mutex> lock(owner_.mutex_);
      why = owner_.not_ready_;
    }
    if (why) {
      // Event arguments are fixed-size values, not text: the reason itself is in the
      // controller's log and on /diagnostics.
      reporter.armingCheckFailureExt(
        px4_ros2::events::ID("uav_nav_not_ready"), px4_ros2::events::Log::Error,
        "UAV Nav: navigation not ready");
    }
  }

  void updateSetpoint(float /*dt_s*/) override
  {
    std::optional<Setpoint> sp;
    {
      std::lock_guard<std::mutex> lock(owner_.mutex_);
      sp = owner_.setpoint_;
    }
    if (!sp) {return;}
    px4_ros2::TrajectorySetpoint t;
    t.withPosition(sp->position_ned).withYaw(sp->yaw_ned);
    if (sp->velocity_ned) {t.withVelocity(*sp->velocity_ned);}
    if (sp->acceleration_ned) {t.withAcceleration(*sp->acceleration_ned);}
    setpoint_->update(t);
  }

private:
  Px4ExternalMode & owner_;
  std::shared_ptr<px4_ros2::TrajectorySetpointType> setpoint_;
};

// Armed in the mode: take off with PX4's Takeoff mode if on the ground, then the mode.
class Px4ExternalMode::Executor : public px4_ros2::ModeExecutorBase
{
public:
  Executor(Mode & mode, const std::string & name, double takeoff_altitude)
  : ModeExecutorBase(Settings{}.activate(Settings::Activation::ActivateOnlyWhenArmed), mode),
    mode_(mode), name_(name), takeoff_altitude_(takeoff_altitude),
    home_(std::make_shared<px4_ros2::HomePosition>(mode)),
    land_(std::make_shared<px4_ros2::LandDetected>(mode))
  {
  }

  void onActivate() override
  {
    const auto log = node().get_logger();
    // PX4 publishes the land detector when it changes, not at a rate: any message counts
    // (lastValid()'s default 500 ms would call a vehicle hovering for a while landed).
    if (land_->lastValid(std::chrono::hours(24)) && !land_->landed()) {
      RCLCPP_INFO(log, "Airborne: handing over to mode '%s'", name_.c_str());
      runMode();
      return;
    }
    // PX4's Takeoff altitude is AMSL; NAN uses MIS_TAKEOFF_ALT above home.
    float altitude = NAN;
    if (takeoff_altitude_ > 0.0 && home_->altitudeValid()) {
      altitude = static_cast<float>(home_->globalPosition().z() + takeoff_altitude_);
    }
    RCLCPP_INFO(log, "Taking off with PX4's Takeoff mode to %.1f m", takeoff_altitude_);
    takeoff([this](px4_ros2::Result r) {
        if (r != px4_ros2::Result::Success) {
          RCLCPP_WARN(node().get_logger(), "Takeoff ended: %s", px4_ros2::resultToString(r));
          return;
        }
        RCLCPP_INFO(node().get_logger(), "Takeoff complete: handing over to mode '%s'", name_.c_str());
        runMode();
      }, altitude);
  }

  void onDeactivate(DeactivateReason reason) override
  {
    RCLCPP_INFO(
      node().get_logger(), "Mode executor deactivated (%s)",
      reason == DeactivateReason::FailsafeActivated ? "failsafe" : "mode change or disarm");
  }

private:
  rclcpp::Node & node() {return mode_.node();}
  void runMode()
  {
    scheduleMode(mode_.id(), [this](px4_ros2::Result r) {
        RCLCPP_INFO(node().get_logger(), "Mode '%s' ended: %s", name_.c_str(), px4_ros2::resultToString(r));
      });
  }

  Mode & mode_;
  std::string name_;
  double takeoff_altitude_;
  std::shared_ptr<px4_ros2::HomePosition> home_;
  std::shared_ptr<px4_ros2::LandDetected> land_;
};

Px4ExternalMode::Px4ExternalMode(
  const std::string & node_name, const std::string & mode_name, double rate_hz,
  double takeoff_altitude, const rclcpp::NodeOptions & options)
: node_name_(node_name), mode_name_(mode_name), rate_hz_(rate_hz),
  takeoff_altitude_(takeoff_altitude), options_(options)
{
}

Px4ExternalMode::~Px4ExternalMode() {stop();}

void Px4ExternalMode::start()
{
  if (running_) {return;}
  running_ = true;
  thread_ = std::thread([this]() {run();});
}

void Px4ExternalMode::stop()
{
  running_ = false;
  if (thread_.joinable()) {thread_.join();}
  // Unregistering happens in the destructors (executor first: it refers to the mode).
  executor_.reset();
  mode_.reset();
  node_.reset();
  registered_ = false;
  mode_id_ = -1;
}

void Px4ExternalMode::setSetpoint(const Setpoint & sp)
{
  std::lock_guard<std::mutex> lock(mutex_);
  setpoint_ = sp;
}

void Px4ExternalMode::setNotReady(const std::optional<std::string> & reason)
{
  std::lock_guard<std::mutex> lock(mutex_);
  not_ready_ = reason;
}

std::optional<uint8_t> Px4ExternalMode::modeId() const
{
  const int id = mode_id_;
  if (id < 0) {return std::nullopt;}
  return static_cast<uint8_t>(id);
}

void Px4ExternalMode::run()
{
  // The helper node is not part of the container: it gets its own context-free options
  // (no component remappings beyond what the controller was given) and its own executor.
  node_ = std::make_shared<rclcpp::Node>(node_name_, options_);
  const auto log = node_->get_logger();
  rclcpp::executors::SingleThreadedExecutor executor;
  while (running_ && rclcpp::ok() && !registered_) {
    try {
      if (!px4_ros2::waitForFMU(*node_, 2s, 2s)) {continue;}
      mode_ = std::make_unique<Mode>(*node_, mode_name_, *this, static_cast<float>(rate_hz_));
      executor_ = std::make_unique<Executor>(*mode_, mode_name_, takeoff_altitude_);
      if (executor_->doRegister()) {  // registers the mode with it
        mode_id_ = mode_->id();
        registered_ = true;
        RCLCPP_INFO(log, "Registered PX4 mode '%s' (nav_state %d)", mode_name_.c_str(), mode_id_.load());
        break;
      }
      RCLCPP_WARN(log, "PX4 did not register mode '%s', retrying", mode_name_.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(log, "Registering PX4 mode '%s' failed: %s; retrying", mode_name_.c_str(), e.what());
    }
    executor_.reset();
    mode_.reset();
    for (int i = 0; i < 30 && running_; ++i) {std::this_thread::sleep_for(100ms);}
  }
  if (!registered_) {return;}
  executor.add_node(node_);
  while (running_ && rclcpp::ok()) {executor.spin_once(50ms);}
  executor.remove_node(node_);
}

}  // namespace uav_controller_server
