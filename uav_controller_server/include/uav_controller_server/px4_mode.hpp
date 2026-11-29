// The controller as a PX4 flight mode, registered with the PX4 ROS 2 Interface Library
// (px4_ros2_cpp): "UAV Nav" shows up in QGroundControl and on the RC mode switch like
// PX4's own modes, PX4's failsafes treat it as one of them, and the library answers PX4's
// arming checks (with notReady(): the reason shows up in QGC).
//
// The library needs a plain rclcpp::Node, the controller is a lifecycle node: the mode
// lives on a node of its own, spun on its own thread. The controller hands it the latest
// setpoint (setSetpoint, any thread) and the mode sends it to PX4 at rate_hz while it is
// selected, through the library's trajectory setpoint type (position, velocity and
// acceleration, yaw).
//
// PX4 takes off from setpoints only in OFFBOARD: the mode comes with a mode executor that,
// once the vehicle is armed in the mode on the ground, flies PX4's own Takeoff mode to
// takeoff_altitude and then hands over to the mode (in the air it hands over at once).
#ifndef UAV_CONTROLLER_SERVER__PX4_MODE_HPP_
#define UAV_CONTROLLER_SERVER__PX4_MODE_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

namespace uav_controller_server
{

class Px4ExternalMode
{
public:
  struct Setpoint
  {
    Eigen::Vector3f position_ned{Eigen::Vector3f::Zero()};
    std::optional<Eigen::Vector3f> velocity_ned, acceleration_ned;
    float yaw_ned{0.f};
  };

  // node_name: the helper node (in the controller's namespace); mode_name < 25 characters.
  // takeoff_altitude: [m] above home for PX4's Takeoff mode (<= 0: PX4's MIS_TAKEOFF_ALT).
  Px4ExternalMode(
    const std::string & node_name, const std::string & mode_name, double rate_hz,
    double takeoff_altitude, const rclcpp::NodeOptions & options);
  ~Px4ExternalMode();

  // Starts the thread: it waits for PX4, registers the mode (again after a failure, every
  // few seconds) and then serves it until stop().
  void start();
  void stop();

  void setSetpoint(const Setpoint & sp);
  // Arming / run check: a reason makes PX4 refuse to arm in the mode (and leave it).
  void setNotReady(const std::optional<std::string> & reason);

  bool registered() const {return registered_;}
  // nav_state of the mode once registered (VehicleStatus::nav_state while it is selected).
  std::optional<uint8_t> modeId() const;
  const std::string & name() const {return mode_name_;}

private:
  class Mode;
  class Executor;
  void run();

  std::string node_name_, mode_name_;
  double rate_hz_, takeoff_altitude_;
  rclcpp::NodeOptions options_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<Mode> mode_;
  std::unique_ptr<Executor> executor_;
  std::thread thread_;
  std::atomic<bool> running_{false}, registered_{false};
  std::atomic<int> mode_id_{-1};

  mutable std::mutex mutex_;
  std::optional<Setpoint> setpoint_;
  std::optional<std::string> not_ready_;
};

}  // namespace uav_controller_server

#endif  // UAV_CONTROLLER_SERVER__PX4_MODE_HPP_
