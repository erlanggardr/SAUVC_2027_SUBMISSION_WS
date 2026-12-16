#include <algorithm>
#include <chrono>
#include <cmath>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/global_position_target.hpp>
#include <mavros_msgs/msg/manual_control.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
class Mission : public rclcpp::Node {
  enum Phase { IDLE, DIVE, OUTBOUND, TURN, RETURN, FINISH, EMERGENCY };
  Phase phase = IDLE;
  const char* names[7] = {"IDLE",           "DIVE",   "FORWARD_OUTBOUND", "TURN_180",
                          "FORWARD_RETURN", "FINISH", "EMERGENCY"};
  Clock::time_point entered = Clock::now(), stable{}, imu_time{}, depth_time{}, state_time{},
                    started{};
  mavros_msgs::msg::State vehicle;
  double yaw = 0, z = 0, origin = 0, initial = 0, target = 0;
  double depth, out_time, return_time, out_power, return_power, dive_input, depth_tol, yaw_tol,
      settle, timeout, mission_timeout;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pose_sub;
  rclcpp::Publisher<mavros_msgs::msg::ManualControl>::SharedPtr manual;
  rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude;
  rclcpp::Publisher<mavros_msgs::msg::GlobalPositionTarget>::SharedPtr depth_target;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start, abort;
  rclcpp::TimerBase::SharedPtr timer;
  double age(Clock::time_point t) {
    return std::chrono::duration<double>(Clock::now() - t).count();
  }
  bool ready() {
    return vehicle.connected && vehicle.armed && vehicle.mode == "ALT_HOLD" &&
           age(state_time) < 3 && age(imu_time) < 1 && age(depth_time) < 1 && std::isfinite(yaw) &&
           std::isfinite(z);
  }
  void transition(Phase p) {
    phase = p;
    entered = Clock::now();
    stable = {};
    RCLCPP_INFO(get_logger(), "%s", names[p]);
  }
  bool settled(bool ok) {
    if (!ok) {
      stable = {};
      return false;
    }
    if (stable == Clock::time_point{})
      stable = Clock::now();
    return age(stable) >= settle;
  }
  void command(double surge, double vertical, double heading, bool hold = true) {
    mavros_msgs::msg::ManualControl m;
    m.header.stamp = now();
    m.x = 1000 * surge;
    m.y = 0;
    m.z = 1000 * vertical;
    m.r = 0;
    manual->publish(m);
    if (hold) {
      mavros_msgs::msg::GlobalPositionTarget d;
      d.header.stamp = now();
      d.coordinate_frame = 6;
      d.type_mask = 3579;
      d.altitude = origin - depth;
      depth_target->publish(d);
      mavros_msgs::msg::AttitudeTarget a;
      a.header.stamp = now();
      a.type_mask = 71;
      a.orientation.z = std::sin(heading / 2);
      a.orientation.w = std::cos(heading / 2);
      attitude->publish(a);
    }
  }
  void tick() {
    std_msgs::msg::String s;
    s.data = names[phase];
    status->publish(s);
    if (phase == IDLE) {
      if (vehicle.connected)
        command(0, 0.5, 0, false);
      return;
    }
    if (phase != EMERGENCY && (!ready() || (phase != FINISH && age(started) > mission_timeout)))
      transition(EMERGENCY);
    if (phase == EMERGENCY) {
      if (vehicle.connected && vehicle.armed)
        command(0, 0.5, 0, false);
      return;
    }
    if ((phase == DIVE || phase == TURN) && age(entered) > timeout) {
      transition(EMERGENCY);
      command(0, 0.5, 0, false);
      return;
    }
    switch (phase) {
      case DIVE: {
        double error = depth - (origin - z);
        command(0, 0.5, initial);
        if (settled(std::abs(error) <= depth_tol))
          transition(OUTBOUND);
        break;
      }
      case OUTBOUND:
        if (age(entered) >= out_time) {
          command(0, 0.5, initial);
          transition(TURN);
        } else
          command(out_power, 0.5, initial);
        break;
      case TURN:
        command(0, 0.5, target);
        if (settled(std::abs(std::remainder(target - yaw, 2 * std::acos(-1.0))) <= yaw_tol))
          transition(RETURN);
        break;
      case RETURN:
        if (age(entered) >= return_time) {
          command(0, 0.5, target);
          transition(FINISH);
        } else
          command(return_power, 0.5, target);
        break;
      case FINISH:
        command(0, 0.5, target);
        break;
      default:
        break;
    }
  }

 public:
  Mission() : Node("mission_controller") {
    depth = declare_parameter("depth_m", 1.0);
    out_time = declare_parameter("outbound_s", 10.0);
    return_time = declare_parameter("return_s", 10.0);
    out_power = declare_parameter("outbound_power", 0.3);
    return_power = declare_parameter("return_power", 0.3);
    dive_input = declare_parameter("dive_input", 0.15);
    depth_tol = declare_parameter("depth_tolerance_m", 0.1);
    yaw_tol = declare_parameter("heading_tolerance_deg", 3.0) * std::acos(-1.0) / 180;
    settle = declare_parameter("settle_s", 2.0);
    timeout = declare_parameter("state_timeout_s", 40.0);
    mission_timeout = declare_parameter("mission_timeout_s", 120.0);
    if (!(depth > 0 && out_time > 0 && return_time > 0 && out_power > 0 && out_power <= 1 &&
          return_power > 0 && return_power <= 1 && dive_input > 0 && dive_input <= 0.5 &&
          depth_tol > 0 && yaw_tol > 0 && settle > 0 && timeout > settle &&
          mission_timeout > timeout))
      throw std::runtime_error("Invalid mission parameters");
    state_sub = create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", 10, [this](mavros_msgs::msg::State::SharedPtr m) {
          vehicle = *m;
          state_time = Clock::now();
        });
    imu_sub = create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::SharedPtr m) {
          auto q = m->orientation;
          yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          imu_time = Clock::now();
        });
    pose_sub = create_subscription<std_msgs::msg::Float64>(
        "/mavros/global_position/rel_alt", rclcpp::SensorDataQoS(),
        [this](std_msgs::msg::Float64::SharedPtr m) {
          z = m->data;
          depth_time = Clock::now();
        });
    manual = create_publisher<mavros_msgs::msg::ManualControl>("/mavros/manual_control/send", 10);
    attitude =
        create_publisher<mavros_msgs::msg::AttitudeTarget>("/mavros/setpoint_raw/attitude", 10);
    depth_target =
        create_publisher<mavros_msgs::msg::GlobalPositionTarget>("/mavros/setpoint_raw/global", 10);
    status = create_publisher<std_msgs::msg::String>("/mission/state", 10);
    start = create_service<std_srvs::srv::Trigger>(
        "/mission/start", [this](std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr r) {
          r->success = (phase == IDLE && ready()) || phase == DIVE;
          r->message = r->success ? "Started" : "Requires fresh telemetry, armed ALT_HOLD and IDLE";
          if (r->success && phase == IDLE) {
            origin = z;
            initial = yaw;
            target = std::remainder(yaw + std::acos(-1.0), 2 * std::acos(-1.0));
            started = Clock::now();
            transition(DIVE);
          }
        });
    abort = create_service<std_srvs::srv::Trigger>(
        "/mission/abort", [this](std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr r) {
          if (phase != IDLE)
            transition(EMERGENCY);
          r->success = true;
          r->message = "Abort requested";
        });
    timer = create_wall_timer(50ms, [this] { tick(); });
  }
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Mission>());
  rclcpp::shutdown();
}
