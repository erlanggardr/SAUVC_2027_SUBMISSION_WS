#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/global_position_target.hpp>
#include <mavros_msgs/msg/manual_control.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sstream>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
class Mission : public rclcpp::Node {
  enum MissionState { IDLE, DIVE, FORWARD_OUTBOUND, TURN_180, FORWARD_RETURN, FINISH, EMERGENCY };
  MissionState state_ = IDLE;
  const char* state_names_[7] = {"IDLE",           "DIVE",   "FORWARD_OUTBOUND", "TURN_180",
                                 "FORWARD_RETURN", "FINISH", "EMERGENCY"};
  Clock::time_point state_entered_ = Clock::now(), stable_since_{}, imu_received_{},
                    depth_received_{}, heartbeat_received_{}, mission_started_{};
  mavros_msgs::msg::State vehicle_;
  double heading_rad_ = 0, relative_altitude_m_ = 0, initial_altitude_m_ = 0,
         initial_heading_rad_ = 0, return_heading_rad_ = 0;
  double depth_setpoint_offset_m_ = 0.0;
  double depth_m_, outbound_duration_s_, return_duration_s_, outbound_power_, return_power_,
      depth_tolerance_m_, heading_tolerance_rad_, settle_s_, state_timeout_s_, mission_timeout_s_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr depth_sub_;
  rclcpp::Publisher<mavros_msgs::msg::ManualControl>::SharedPtr manual;
  rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude;
  rclcpp::Publisher<mavros_msgs::msg::GlobalPositionTarget>::SharedPtr depth_target;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr progress_;
  Clock::time_point progress_published_{};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start, abort;
  rclcpp::TimerBase::SharedPtr timer;
  double age(Clock::time_point t) {
    return std::chrono::duration<double>(Clock::now() - t).count();
  }
  // Fresh telemetry and confirmed autopilot mode are mandatory.
  bool ready() {
    return vehicle_.connected && vehicle_.armed && vehicle_.mode == "ALT_HOLD" &&
           age(heartbeat_received_) < 3 && age(imu_received_) < 1 && age(depth_received_) < 1 &&
           std::isfinite(heading_rad_) && std::isfinite(relative_altitude_m_);
  }
  void log_readiness() {
    RCLCPP_ERROR(get_logger(),
                 "Readiness: connected=%d armed=%d mode=%s heartbeat_age=%.3f imu_age=%.3f "
                 "depth_age=%.3f heading=%.3f altitude=%.3f",
                 vehicle_.connected, vehicle_.armed, vehicle_.mode.c_str(),
                 age(heartbeat_received_), age(imu_received_), age(depth_received_), heading_rad_,
                 relative_altitude_m_);
  }
  void transition(MissionState p) {
    state_ = p;
    state_entered_ = Clock::now();
    stable_since_ = {};
    progress_published_ = {};
    RCLCPP_INFO(get_logger(), "%s", state_names_[p]);
  }
  bool settled(bool ok) {
    if (!ok) {
      stable_since_ = {};
      return false;
    }
    if (stable_since_ == Clock::time_point{})
      stable_since_ = Clock::now();
    return age(stable_since_) >= settle_s_;
  }
  void command(double surge, double vertical, double heading, bool hold = true) {
    mavros_msgs::msg::ManualControl m;
    m.header.stamp = now();
    m.x = 1000 * surge;
    m.y = 0;
    m.z = 1000 * vertical;  // ArduSub neutral is 500, not 0.
    m.r = 0;
    manual->publish(m);
    if (hold) {
      mavros_msgs::msg::GlobalPositionTarget d;
      d.header.stamp = now();
      d.coordinate_frame = mavros_msgs::msg::GlobalPositionTarget::FRAME_GLOBAL_REL_ALT;
      // ArduSub ALT_HOLD handles only the altitude field.
      using Position = mavros_msgs::msg::GlobalPositionTarget;
      d.type_mask = Position::IGNORE_LATITUDE | Position::IGNORE_LONGITUDE | Position::IGNORE_VX |
                    Position::IGNORE_VY | Position::IGNORE_VZ | Position::IGNORE_AFX |
                    Position::IGNORE_AFY | Position::IGNORE_AFZ | Position::IGNORE_YAW |
                    Position::IGNORE_YAW_RATE;
      // Convert the home-relative target to the EKF-origin setpoint.
      d.altitude = initial_altitude_m_ - depth_m_ + depth_setpoint_offset_m_;
      depth_target->publish(d);
      mavros_msgs::msg::AttitudeTarget a;
      a.header.stamp = now();
      using Attitude = mavros_msgs::msg::AttitudeTarget;
      a.type_mask = Attitude::IGNORE_ROLL_RATE | Attitude::IGNORE_PITCH_RATE |
                    Attitude::IGNORE_YAW_RATE | Attitude::IGNORE_THRUST;
      a.orientation.z = std::sin(heading / 2);
      a.orientation.w = std::cos(heading / 2);
      attitude->publish(a);
    }
  }
  // Operator-readable status; this does not participate in control decisions.
  void publish_progress() {
    if (age(progress_published_) < 0.5)
      return;
    progress_published_ = Clock::now();
    const double elapsed = age(state_entered_);
    std::ostringstream message;
    message << std::fixed << std::setprecision(1) << "CURRENT: " << state_names_[state_] << " | ";
    switch (state_) {
      case IDLE:
        message << (ready() ? "Ready; waiting for START"
                            : "Waiting for armed ALT_HOLD and fresh telemetry")
                << " | NEXT: DIVE";
        break;
      case DIVE:
        message << std::setprecision(2) << "depth " << initial_altitude_m_ - relative_altitude_m_
                << "/" << depth_m_ << " m | timeout remaining " << std::setprecision(1)
                << std::max(0.0, state_timeout_s_ - elapsed) << " s | NEXT: FORWARD_OUTBOUND";
        break;
      case FORWARD_OUTBOUND:
      case FORWARD_RETURN: {
        const bool outbound = state_ == FORWARD_OUTBOUND;
        const double duration = outbound ? outbound_duration_s_ : return_duration_s_;
        const double power = outbound ? outbound_power_ : return_power_;
        message << "surge " << power * 100 << "% | elapsed " << std::min(elapsed, duration) << "/"
                << duration << " s | remaining " << std::max(0.0, duration - elapsed)
                << " s | NEXT: " << (outbound ? "TURN_180" : "FINISH");
        break;
      }
      case TURN_180: {
        const double error_deg =
            std::abs(std::remainder(return_heading_rad_ - heading_rad_, 2 * std::acos(-1.0))) *
            180 / std::acos(-1.0);
        message << "rotate 180 deg | heading error " << error_deg << " deg | timeout remaining "
                << std::max(0.0, state_timeout_s_ - elapsed) << " s | NEXT: FORWARD_RETURN";
        break;
      }
      case FINISH:
        message << "Surge stopped; depth and heading hold | NEXT: none (operator recovery)";
        break;
      case EMERGENCY:
        message << "Mission aborted; neutral command requested | NEXT: manual recovery";
        break;
    }
    std_msgs::msg::String output;
    output.data = message.str();
    progress_->publish(output);
  }

  void tick() {
    publish_progress();
    std_msgs::msg::String s;
    s.data = state_names_[state_];
    status->publish(s);
    if (state_ == IDLE) {
      if (vehicle_.connected)
        command(0, 0.5, 0, false);
      return;
    }
    if (state_ != EMERGENCY &&
        (!ready() || (state_ != FINISH && age(mission_started_) > mission_timeout_s_))) {
      log_readiness();
      transition(EMERGENCY);
    }
    if (state_ == EMERGENCY) {
      if (vehicle_.connected && vehicle_.armed)
        command(0, 0.5, 0, false);
      return;
    }
    if ((state_ == DIVE || state_ == TURN_180) && age(state_entered_) > state_timeout_s_) {
      RCLCPP_ERROR(get_logger(), "State timeout: %s altitude=%.3f heading=%.3f",
                   state_names_[state_], relative_altitude_m_, heading_rad_);
      transition(EMERGENCY);
      command(0, 0.5, 0, false);
      return;
    }
    switch (state_) {
      case DIVE: {
        double error = depth_m_ - (initial_altitude_m_ - relative_altitude_m_);
        command(0, 0.5, initial_heading_rad_);
        if (settled(std::abs(error) <= depth_tolerance_m_))
          transition(FORWARD_OUTBOUND);
        break;
      }
      case FORWARD_OUTBOUND:
        if (age(state_entered_) >= outbound_duration_s_) {
          command(0, 0.5, initial_heading_rad_);
          transition(TURN_180);
        } else
          command(outbound_power_, 0.5, initial_heading_rad_);
        break;
      case TURN_180:
        command(0, 0.5, return_heading_rad_);
        if (settled(std::abs(std::remainder(return_heading_rad_ - heading_rad_,
                                            2 * std::acos(-1.0))) <= heading_tolerance_rad_))
          transition(FORWARD_RETURN);
        break;
      case FORWARD_RETURN:
        if (age(state_entered_) >= return_duration_s_) {
          command(0, 0.5, return_heading_rad_);
          transition(FINISH);
        } else
          command(return_power_, 0.5, return_heading_rad_);
        break;
      case FINISH:
        command(0, 0.5, return_heading_rad_);
        break;
      default:
        break;
    }
  }

 public:
  Mission() : Node("mission_controller") {
    depth_m_ = declare_parameter("depth_m", 1.0);
    depth_setpoint_offset_m_ = declare_parameter("depth_setpoint_offset_m", 0.0);
    if (!std::isfinite(depth_setpoint_offset_m_) || std::abs(depth_setpoint_offset_m_) > 0.5)
      throw std::runtime_error("Invalid depth setpoint offset");
    outbound_duration_s_ = declare_parameter("outbound_s", 10.0);
    return_duration_s_ = declare_parameter("return_s", 10.0);
    outbound_power_ = declare_parameter("outbound_power", 0.3);
    return_power_ = declare_parameter("return_power", 0.3);
    depth_tolerance_m_ = declare_parameter("depth_tolerance_m", 0.1);
    heading_tolerance_rad_ =
        declare_parameter("heading_tolerance_deg", 3.0) * std::acos(-1.0) / 180;
    settle_s_ = declare_parameter("settle_s", 2.0);
    state_timeout_s_ = declare_parameter("state_timeout_s", 40.0);
    mission_timeout_s_ = declare_parameter("mission_timeout_s", 120.0);
    if (!(depth_m_ > 0 && outbound_duration_s_ > 0 && return_duration_s_ > 0 &&
          outbound_power_ > 0 && outbound_power_ <= 1 && return_power_ > 0 && return_power_ <= 1 &&
          depth_tolerance_m_ > 0 && heading_tolerance_rad_ > 0 && settle_s_ > 0 &&
          state_timeout_s_ > settle_s_ && mission_timeout_s_ > state_timeout_s_))
      throw std::runtime_error("Invalid mission parameters");
    state_sub = create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", 10, [this](mavros_msgs::msg::State::SharedPtr m) {
          vehicle_ = *m;
          heartbeat_received_ = Clock::now();
        });
    imu_sub = create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::SharedPtr m) {
          auto q = m->orientation;
          heading_rad_ = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          imu_received_ = Clock::now();
        });
    depth_sub_ = create_subscription<std_msgs::msg::Float64>(
        "/mavros/global_position/rel_alt", rclcpp::SensorDataQoS(),
        [this](std_msgs::msg::Float64::SharedPtr m) {
          relative_altitude_m_ = m->data;
          depth_received_ = Clock::now();
        });
    manual = create_publisher<mavros_msgs::msg::ManualControl>("/mavros/manual_control/send", 10);
    attitude =
        create_publisher<mavros_msgs::msg::AttitudeTarget>("/mavros/setpoint_raw/attitude", 10);
    depth_target =
        create_publisher<mavros_msgs::msg::GlobalPositionTarget>("/mavros/setpoint_raw/global", 10);
    status = create_publisher<std_msgs::msg::String>("/mission/state", 10);
    progress_ = create_publisher<std_msgs::msg::String>("/mission/status", 10);
    start = create_service<std_srvs::srv::Trigger>(
        "/mission/start", [this](std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr r) {
          r->success = (state_ == IDLE && ready()) || state_ == DIVE;
          if (!r->success)
            log_readiness();
          r->message = r->success ? "Started" : "Requires fresh telemetry, armed ALT_HOLD and IDLE";
          if (r->success && state_ == IDLE) {
            initial_altitude_m_ = relative_altitude_m_;
            initial_heading_rad_ = heading_rad_;
            return_heading_rad_ =
                std::remainder(heading_rad_ + std::acos(-1.0), 2 * std::acos(-1.0));
            mission_started_ = Clock::now();
            transition(DIVE);
          }
        });
    abort = create_service<std_srvs::srv::Trigger>(
        "/mission/abort", [this](std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr r) {
          if (state_ != IDLE)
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
