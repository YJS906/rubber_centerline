#include "autorace_control/lane_adapter.hpp"
#include "autorace_control/pd_controller.hpp"
#include "autorace_control/pure_pursuit.hpp"
#include "autorace_control/vehicle_command.hpp"
#include "rubber_control/input_guard.hpp"
#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rubber_control_msgs/msg/cone_trajectory.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cmath>
#include <deque>
#include <optional>
#include <sstream>
#include <iomanip>
#include <string>
#include <stdexcept>
#include <vector>

namespace rubber_control {
using Trajectory = rubber_control_msgs::msg::ConeTrajectory;
using Point = autorace_control::Point2;
using Steady = std::chrono::steady_clock;
static double seconds(const builtin_interfaces::msg::Time & t) {
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}
static double wall_seconds() {
  return std::chrono::duration<double>(Steady::now().time_since_epoch()).count();
}

class Controller : public rclcpp::Node {
public:
  Controller() : Node("rubber_control"), tf_(get_clock()), listener_(tf_) {
    body_frame_ = option<std::string>("body_frame", "base_link");
    fixed_frame_ = option<std::string>("fixed_frame", "odom");
    interface_ = option<std::string>("command_interface", "ackermann");
    controller_ = option<std::string>("controller", "pd");
    base_speed_ = option("base_speed_mps", 0.0);
    gap_hold_s_ = option("path_gap_hold_s", 0.5);
    if (!std::isfinite(gap_hold_s_) || gap_hold_s_ < 0 || gap_hold_s_ > 1.5) {throw std::invalid_argument("Invalid path_gap_hold_s");}
    const double max_speed = option("max_speed_mps", 0.5);
    max_acceleration_ = option("max_acceleration_mps2", 0.4);
    rate_ = option("control_rate_hz", 50.0);
    limits_.max_age = option("input_max_age_s", 0.3);
    limits_.wall_timeout = option("input_wall_timeout_s", 0.5);
    limits_.future_tolerance = option("future_tolerance_s", 0.05);
    const int max_points = option("max_path_points", 2000);
    max_tf_age_ = option("max_tf_age_s", 0.15);
    max_tilt_ = option("max_roll_pitch_rad", 0.1);
    diagnostic_hz_ = option("diagnostic_hz", 1.0);
    lookahead_ = option("lookahead_radius_m", 0.5);
    pp_lookahead_ = option("pure_pursuit_lookahead_m", 0.3);
    fallback_max_x_ = option("fallback_max_x", 1.0);
    wheelbase_ = option("wheelbase_m", 0.2);
    config_.kp = option("kp", 0.8); config_.kd = option("kd", 0.05);
    config_.derivative.tau = option("tau_d", 0.1);
    config_.derivative.min_dt = option("min_dt_s", 0.001);
    config_.derivative.max_dt = option("max_dt_s", 0.5);
    config_.steering.angle_limit = option("delta_limit_rad", 0.511);
    config_.steering.max_rate = option("max_steering_rate_rad_s", 1.0);
    for (const auto value : {max_speed, max_acceleration_, rate_, limits_.max_age,
      limits_.wall_timeout, max_tf_age_, max_tilt_, lookahead_, pp_lookahead_,
      fallback_max_x_, wheelbase_}) {
      if (!std::isfinite(value) || value <= 0) {throw std::invalid_argument("Positive finite parameter required");}
    }
    if (!std::isfinite(base_speed_) || base_speed_ < 0 || base_speed_ > max_speed ||
      !std::isfinite(diagnostic_hz_) || diagnostic_hz_ < 0 || diagnostic_hz_ > rate_ ||
      !std::isfinite(limits_.future_tolerance) || limits_.future_tolerance < 0 ||
      limits_.future_tolerance > 0.1 || max_points < 2 || max_points > 10000 ||
      rate_ > 100 || limits_.max_age > 0.5 || limits_.wall_timeout > 1.0 ||
      config_.steering.angle_limit >= 1.5707963267948966 ||
      body_frame_.empty() || fixed_frame_.empty() || body_frame_ == fixed_frame_) {
      throw std::invalid_argument("Invalid speed, timing, size or frame parameter");
    }
    if (controller_ != "pd" && controller_ != "pure_pursuit") {throw std::invalid_argument("Unknown controller");}
    limits_.max_points = static_cast<std::size_t>(max_points);
    pd_.configure(config_); output_limiter_.configure(config_.steering);
    const auto command_topic = option<std::string>("command_topic", "/rubber_control/test/ack_cmd");
    if (interface_ == "ackermann") {
      ack_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(command_topic, 1);
    } else if (interface_ == "twist") {
      twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(command_topic, 1);
    } else {throw std::invalid_argument("command_interface must be ackermann or twist");}
    if (option("publish_markers", false)) {
      marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/rubber_control/markers", 1);
    }
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/rubber_control/status", 1);
    // Volatile reader: a late subscriber must wait for a new planner computation.
    trajectory_sub_ = create_subscription<Trajectory>(
      option<std::string>("trajectory_topic", "/rubber_cone/trajectory"), rclcpp::QoS(1).reliable(),
      [this](Trajectory::ConstSharedPtr msg) {receive(std::move(msg));});
    last_tick_wall_ = wall_seconds();
    timer_ = create_wall_timer(std::chrono::duration<double>(1. / rate_), [this] {tick();});
    RCLCPP_INFO(get_logger(), "READY: %s controller -> %s, base speed %.3f m/s",
      controller_.c_str(), command_topic.c_str(), base_speed_);
  }

  void shutdown_stop() {stop("shutdown");}

private:
  template<typename T> T option(const std::string & name, T initial) {
    rcl_interfaces::msg::ParameterDescriptor descriptor; descriptor.read_only = true;
    return declare_parameter<T>(name, initial, descriptor);
  }
  void stop(const std::string & reason) {
    ready_ = false; reason_ = reason; speed_ = 0; pd_.hold(); last_drive_ros_.reset();
    publish_command(0., output_limiter_.value());
  }
  bool clock_reset(double time) {
    const bool reversed = last_ros_ && time < *last_ros_;
    last_ros_ = time;
    if (reversed) {
      pending_.reset(); fixed_points_.clear(); prepared_ = false; processed_sequence_.reset();
      pd_.hold(); target_.reset(); tf_.clear(); stop("clock_reversed");
    }
    return reversed;
  }
  void receive(Trajectory::ConstSharedPtr msg) {
    const double time = now().seconds(); clock_reset(time);
    if (msg->source_id.empty() || msg->source_id.size() > 128 || !msg->sequence) {
      pending_.reset(); stop("invalid_source"); return;
    }
    if (source_id_ != msg->source_id) {
      if (std::find(retired_.begin(), retired_.end(), msg->source_id) != retired_.end()) {return;}
      if (!source_id_.empty()) {retired_.push_back(source_id_);}
      if (retired_.size() > 8) {retired_.pop_front();}
      source_id_ = msg->source_id; sequence_ = 0; processed_sequence_.reset();
      pd_.hold(); target_.reset(); last_drive_ros_.reset();
    }
    if (msg->sequence <= sequence_) {return;}  // Replays do not refresh the wall deadline.
    if (msg->epoch != epoch_) {pd_.hold(); target_.reset(); processed_sequence_.reset(); last_drive_ros_.reset();}
    epoch_ = msg->epoch; sequence_ = msg->sequence;
    pending_ = std::move(msg); received_wall_ = wall_seconds(); prepared_ = false;
    fixed_points_.clear();
    const auto reason = validate(time);
    if (!reason.empty() && !(reason == "planner_stop" && gap_reason())) {stop(reason);}
  }
  std::string validate(double time) const {
    if (!pending_) {return "awaiting_trajectory";}
    if (trajectory_sub_->get_publisher_count() != 1) {return "planner_publisher_count";}
    return invalid_input(seconds(pending_->path.header.stamp), seconds(pending_->valid_until),
      pending_->speed_scale, pending_->state, pending_->path.poses.size(), time,
      wall_seconds() - received_wall_, limits_);
  }
  bool gap_reason() const {
    if (!pending_) {return false;}
    const auto & r = pending_->stop_reason;
    return r == "no_cached_path" || r == "insufficient_remaining_path" ||
      r == "path_or_cone_expired" || r == "hold_visibility_unknown" || r == "held_path_expired";
  }
  bool hold_gap(double time, double wall) {
    if (!gap_reason() || !last_drive_ros_ || speed_ <= 0 ||
      time < *last_drive_ros_ || time - *last_drive_ros_ >= gap_hold_s_ ||
      wall - last_drive_wall_ >= gap_hold_s_) {return false;}
    // Stop decisions are checked before age in validate(); independently enforce
    // freshness here rather than allowing a zero-scale message to mask a timeout.
    const auto stamp = seconds(pending_->path.header.stamp);
    if (!invalid_input(stamp, stamp + limits_.max_age,
      1., "TRACKED", 2, time, wall - received_wall_, limits_).empty()) {return false;}
    // This is a bounded command hold, not reuse of expired path geometry.
    try {
      const auto pose = tf_.lookupTransform(body_frame_, fixed_frame_, tf2::TimePointZero);
      const auto body_stamp = seconds(pose.header.stamp);
      return body_stamp > 0 && time - body_stamp <= max_tf_age_ &&
        body_stamp <= time + limits_.future_tolerance && planar(pose).has_value();
    } catch (const tf2::TransformException &) {return false;}
  }

  struct PlanarTransform {double x, y, c, s;};
  std::optional<PlanarTransform> planar(const geometry_msgs::msg::TransformStamped & msg) const {
    const auto & p = msg.transform.translation; const auto & q = msg.transform.rotation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(norm) || std::abs(norm - 1.) > 0.001 ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {return std::nullopt;}
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
    if (std::max(std::abs(roll), std::abs(pitch)) > max_tilt_) {return std::nullopt;}
    return PlanarTransform{p.x, p.y, std::cos(yaw), std::sin(yaw)};
  }
  static Point transform(Point p, const PlanarTransform & t) {
    return {t.c*p.x - t.s*p.y + t.x, t.s*p.x + t.c*p.y + t.y};
  }
  bool project(double time, std::vector<Point> & body_points) {
    try {
      if (!prepared_) {
        const auto & path = pending_->path;
        if (path.header.frame_id.empty()) {reason_ = "empty_path_frame"; return false;}
        const auto origin = planar(tf_.lookupTransform(fixed_frame_, path.header.frame_id,
          rclcpp::Time(path.header.stamp, RCL_ROS_TIME)));
        if (!origin) {reason_ = "invalid_path_tf"; return false;}
        std::vector<Point> points; points.reserve(path.poses.size());
        for (const auto & p : path.poses) {
          if ((!p.header.frame_id.empty() && p.header.frame_id != path.header.frame_id) ||
            !std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y) ||
            !std::isfinite(p.pose.position.z)) {reason_ = "invalid_path_point"; return false;}
          points.push_back(transform({p.pose.position.x, p.pose.position.y}, *origin));
        }
        fixed_points_ = std::move(points); prepared_ = true;
      }
      // Move the observation-time path into the latest measured body pose.
      const auto pose = tf_.lookupTransform(body_frame_, fixed_frame_, tf2::TimePointZero);
      const auto stamp = seconds(pose.header.stamp);
      if (stamp <= 0 || time - stamp > max_tf_age_ || stamp > time + limits_.future_tolerance) {
        reason_ = "body_tf_stale"; return false;
      }
      const auto current = planar(pose);
      if (!current) {reason_ = "invalid_body_tf"; return false;}
      body_points.reserve(fixed_points_.size());
      for (const auto p : fixed_points_) {body_points.push_back(transform(p, *current));}
      return true;
    } catch (const tf2::TransformException &) {reason_ = "tf_unavailable"; return false;}
  }
  void tick() {
    const double time = now().seconds(), wall = wall_seconds();
    const double dt = std::clamp(wall - last_tick_wall_, 0., 2. / rate_); last_tick_wall_ = wall;
    clock_reset(time);
    reason_ = validate(time);
    std::optional<double> candidate;
    if (reason_.empty()) {
      std::vector<Point> points;
      if (project(time, points)) {
        const auto target = controller_ == "pd" ?
          autorace_control::radial_path_target(points, lookahead_, fallback_max_x_) :
          autorace_control::pure_pursuit_target(points, pp_lookahead_);
        if (!target) {reason_ = "no_forward_target";}
        else {
          if (target_ && target_->used_fallback != target->used_fallback) {pd_.reset_derivative();}
          target_ = target;
          if (controller_ == "pd") {
            if (!processed_sequence_ || *processed_sequence_ != pending_->sequence) {
              if (pd_.observe(target->point.y, seconds(pending_->path.header.stamp))) {
                observed_target_ = target;
                processed_sequence_ = pending_->sequence;
              } else {reason_ = "pd_sample_rejected";}
            }
            if (reason_.empty()) {candidate = pd_.command(wall);}
          } else {candidate = autorace_control::pure_pursuit_steering(target->point, wheelbase_);}
        }
      }
    }
    if (!candidate && reason_.empty()) {reason_ = "steering_unavailable";}
    if (base_speed_ == 0 && reason_.empty()) {reason_ = "zero_base_speed";}
    ready_ = reason_.empty();
    const auto steering = output_limiter_.update(
      ready_ && candidate ? *candidate : output_limiter_.value(), wall);
    if (ready_ && steering) {
      const double desired = base_speed_ * pending_->speed_scale;
      speed_ = std::min(desired, speed_ + max_acceleration_ * dt);
      publish_command(speed_, *steering); reason_ = "tracking";
      last_drive_ros_ = time; last_drive_wall_ = wall;
    } else if (reason_ == "planner_stop" && hold_gap(time, wall)) {
      pd_.hold(); processed_sequence_.reset();
      publish_command(speed_, output_limiter_.value()); reason_ = "holding_last_command";
    } else {
      if (reason_.empty()) {reason_ = "limiter_unavailable";}
      stop(reason_); processed_sequence_.reset();
    }
    if (marker_pub_) {publish_markers();}
    if (diagnostic_hz_ > 0 && wall - last_status_wall_ >= 1. / diagnostic_hz_) {
      last_status_wall_ = wall;
      if (status_pub_->get_subscription_count()) {publish_status();}
    }
  }
  void publish_command(double speed, double steering) {
    if (ack_pub_) {
      ackermann_msgs::msg::AckermannDrive command;
      command.speed = static_cast<float>(speed); command.steering_angle = static_cast<float>(steering);
      ack_pub_->publish(command);
    } else {
      geometry_msgs::msg::Twist command;
      const auto yaw = autorace_control::steering_to_yaw_rate(speed, steering, wheelbase_);
      if (yaw) {command.linear.x = speed; command.angular.z = *yaw;}
      twist_pub_->publish(command);
    }
  }
  void publish_markers() {
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray out;
    Marker circle;
    circle.header.frame_id = body_frame_; circle.header.stamp = now();
    circle.ns = "lookahead"; circle.id = 0; circle.type = Marker::LINE_STRIP;
    circle.pose.orientation.w = 1.; circle.scale.x = 0.012;
    circle.color.g = 1.; circle.color.b = 1.; circle.color.a = 1.;
    circle.frame_locked = true;
    circle.lifetime = rclcpp::Duration::from_seconds(0.3);
    const double radius = controller_ == "pd" ? lookahead_ : pp_lookahead_;
    for (int i = 0; i <= 96; ++i) {
      geometry_msgs::msg::Point p;
      p.x = radius * std::cos(i * 2. * std::acos(-1.) / 96.);
      p.y = radius * std::sin(i * 2. * std::acos(-1.) / 96.); p.z = 0.06;
      circle.points.push_back(p);
    }
    out.markers.push_back(circle);
    const auto chosen = controller_ == "pd" ? observed_target_ : target_;
    Marker target = circle; target.ns = "pd_input_target";
    target.type = Marker::SPHERE; target.points.clear();
    target.scale.x = target.scale.y = target.scale.z = 0.09;
    target.color.r = 1.; target.color.g = 0.; target.color.b = 1.;
    target.action = ready_ && chosen ? Marker::ADD : Marker::DELETE;
    if (chosen) {
      target.pose.position.x = chosen->point.x;
      target.pose.position.y = chosen->point.y; target.pose.position.z = 0.08;
    }
    out.markers.push_back(target);
    Marker label = target; label.ns = "target_label"; label.type = Marker::TEXT_VIEW_FACING;
    label.pose.position.z = 0.23; label.scale.z = 0.09;
    label.text = chosen && chosen->used_fallback ? "PD target (fallback)" : "PD target";
    if (controller_ != "pd") {label.text = "Pure pursuit target";}
    out.markers.push_back(label);
    Marker status = circle; status.ns = "steering_value"; status.points.clear();
    status.type = Marker::TEXT_VIEW_FACING; status.scale.z = 0.075;
    status.pose.position.x = -0.6; status.pose.position.z = 0.25;
    status.color.r = status.color.g = status.color.b = 1.;
    std::ostringstream text; text << std::fixed << std::setprecision(1)
      << "steer: " << output_limiter_.value() * 180. / std::acos(-1.) << " deg"
      << std::setprecision(2) << "  speed: " << speed_ << " m/s\n" << reason_;
    status.text = text.str(); out.markers.push_back(status);
    marker_pub_->publish(out);
  }

  void publish_status() {
    diagnostic_msgs::msg::DiagnosticArray msg; msg.header.stamp = now(); msg.header.frame_id = body_frame_;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "rubber_control"; status.message = reason_;
    status.level = ready_ ? status.OK : status.WARN;
    auto add = [&](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue item; item.key = key; item.value = value; status.values.push_back(item);
    };
    add("ready", ready_ ? "true" : "false"); add("controller", controller_);
    add("speed_mps", std::to_string(speed_)); add("steering_rad", std::to_string(output_limiter_.value()));
    add("sequence", std::to_string(sequence_)); add("state", pending_ ? pending_->state : "STOP");
    if (ready_ && target_) {
      add("target_x", std::to_string(target_->point.x)); add("target_y", std::to_string(target_->point.y));
    }
    msg.status.push_back(status); status_pub_->publish(msg);
  }

  tf2_ros::Buffer tf_; tf2_ros::TransformListener listener_;
  InputLimits limits_; autorace_control::PdConfig config_; autorace_control::PdController pd_;
  autorace_control::SteeringLimiter output_limiter_;
  std::string body_frame_, fixed_frame_, interface_, controller_, source_id_, reason_{"awaiting_trajectory"};
  double gap_hold_s_, last_drive_wall_{0};
  std::optional<double> last_drive_ros_;
  double base_speed_, max_acceleration_, rate_, max_tf_age_, max_tilt_, diagnostic_hz_;
  double lookahead_, pp_lookahead_, fallback_max_x_, wheelbase_;
  double received_wall_{0}, last_tick_wall_{0}, last_status_wall_{0}, speed_{0};
  std::uint64_t sequence_{0}, epoch_{0}; bool prepared_{false}, ready_{false};
  std::optional<double> last_ros_; std::optional<std::uint64_t> processed_sequence_;
  std::optional<autorace_control::PathTarget> target_, observed_target_;
  std::deque<std::string> retired_; std::vector<Point> fixed_points_;
  Trajectory::ConstSharedPtr pending_;
  rclcpp::Subscription<Trajectory>::SharedPtr trajectory_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr ack_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rubber_control

namespace {
volatile std::sig_atomic_t stopping = 0;
void request_stop(int) {stopping = 1;}
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop); std::signal(SIGTERM, request_stop);
  try {
    const auto node = std::make_shared<rubber_control::Controller>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !stopping) {executor.spin_once(std::chrono::milliseconds(20));}
    if (rclcpp::ok()) {
      node->shutdown_stop();
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    executor.remove_node(node);
  }
  catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("rubber_control"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
