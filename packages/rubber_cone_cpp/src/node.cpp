#include "core.hpp"
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <random>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rubber_control_msgs/msg/cone_trajectory.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sstream>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <thread>

namespace rubber {
using Steady = std::chrono::steady_clock;
using Laser = sensor_msgs::msg::LaserScan;
using Trajectory = rubber_control_msgs::msg::ConeTrajectory;
static double wall() {
  return std::chrono::duration<double>(Steady::now().time_since_epoch()).count();
}
static int64_t ns(const builtin_interfaces::msg::Time &t) {
  return int64_t(t.sec) * 1000000000 + t.nanosec;
}
class Node : public rclcpp::Node {
public:
  Node() : rclcpp::Node("rubber_cone"), tf_(get_clock()), listener_(tf_) {
    const auto config = option<std::string>(
        "algorithm_config", ament_index_cpp::get_package_share_directory("rubber_cone_cpp") +
                                "/config/good_rubber.yaml");
    const auto cfg = YAML::LoadFile(config);
    fixed_ = option<std::string>("fixed_frame", "odom");
    body_ = option<std::string>("body_frame", "base_link");
    frame_ = option<std::string>("scan_frame", "");
    auto topic = option<std::string>("scan_topic", "/scan");
    hz_ = option("max_processing_hz", 20.);
    base_speed_ = option("base_speed_mps", .3);
    if (!std::isfinite(base_speed_) || base_speed_ < 0 || base_speed_ > .7)
      throw std::invalid_argument("base_speed_mps must be in [0, 0.7]");
    mux_outputs_ = option("publish_mux_outputs", true);
    if (mux_outputs_) {
      path_pub_ = create_publisher<nav_msgs::msg::Path>("/planning/cone_centerline", 1);
      speed_pub_ = create_publisher<std_msgs::msg::Float64>("/planning/cone_speed_ref", 1);
    }
    max_rays_ = option("max_scan_rays", 20000);
    wait_ = option("tf_wait_s", .03);
    pose_age_ = option("max_pose_age_s", .05);
    tilt_ = option("max_roll_pitch_rad", .1);
    timeout_ = cfg["control_bridge"]["scan_timeout_s"].as<double>();
    wall_timeout_ = cfg["control_bridge"]["wall_timeout_s"].as<double>();
    for (double v : {pose_age_, tilt_, timeout_, wall_timeout_})
      if (!std::isfinite(v) || v <= 0)
        throw std::invalid_argument("Invalid timeout/pose limits");
    if (!std::isfinite(hz_) || hz_ < 0 || !std::isfinite(wait_) || wait_ < 0 || wait_ > .1 ||
        max_rays_ <= 0 || fixed_.empty() || body_.empty() || topic.empty())
      throw std::invalid_argument("Invalid scan/timing configuration");
    core_ = std::make_unique<Core>(cfg, option("heading_rad", 0.));
    std::random_device random;
    std::ostringstream id;
    id << std::hex << random() << random() << random() << random();
    source_ = id.str();
    pub_ = create_publisher<Trajectory>("/rubber_cone/trajectory",
                                        rclcpp::QoS(1).reliable().transient_local());
    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_backward.nanoseconds = -1;
    jump_ = get_clock()->create_jump_callback(
        nullptr, [this](const rcl_time_jump_t &) { jumped_ = true; }, threshold);
    sub_ = create_subscription<Laser>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](Laser::ConstSharedPtr scan) { receive(std::move(scan)); });
    course_reset_sub_ = create_subscription<std_msgs::msg::Bool>("/mission/course_reset", 1,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          if (!msg->data) return;
          std::lock_guard<std::mutex> lock(mutex_);
          invalidate(now().nanoseconds(), "course_reset");
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { watchdog(); });
    progress_wall_ = wall();
    stop(0, "awaiting_scan");
    worker_ = std::thread([this] { work(); });
    RCLCPP_INFO(get_logger(), "READY native real_best_rubber; visualization disabled");
  }
  ~Node() override { close(); }
  void close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running_ = false;
      pending_.reset();
      if (rclcpp::ok())
        stop(now().nanoseconds(), "shutdown");
    }
    cv_.notify_all();
    if (worker_.joinable())
      worker_.join();
  }

private:
  template <typename T> T option(const std::string &key, T value) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    return declare_parameter<T>(key, value, d);
  }
  void publish(const Path &path, int64_t stamp, int64_t expiry, const std::string &reason) {
    Trajectory out;
    out.path.header.stamp = rclcpp::Time(std::max<int64_t>(0, stamp));
    out.path.header.frame_id = frame_;
    out.valid_until = rclcpp::Time(std::max<int64_t>(0, expiry));
    out.source_id = source_;
    out.epoch = epoch_;
    out.sequence = ++sequence_;
    out.stop_reason = reason;
    out.state = path.size() >= 2 ? "CURRENT" : "STOP";
    out.speed_scale = path.size() >= 2 ? 1 : 0;
    out.path.poses.reserve(path.size());
    for (auto &p : path) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = out.path.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.orientation.w = 1;
      out.path.poses.push_back(pose);
    }
    pub_->publish(out);
    if (mux_outputs_) {
      std_msgs::msg::Float64 speed;
      speed.data = base_speed_ * out.speed_scale;
      speed_pub_->publish(speed);
      // Preserve scan stamp/frame. Existing mux performs base_link projection,
      // P30 ownership and invalidation; only the common PD owns commands.
      if (out.speed_scale > 0 && out.path.poses.size() >= 2) {
        path_pub_->publish(out.path);
      } else {
        nav_msgs::msg::Path empty;
        empty.header = out.path.header;
        path_pub_->publish(empty);
      }
    }
  }
  void stop(int64_t stamp, const std::string &reason) {
    publish({}, stamp, stamp, reason);
    output_stamp_.reset();
  }
  void invalidate(int64_t stamp, const std::string &reason) {
    ++epoch_;
    pending_.reset();
    last_scan_.reset();
    accepted_.reset();
    stop(stamp, reason);
  }
  void consume_jump(int64_t stamp) {
    if (jumped_.exchange(false)) {
      tf_.clear();
      last_now_.reset();
      progress_wall_ = wall();
      invalidate(stamp, "clock_jump");
    }
  }
  void receive(Laser::ConstSharedPtr scan) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_)
      return;
    auto stamp = ns(scan->header.stamp);
    consume_jump(stamp);
    if (scan->header.frame_id.empty() || (!frame_.empty() && scan->header.frame_id != frame_)) {
      invalidate(stamp, "unexpected_scan_frame");
      return;
    }
    if (scan->ranges.empty() || scan->ranges.size() > size_t(max_rays_)) {
      invalidate(stamp, "invalid_scan_size");
      return;
    }
    if (!std::isfinite(scan->angle_min) || !std::isfinite(scan->angle_increment) ||
        !std::isfinite(scan->range_min) || !std::isfinite(scan->range_max) ||
        scan->angle_increment == 0 || scan->range_min < 0 || scan->range_max <= scan->range_min) {
      invalidate(stamp, "invalid_scan_metadata");
      return;
    }
    if (frame_.empty())
      frame_ = scan->header.frame_id;
    if (last_scan_ && stamp < *last_scan_)
      invalidate(stamp, "scan_time_reversed");
    if (last_scan_ && stamp == *last_scan_)
      return;
    last_scan_ = stamp;
    if (hz_ && accepted_ && stamp - *accepted_ < 1e9 / hz_)
      return;
    accepted_ = stamp;
    pending_ = Pending{scan, epoch_, wall()};
    cv_.notify_one();
  }
  Pose planar(const geometry_msgs::msg::TransformStamped &t, int64_t stamp, bool body) {
    const auto &p = t.transform.translation;
    const auto &q = t.transform.rotation;
    for (double v : {p.x, p.y, p.z, q.x, q.y, q.z, q.w})
      if (!std::isfinite(v))
        throw std::runtime_error("nonfinite_pose");
    double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (body && std::abs(norm - 1) > .001)
      throw std::runtime_error("invalid_body_rotation");
    double roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
    double pitch = std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x), -1., 1.));
    if (std::max(std::abs(roll), std::abs(pitch)) > tilt_)
      throw std::runtime_error("nonplanar_pose");
    if (ns(t.header.stamp) && std::abs(ns(t.header.stamp) - stamp) > pose_age_ * 1e9)
      throw std::runtime_error("pose_stamp_mismatch");
    return Pose(p.x, p.y, std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)));
  }
  std::optional<Pose> pose_at(const Laser &scan) {
    double deadline = wall() + wait_;
    while (running_) {
      try {
        auto time = rclcpp::Time(scan.header.stamp);
        auto pose = planar(tf_.lookupTransform(fixed_, scan.header.frame_id, time),
                           ns(scan.header.stamp), false);
        planar(tf_.lookupTransform(scan.header.frame_id, body_, time), ns(scan.header.stamp), true);
        return pose;
      } catch (const std::exception &) {
        if (wall() >= deadline)
          return {};
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
    return {};
  }
  void work() {
    uint64_t core_epoch = uint64_t(-1);
    while (true) {
      Pending job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return !running_ || pending_.has_value(); });
        if (!running_)
          return;
        job = *pending_;
        pending_.reset();
      }
      const auto stamp = ns(job.scan->header.stamp);
      Result result;
      std::string error;
      try {
        if (core_epoch != job.epoch) {
          core_->reset();
          core_epoch = job.epoch;
        }
        auto pose = pose_at(*job.scan);
        if (!pose) {
          core_->reset();
          error = "missing_pose";
        } else {
          const auto &m = *job.scan;
          Scan scan{{m.ranges.begin(), m.ranges.end()},
                    m.angle_min,
                    m.angle_increment,
                    m.range_min,
                    m.range_max};
          result = core_->process(scan, stamp, *pose);
        }
      } catch (const std::exception &e) {
        core_->reset();
        error = e.what();
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (!running_ || !rclcpp::ok())
        return;
      if (job.epoch != epoch_)
        continue;
      auto current = now().nanoseconds();
      consume_jump(current);
      if (job.epoch != epoch_)
        continue;
      if (current - stamp > timeout_ * 1e9 || wall() - job.wall > wall_timeout_) {
        invalidate(current, "result_expired");
        continue;
      }
      if (!error.empty()) {
        stop(stamp, error);
        continue;
      }
      publish(result.path, stamp, stamp + int64_t(timeout_ * 1e9), result.reason);
      if (result.path.empty())
        output_stamp_.reset();
      else
        output_stamp_ = stamp;
      output_wall_ = wall();
    }
  }
  void watchdog() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_)
      return;
    auto current = now().nanoseconds();
    auto w = wall();
    consume_jump(current);
    if (!last_now_ || current > *last_now_)
      progress_wall_ = w;
    else if (current < *last_now_)
      invalidate(current, "clock_reversed");
    last_now_ = current;
    if (output_stamp_) {
      if (current - *output_stamp_ > timeout_ * 1e9)
        invalidate(current, "scan_output_timeout");
      else if (w - std::max(output_wall_, progress_wall_) > wall_timeout_)
        invalidate(current, "wall_output_timeout");
    }
  }
  struct Pending {
    Laser::ConstSharedPtr scan;
    uint64_t epoch;
    double wall;
  };
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::JumpHandler::SharedPtr jump_;
  std::unique_ptr<Core> core_;
  std::string fixed_, body_, frame_, source_;
  double base_speed_;
  bool mux_outputs_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr speed_pub_;
  double hz_, wait_, pose_age_, tilt_, timeout_, wall_timeout_;
  int max_rays_;
  std::atomic<bool> running_{true}, jumped_{false};
  std::mutex mutex_;
  std::condition_variable cv_;
  std::thread worker_;
  std::optional<Pending> pending_;
  std::optional<int64_t> last_scan_, accepted_, output_stamp_, last_now_;
  uint64_t epoch_ = 0, sequence_ = 0;
  double progress_wall_ = 0, output_wall_ = 0;
  rclcpp::Publisher<Trajectory>::SharedPtr pub_;
  rclcpp::Subscription<Laser>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr course_reset_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace rubber
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rubber::Node>();
  rclcpp::spin(node);
  node->close();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
