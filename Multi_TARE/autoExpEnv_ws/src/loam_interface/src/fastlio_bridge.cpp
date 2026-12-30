// FAST-LIO2 已将点云变换到 camera_init，不能再做 LOAM 的坐标轴置换。
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Transform = geometry_msgs::msg::TransformStamped;

class FastlioBridge : public rclcpp::Node {
public:
  FastlioBridge() : Node("fastlio_bridge"), tf_(*this), fixed_(*this) {
    robot_ = declare_parameter<std::string>("robot_name", "robot_1");
    odom_pub_ = create_publisher<Odom>("/" + robot_ + "/state_estimation", 10);
    cloud_pub_ = create_publisher<Cloud>("/" + robot_ + "/registered_scan", 10);
    // 在预览模式中将机体原点作为车辆参考点，不估算车轴位置。
    Transform map, vehicle;
    map.header.stamp = vehicle.header.stamp = now();
    map.header.frame_id = "camera_init";
    map.child_frame_id = robot_ + "/map";
    vehicle.header.frame_id = robot_ + "/sensor";
    vehicle.child_frame_id = robot_ + "/vehicle";
    map.transform.rotation.w = vehicle.transform.rotation.w = 1.0;
    fixed_.sendTransform(std::vector<Transform>{map, vehicle});

    odom_.subscribe(this, "/Odometry", rmw_qos_profile_sensor_data);
    cloud_.subscribe(this, "/cloud_registered", rmw_qos_profile_sensor_data);
    sync_.reset(new message_filters::TimeSynchronizer<Odom, Cloud>(odom_, cloud_, 10));
    sync_->registerCallback(std::bind(&FastlioBridge::publish_pair, this,
                                      std::placeholders::_1, std::placeholders::_2));
    watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      if (!locked_ && last_stamp_ && now().seconds() - last_stamp_ > 1.0)
        lock("no fresh synchronized pair for 1 s");
    });
    RCLCPP_INFO(get_logger(), "Waiting for /Odometry and /cloud_registered with matching stamps");
  }

private:
  void lock(const char* reason) {
    locked_ = true;
    RCLCPP_ERROR(get_logger(), "Preview localization locked: %s; restart all nodes at rest", reason);
  }

  void publish_pair(const Odom::ConstSharedPtr &odom, const Cloud::ConstSharedPtr &cloud) {
    if (locked_) return;
    const double stamp = rclcpp::Time(odom->header.stamp).seconds();
    const double age = now().seconds() - stamp;
    if (stamp <= last_stamp_ || age > 0.5 || age < -0.1) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Rejected out-of-order/stale pair, age %.3f s", age);
      return;
    }
    const auto &p = odom->pose.pose.position;
    const auto &q = odom->pose.pose.orientation;
    const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (odom->header.frame_id != "camera_init" || odom->child_frame_id != "body" ||
        cloud->header.frame_id != "camera_init" || cloud->data.empty() ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm2) || std::abs(norm2 - 1.0) > 0.01) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "Rejected input: expected camera_init -> body and nonempty world cloud");
      return;
    }
    if (std::abs(p.z) > 10.0) return lock("height outside ground vehicle envelope");
    if (last_stamp_) {
      const double dt = stamp - last_stamp_;
      if (dt > 1.0) return lock("pose stamp gap");
      const double step = std::hypot(std::hypot(p.x-last_.x, p.y-last_.y), p.z-last_.z);
      if (step > 0.35 + 4.0 * dt) return lock("position jump");
    }
    last_ = p;
    last_stamp_ = stamp;
    Odom state = *odom;
    state.header.frame_id = robot_ + "/map";
    state.child_frame_id = robot_ + "/sensor";
    Transform pose;
    pose.header = state.header;
    pose.child_frame_id = state.child_frame_id;
    pose.transform.translation.x = p.x;
    pose.transform.translation.y = p.y;
    pose.transform.translation.z = p.z;
    pose.transform.rotation = q;
    tf_.sendTransform(pose);
    odom_pub_->publish(state);
    auto scan = std::make_unique<Cloud>(*cloud);
    scan->header.frame_id = state.header.frame_id;
    cloud_pub_->publish(std::move(scan));
    RCLCPP_INFO_ONCE(get_logger(), "FAST-LIO2 -> %s: first synchronized scan", robot_.c_str());
  }

  bool locked_ = false;
  double last_stamp_ = 0;
  geometry_msgs::msg::Point last_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  std::string robot_;
  tf2_ros::TransformBroadcaster tf_;
  tf2_ros::StaticTransformBroadcaster fixed_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  message_filters::Subscriber<Odom> odom_;
  message_filters::Subscriber<Cloud> cloud_;
  std::unique_ptr<message_filters::TimeSynchronizer<Odom, Cloud>> sync_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioBridge>());
  rclcpp::shutdown();
  return 0;
}
