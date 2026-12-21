#ifndef V2X_RECOGNITION_CONVERTER__OBJECT_CONVERTER_NODE_HPP_
#define V2X_RECOGNITION_CONVERTER__OBJECT_CONVERTER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <memory>
#include <string>

#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>

#include <v2x_intf_msg/msg/recognition_ex.hpp>
#include <v2x_intf_msg/msg/object.hpp>

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using autoware_perception_msgs::msg::DetectedObjects;

class ObjectConverterNode : public rclcpp::Node
{
public:
  explicit ObjectConverterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("v2x_object_converter", options)
  {
    vehicle_id_ = declare_parameter<int>("vehicle_id", 1);
    objects_topic_ = declare_parameter<std::string>("objects_topic", "/detected_objects");
    map_autoware_label_ = declare_parameter<bool>("map_autoware_label", true);
    unknown_class_ = declare_parameter<int>("unknown_class", 0);
    heading_timeout_ = declare_parameter<double>("heading_timeout", 2.0);
    send_position_always_ = declare_parameter<bool>("send_position_always", true);
    position_after_ = declare_parameter<double>("position_after", 0.5);
    position_period_ = declare_parameter<double>("position_period", 0.2);

    sub_objects_ = create_subscription<DetectedObjects>(
      objects_topic_, 10,
      std::bind(&ObjectConverterNode::objectsCallback, this, std::placeholders::_1));

    sub_fix_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/fix", 10,
      std::bind(&ObjectConverterNode::fixCallback, this, std::placeholders::_1));

    sub_heading_ =
      create_subscription<geometry_msgs::msg::QuaternionStamped>(
        "/heading", 10,
        std::bind(&ObjectConverterNode::headingCallback, this, std::placeholders::_1));

    pub_ = create_publisher<v2x_intf_msg::msg::RecognitionEx>(
      "/v2v/recognition_ex", 10);

    if (send_position_always_ && position_period_ > 0.0) {
      position_timer_ = create_wall_timer(
        std::chrono::duration<double>(position_period_),
        std::bind(&ObjectConverterNode::positionTimer, this));
    }
  }

private:
  void fixCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    if (std::isfinite(msg->latitude) && std::isfinite(msg->longitude)) {
      const double t = rclcpp::Time(msg->header.stamp).seconds();
      if (speed_ref_ && t - speed_ref_t_ >= 0.5) {
        const double k = M_PI / 180.0 * 6378137.0;
        const double north = (msg->latitude - speed_ref_->latitude) * k;
        const double east = (msg->longitude - speed_ref_->longitude) * k *
          std::cos(msg->latitude * M_PI / 180.0);
        own_speed_ = t - speed_ref_t_ < 2.0 ? std::hypot(north, east) / (t - speed_ref_t_) : 0.0;
        speed_ref_.reset();
      }
      if (!speed_ref_) {
        speed_ref_ = msg;
        speed_ref_t_ = t;
      }
    }
    last_fix_ = msg;
  }

  void positionTimer()
  {
    if (!last_fix_) return;
    const rclcpp::Time t = now();
    if (last_objects_time_.nanoseconds() > 0 &&
        (t - last_objects_time_).seconds() < position_after_) return;
    v2x_intf_msg::msg::RecognitionEx out;
    double ego_deg = 0.0;
    header(out, t, ego_deg);
    out.object_data.push_back(self(out, ego_deg));
    pub_->publish(out);
  }

  void header(v2x_intf_msg::msg::RecognitionEx & out, const rclcpp::Time & stamp, double & ego_deg)
  {
    out.vehicle_id = vehicle_id_;
    const int64_t ns = stamp.nanoseconds();
    std::time_t tt = ns / 1000000000LL;
    tm tm{};
    gmtime_r(&tt, &tm);
    out.vehicle_time = {
      tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec,
      static_cast<int32_t>((ns % 1000000000LL) / 1000)
    };
    out.vehicle_position = {
      static_cast<float>(last_fix_->latitude),
      static_cast<float>(last_fix_->longitude)
    };
    ego_deg = 0.0;
    bool heading_fresh = false;
    if (last_heading_) {
      tf2::Quaternion q_ego;
      tf2::fromMsg(last_heading_->quaternion, q_ego);
      ego_deg = std::fmod(tf2::getYaw(q_ego) * 180.0 / M_PI, 360.0);
      if (ego_deg < 0.0) ego_deg += 360.0;
      heading_fresh = (now() - last_heading_time_).seconds() <= heading_timeout_;
    }
    if (!heading_fresh) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "no valid /heading for %.1f s: vehicle_heading sent as -1", heading_timeout_);
    }
    out.vehicle_heading = heading_fresh ? static_cast<float>(ego_deg) : -1.0f;
  }

  v2x_intf_msg::msg::Object self(const v2x_intf_msg::msg::RecognitionEx & out, double ego_deg) const
  {
    v2x_intf_msg::msg::Object o;
    o.detection_time = out.vehicle_time;
    o.object_position = {0.0f, 0.0f};
    o.object_velocity = own_speed_;
    o.object_heading = static_cast<float>(ego_deg);
    o.object_class = 1;
    o.recognition_accuracy = 100;
    return o;
  }

  void headingCallback(
    const geometry_msgs::msg::QuaternionStamped::SharedPtr msg)
  {
    const auto & q = msg->quaternion;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) {
      return;
    }
    last_heading_ = msg;
    last_heading_time_ = now();
  }

  void objectsCallback(const DetectedObjects::SharedPtr msg)
  {
    if (!last_fix_ || (!last_heading_ && !msg->objects.empty()))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for /fix and /heading");
      return;
    }
    last_objects_time_ = now();

    RCLCPP_WARN_ONCE(
      get_logger(),
      "Get Object Information");

    v2x_intf_msg::msg::RecognitionEx out;
    double ego_deg = 0.0;
    header(out, rclcpp::Time(msg->header.stamp), ego_deg);

    for (const auto & obj : msg->objects)
    {
      if (out.object_data.size() >= 256) break;

      v2x_intf_msg::msg::Object o;

      o.detection_time = out.vehicle_time;

      const auto & p = obj.kinematics.pose_with_covariance.pose.position;
      o.object_position = {
        static_cast<float>(p.x),
        static_cast<float>(p.y)
      };

      const auto & v = obj.kinematics.twist_with_covariance.twist.linear;
      o.object_velocity = std::hypot(v.x, v.y);

      tf2::Quaternion q_obj;
      tf2::fromMsg(
        obj.kinematics.pose_with_covariance.pose.orientation, q_obj);

      double obj_deg = ego_deg - tf2::getYaw(q_obj) * 180.0 / M_PI;
      obj_deg = std::fmod(std::fmod(obj_deg, 360.0) + 360.0, 360.0);
      o.object_heading = static_cast<float>(obj_deg);

      if (!obj.classification.empty())
      {
        const int label = obj.classification[0].label;
        o.recognition_accuracy =
          static_cast<int32_t>(std::lround(obj.classification[0].probability * 100.0));
        if (!map_autoware_label_) {
          o.object_class = label;
        } else if (label >= 1 && label <= 4) {
          o.object_class = 1;
        } else if (label >= 5 && label <= 7) {
          o.object_class = 2;
        } else {
          o.object_class = unknown_class_;
          o.recognition_accuracy = 0;
        }
      }
      else
      {
        o.object_class = unknown_class_;
        o.recognition_accuracy = 0;
      }

      out.object_data.push_back(o);
    }

    if (out.object_data.empty() && send_position_always_) {
      out.object_data.push_back(self(out, ego_deg));
    }

    pub_->publish(out);
  }

  int vehicle_id_;
  std::string objects_topic_;
  bool map_autoware_label_{true};
  double heading_timeout_{2.0};
  rclcpp::Time last_heading_time_{0, 0, RCL_ROS_TIME};
  int unknown_class_{0};
  bool send_position_always_{true};
  double position_after_{0.5};
  double position_period_{0.2};
  rclcpp::Time last_objects_time_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr position_timer_;
  sensor_msgs::msg::NavSatFix::SharedPtr speed_ref_;
  double speed_ref_t_{0.0};
  float own_speed_{0.0f};

  rclcpp::Subscription<DetectedObjects>::SharedPtr sub_objects_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_fix_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr sub_heading_;
  rclcpp::Publisher<v2x_intf_msg::msg::RecognitionEx>::SharedPtr pub_;

  sensor_msgs::msg::NavSatFix::SharedPtr last_fix_;
  geometry_msgs::msg::QuaternionStamped::SharedPtr last_heading_;
};

#endif  // V2X_RECOGNITION_CONVERTER__OBJECT_CONVERTER_NODE_HPP_
