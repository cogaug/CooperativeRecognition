#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/detected_object.hpp>
#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <v2x_intf_msg/msg/recognition_ex.hpp>

#include "v2x_recognition_converter/object_converter_node.hpp"

using autoware_perception_msgs::msg::DetectedObject;
using autoware_perception_msgs::msg::DetectedObjects;
using geometry_msgs::msg::QuaternionStamped;
using sensor_msgs::msg::NavSatFix;
using v2x_intf_msg::msg::RecognitionEx;
using namespace std::chrono_literals;

namespace
{
// 2023-11-14 22:13:20.123456 UTC
constexpr int32_t kStampSec = 1700000000;
constexpr uint32_t kStampNanosec = 123456000;

geometry_msgs::msg::Quaternion yawQuaternion(double deg)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(deg * M_PI / 360.0);
  q.w = std::cos(deg * M_PI / 360.0);
  return q;
}

NavSatFix fix(double lat, double lon, int32_t sec = kStampSec)
{
  NavSatFix m;
  m.header.stamp.sec = sec;
  m.latitude = lat;
  m.longitude = lon;
  return m;
}

QuaternionStamped heading(double compass_deg)
{
  QuaternionStamped m;
  m.quaternion = yawQuaternion(compass_deg);
  return m;
}

DetectedObject object(double yaw_deg = 0.0, double x = 0.0, double y = 0.0)
{
  DetectedObject o;
  o.kinematics.pose_with_covariance.pose.position.x = x;
  o.kinematics.pose_with_covariance.pose.position.y = y;
  o.kinematics.pose_with_covariance.pose.orientation = yawQuaternion(yaw_deg);
  return o;
}

DetectedObject classified(uint8_t label, float probability)
{
  DetectedObject o = object();
  autoware_perception_msgs::msg::ObjectClassification c;
  c.label = label;
  c.probability = probability;
  o.classification.push_back(c);
  return o;
}

DetectedObjects objects(const std::vector<DetectedObject> & list)
{
  DetectedObjects m;
  m.header.stamp.sec = kStampSec;
  m.header.stamp.nanosec = kStampNanosec;
  m.objects = list;
  return m;
}
}  // namespace

class ConverterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // The position timer is off unless a test turns it on, so that only an object list produces
  // an output message.
  void start(
    std::vector<rclcpp::Parameter> params = {},
    const std::string & objects_topic = "/detected_objects")
  {
    bool timer_set = false;
    for (const auto & p : params) {
      timer_set = timer_set || p.get_name() == "position_period";
    }
    if (!timer_set) {
      params.emplace_back("position_period", 0.0);
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    converter_ = std::make_shared<ObjectConverterNode>(options);

    io_ = std::make_shared<rclcpp::Node>("converter_test_io");
    pub_objects_ = io_->create_publisher<DetectedObjects>(objects_topic, 10);
    pub_fix_ = io_->create_publisher<NavSatFix>("/fix", 10);
    pub_heading_ = io_->create_publisher<QuaternionStamped>("/heading", 10);
    sub_ = io_->create_subscription<RecognitionEx>(
      "/v2v/recognition_ex", 50,
      [this](const RecognitionEx::SharedPtr msg) {received_.push_back(*msg);});

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(converter_);
    executor_->add_node(io_);

    ASSERT_TRUE(
      spinUntil(
        [this]() {
          return pub_objects_->get_subscription_count() > 0 &&
          pub_fix_->get_subscription_count() > 0 &&
          pub_heading_->get_subscription_count() > 0 &&
          sub_->get_publisher_count() > 0;
        }, 10s)) << "the converter and the test node did not find each other";
  }

  void TearDown() override
  {
    executor_.reset();
    sub_.reset();
    pub_heading_.reset();
    pub_fix_.reset();
    pub_objects_.reset();
    io_.reset();
    converter_.reset();
  }

  bool spinUntil(const std::function<bool()> & done, std::chrono::nanoseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      if (done()) {return true;}
      executor_->spin_some(10ms);
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  void spinFor(std::chrono::nanoseconds duration)
  {
    spinUntil([]() {return false;}, duration);
  }

  void sendFix(const NavSatFix & m)
  {
    pub_fix_->publish(m);
    spinFor(200ms);
  }

  void sendHeading(const QuaternionStamped & m)
  {
    pub_heading_->publish(m);
    spinFor(200ms);
  }

  // Publishes the list and returns the message it was converted to.
  RecognitionEx convert(const DetectedObjects & m)
  {
    const size_t before = received_.size();
    pub_objects_->publish(m);
    EXPECT_TRUE(spinUntil([&]() {return received_.size() > before;}, 5s)) <<
      "no /v2v/recognition_ex message";
    return received_.size() > before ? received_.back() : RecognitionEx();
  }

  std::shared_ptr<ObjectConverterNode> converter_;
  rclcpp::Node::SharedPtr io_;
  rclcpp::Publisher<DetectedObjects>::SharedPtr pub_objects_;
  rclcpp::Publisher<NavSatFix>::SharedPtr pub_fix_;
  rclcpp::Publisher<QuaternionStamped>::SharedPtr pub_heading_;
  rclcpp::Subscription<RecognitionEx>::SharedPtr sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::vector<RecognitionEx> received_;
};

TEST_F(ConverterTest, NothingIsSentBeforeTheFirstFix)
{
  start();
  sendHeading(heading(90.0));
  pub_objects_->publish(objects({object()}));
  spinFor(500ms);
  EXPECT_TRUE(received_.empty());
}

TEST_F(ConverterTest, ObjectsWaitForTheFirstHeading)
{
  start();
  sendFix(fix(37.5, 127.0));
  pub_objects_->publish(objects({object()}));
  spinFor(500ms);
  EXPECT_TRUE(received_.empty());
}

TEST_F(ConverterTest, HeaderCarriesIdTimePositionAndHeading)
{
  start({rclcpp::Parameter("vehicle_id", 7)});
  sendFix(fix(37.5, 127.25));
  sendHeading(heading(90.0));

  const RecognitionEx out = convert(objects({object()}));

  EXPECT_EQ(out.vehicle_id, 7);
  EXPECT_EQ(out.vehicle_time, (std::vector<int32_t>{2023, 11, 14, 22, 13, 20, 123456}));
  ASSERT_EQ(out.vehicle_position.size(), 2u);
  EXPECT_FLOAT_EQ(out.vehicle_position[0], 37.5f);
  EXPECT_FLOAT_EQ(out.vehicle_position[1], 127.25f);
  EXPECT_NEAR(out.vehicle_heading, 90.0, 1e-3);
  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_EQ(out.object_data[0].detection_time, out.vehicle_time);
}

TEST_F(ConverterTest, ObjectPositionAndSpeed)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(0.0));

  DetectedObject o = object(0.0, 12.5, -3.25);
  o.kinematics.twist_with_covariance.twist.linear.x = 3.0;
  o.kinematics.twist_with_covariance.twist.linear.y = 4.0;
  const RecognitionEx out = convert(objects({o}));

  ASSERT_EQ(out.object_data.size(), 1u);
  ASSERT_EQ(out.object_data[0].object_position.size(), 2u);
  EXPECT_FLOAT_EQ(out.object_data[0].object_position[0], 12.5f);
  EXPECT_FLOAT_EQ(out.object_data[0].object_position[1], -3.25f);
  EXPECT_FLOAT_EQ(out.object_data[0].object_velocity, 5.0f);
}

// The object's yaw is counter-clockwise from the car's nose; the heading that goes out is a
// compass bearing, clockwise from north.
TEST_F(ConverterTest, ObjectHeadingIsACompassBearing)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(90.0));

  RecognitionEx out = convert(objects({object(0.0), object(90.0), object(-90.0), object(180.0)}));
  ASSERT_EQ(out.object_data.size(), 4u);
  EXPECT_NEAR(out.object_data[0].object_heading, 90.0, 1e-3);
  EXPECT_NEAR(out.object_data[1].object_heading, 0.0, 1e-3);
  EXPECT_NEAR(out.object_data[2].object_heading, 180.0, 1e-3);
  EXPECT_NEAR(out.object_data[3].object_heading, 270.0, 1e-3);

  sendHeading(heading(10.0));
  out = convert(objects({object(90.0), object(-170.0)}));
  ASSERT_EQ(out.object_data.size(), 2u);
  EXPECT_NEAR(out.vehicle_heading, 10.0, 1e-3);
  EXPECT_NEAR(out.object_data[0].object_heading, 280.0, 1e-3);
  EXPECT_NEAR(out.object_data[1].object_heading, 180.0, 1e-3);
}

TEST_F(ConverterTest, VehicleHeadingStaysWithin0To360)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(270.0));

  const RecognitionEx out = convert(objects({object(0.0)}));
  EXPECT_NEAR(out.vehicle_heading, 270.0, 1e-3);
  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_NEAR(out.object_data[0].object_heading, 270.0, 1e-3);
}

// Autoware: UNKNOWN 0, CAR 1, TRUCK 2, BUS 3, TRAILER 4, MOTORCYCLE 5, BICYCLE 6, PEDESTRIAN 7.
// V2X: unknown 0, vehicle 1, vru 2.
TEST_F(ConverterTest, AutowareLabelsAreMappedToV2xClasses)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(0.0));

  std::vector<DetectedObject> list;
  for (uint8_t label = 0; label <= 7; ++label) {
    list.push_back(classified(label, 0.876f));
  }
  list.push_back(object());
  const RecognitionEx out = convert(objects(list));

  ASSERT_EQ(out.object_data.size(), 9u);
  const std::vector<int> classes{0, 1, 1, 1, 1, 2, 2, 2, 0};
  const std::vector<int> accuracy{0, 88, 88, 88, 88, 88, 88, 88, 0};
  for (size_t i = 0; i < 9; ++i) {
    EXPECT_EQ(out.object_data[i].object_class, classes[i]) << "object " << i;
    EXPECT_EQ(out.object_data[i].recognition_accuracy, accuracy[i]) << "object " << i;
  }
}

TEST_F(ConverterTest, UnknownClassParameterReplacesClassZero)
{
  start({rclcpp::Parameter("unknown_class", 1)});
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(0.0));

  const RecognitionEx out = convert(objects({classified(0, 0.9f), object(), classified(7, 0.9f)}));

  ASSERT_EQ(out.object_data.size(), 3u);
  EXPECT_EQ(out.object_data[0].object_class, 1);
  EXPECT_EQ(out.object_data[0].recognition_accuracy, 0);
  EXPECT_EQ(out.object_data[1].object_class, 1);
  EXPECT_EQ(out.object_data[1].recognition_accuracy, 0);
  EXPECT_EQ(out.object_data[2].object_class, 2);
  EXPECT_EQ(out.object_data[2].recognition_accuracy, 90);
}

TEST_F(ConverterTest, LabelsAreCopiedWhenMappingIsOff)
{
  start({rclcpp::Parameter("map_autoware_label", false)});
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(0.0));

  const RecognitionEx out = convert(objects({classified(3, 0.5f), classified(7, 1.0f)}));

  ASSERT_EQ(out.object_data.size(), 2u);
  EXPECT_EQ(out.object_data[0].object_class, 3);
  EXPECT_EQ(out.object_data[0].recognition_accuracy, 50);
  EXPECT_EQ(out.object_data[1].object_class, 7);
  EXPECT_EQ(out.object_data[1].recognition_accuracy, 100);
}

TEST_F(ConverterTest, AtMost256ObjectsAreSent)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(0.0));

  std::vector<DetectedObject> list;
  for (int i = 0; i < 300; ++i) {
    list.push_back(object(0.0, i, 0.0));
  }
  const RecognitionEx out = convert(objects(list));

  ASSERT_EQ(out.object_data.size(), 256u);
  EXPECT_FLOAT_EQ(out.object_data[255].object_position[0], 255.0f);
}

TEST_F(ConverterTest, EmptyListCarriesTheVehicleItself)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(45.0));

  const RecognitionEx out = convert(objects({}));

  ASSERT_EQ(out.object_data.size(), 1u);
  const auto & self = out.object_data[0];
  EXPECT_EQ(self.object_position, (std::vector<float>{0.0f, 0.0f}));
  EXPECT_NEAR(self.object_heading, 45.0, 1e-3);
  EXPECT_EQ(self.object_class, 1);
  EXPECT_EQ(self.recognition_accuracy, 100);
  EXPECT_EQ(self.detection_time, out.vehicle_time);
}

TEST_F(ConverterTest, EmptyListNeedsNoHeading)
{
  start();
  sendFix(fix(37.5, 127.0));

  const RecognitionEx out = convert(objects({}));

  EXPECT_FLOAT_EQ(out.vehicle_heading, -1.0f);
  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_FLOAT_EQ(out.object_data[0].object_heading, 0.0f);
}

TEST_F(ConverterTest, EmptyListStaysEmptyWhenPositionIsNotAlwaysSent)
{
  start({rclcpp::Parameter("send_position_always", false)});
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(45.0));

  const RecognitionEx out = convert(objects({}));

  EXPECT_EQ(out.vehicle_id, 1);
  EXPECT_TRUE(out.object_data.empty());
}

// 10 m north in 1 s.
TEST_F(ConverterTest, OwnSpeedComesFromTheFixes)
{
  start();
  const double deg_per_m = 180.0 / (M_PI * 6378137.0);
  sendFix(fix(37.5, 127.0, kStampSec));
  sendFix(fix(37.5 + 10.0 * deg_per_m, 127.0, kStampSec + 1));
  sendHeading(heading(0.0));

  const RecognitionEx out = convert(objects({}));

  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_NEAR(out.object_data[0].object_velocity, 10.0, 0.01);
}

TEST_F(ConverterTest, OwnSpeedIsZeroAfterAGapInTheFixes)
{
  start();
  const double deg_per_m = 180.0 / (M_PI * 6378137.0);
  sendFix(fix(37.5, 127.0, kStampSec));
  sendFix(fix(37.5 + 10.0 * deg_per_m, 127.0, kStampSec + 5));
  sendHeading(heading(0.0));

  const RecognitionEx out = convert(objects({}));

  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_FLOAT_EQ(out.object_data[0].object_velocity, 0.0f);
}

TEST_F(ConverterTest, NanHeadingKeepsTheLastValidOne)
{
  start();
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(90.0));

  QuaternionStamped nan;
  nan.quaternion.x = nan.quaternion.y = nan.quaternion.z = nan.quaternion.w =
    std::numeric_limits<double>::quiet_NaN();
  sendHeading(nan);

  const RecognitionEx out = convert(objects({object(0.0)}));

  EXPECT_NEAR(out.vehicle_heading, 90.0, 1e-3);
  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_NEAR(out.object_data[0].object_heading, 90.0, 1e-3);
}

// vehicle_heading says "not available" (-1); the objects' headings still use the last one.
TEST_F(ConverterTest, OldHeadingIsSentAsNotAvailable)
{
  start({rclcpp::Parameter("heading_timeout", 0.3)});
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(90.0));
  spinFor(600ms);

  const RecognitionEx out = convert(objects({object(0.0)}));

  EXPECT_FLOAT_EQ(out.vehicle_heading, -1.0f);
  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_NEAR(out.object_data[0].object_heading, 90.0, 1e-3);
}

TEST_F(ConverterTest, ObjectsTopicParameter)
{
  start({rclcpp::Parameter("objects_topic", "/fused_objects")}, "/fused_objects");
  sendFix(fix(37.5, 127.0));
  sendHeading(heading(0.0));

  const RecognitionEx out = convert(objects({object(), object()}));
  EXPECT_EQ(out.object_data.size(), 2u);
}

class PositionTimerTest : public ConverterTest
{
protected:
  void startWithTimer()
  {
    start({rclcpp::Parameter("position_period", 0.05), rclcpp::Parameter("position_after", 0.3)});
  }
};

TEST_F(PositionTimerTest, NothingIsSentWithoutAFix)
{
  startWithTimer();
  spinFor(500ms);
  EXPECT_TRUE(received_.empty());
}

TEST_F(PositionTimerTest, PositionIsSentWhenNoObjectListArrives)
{
  startWithTimer();
  pub_fix_->publish(fix(37.5, 127.25));

  ASSERT_TRUE(spinUntil([this]() {return received_.size() >= 3;}, 5s));

  const RecognitionEx & out = received_.back();
  EXPECT_FLOAT_EQ(out.vehicle_position[0], 37.5f);
  EXPECT_FLOAT_EQ(out.vehicle_position[1], 127.25f);
  EXPECT_FLOAT_EQ(out.vehicle_heading, -1.0f);
  ASSERT_EQ(out.object_data.size(), 1u);
  EXPECT_EQ(out.object_data[0].object_class, 1);
  EXPECT_EQ(out.object_data[0].recognition_accuracy, 100);
  EXPECT_EQ(out.object_data[0].object_position, (std::vector<float>{0.0f, 0.0f}));
}

// While lists keep arriving the timer stays quiet; position_after seconds after the last one
// it takes over.
TEST_F(PositionTimerTest, TimerWaitsWhileObjectListsArrive)
{
  startWithTimer();
  pub_fix_->publish(fix(37.5, 127.0));
  pub_heading_->publish(heading(0.0));
  ASSERT_TRUE(spinUntil([this]() {return !received_.empty();}, 5s));

  for (int i = 0; i < 10; ++i) {
    pub_objects_->publish(objects({object(), object()}));
    spinFor(50ms);
  }
  received_.clear();
  for (int i = 0; i < 6; ++i) {
    pub_objects_->publish(objects({object(), object()}));
    spinFor(50ms);
  }
  ASSERT_FALSE(received_.empty());
  for (const auto & m : received_) {
    EXPECT_EQ(m.object_data.size(), 2u);
  }

  received_.clear();
  spinFor(300ms);
  received_.clear();
  ASSERT_TRUE(spinUntil([this]() {return !received_.empty();}, 5s));
  EXPECT_EQ(received_.back().object_data.size(), 1u);
}
