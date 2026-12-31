/**
 * @file data_publisher_test.cpp
 * @brief What arrives on the topics.
 */

#include "delsys_trignosdk_client_ros2/data_publisher.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace delsys_trignosdk_client_ros2
{
namespace
{

namespace trigno = delsys_trignosdk_client;
using human_msgs::msg::EmgArray;
using human_msgs::msg::EmgInfo;
using human_msgs::msg::InertialSensorArray;
using human_msgs::msg::Muscle;

/** @brief A node with two sensors, and somebody who listens to its topics. */
class DataPublisherTest : public testing::Test
{
protected:
  /**
   * @brief Makes the publisher.
   * @param changes More parameters with another value than their default.
   */
  void make(std::vector<rclcpp::Parameter> changes = {})
  {
    changes.emplace_back("sensors", std::vector<std::string>{"thigh", "shank"});
    changes.emplace_back(
      "shank.muscles", std::vector<std::string>{"right_tibialis_anterior", "soleus"});
    changes.emplace_back("shank.segment", "right_lower_leg");
    changes.emplace_back("shank.frame", "my_shank");
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "delsys_trignosdk",
      rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
    publisher_ =
      std::make_unique<DataPublisher>(*node_, delsys_trignosdk::ParamListener(node_).get_params());
    executor_.add_node(node_->get_node_base_interface());
  }

  /**
   * @brief Listens to a topic.
   * @tparam Message Its type.
   * @param topic Its name.
   * @param qos How it listens.
   * @return Where the messages go.
   */
  template <typename Message>
  std::shared_ptr<std::vector<Message>> listen(
    const std::string & topic, const rclcpp::QoS & qos = rclcpp::QoS(10))
  {
    auto messages = std::make_shared<std::vector<Message>>();
    subscriptions_.push_back(node_->create_subscription<Message>(
      topic, qos, [messages](const Message & message) { messages->push_back(message); }));
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (node_->count_publishers(topic) == 0 && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return messages;
  }

  /**
   * @brief Waits until a message has arrived.
   * @param messages Where the messages go.
   * @return The first one.
   */
  template <typename Message>
  Message first(const std::shared_ptr<std::vector<Message>> & messages)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (messages->empty() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return messages->empty() ? Message() : messages->front();
  }

  /** @brief Makes the EMG of both sensors, 200 ms old: the first has one channel, the other two. */
  static trigno::Emg emg()
  {
    trigno::Emg emg;
    emg.time = trigno::Clock::now() - std::chrono::milliseconds(200);
    emg.rate = 1259.26;
    emg.channels = {
      {0, 0, {1e-6, 2e-6}}, {1, 0, {3e-6, 4e-6}}, {1, 1, {trigno::kNaN, trigno::kNaN}}};
    return emg;
  }

  /** @brief Makes the inertial data of both sensors, 200 ms old; that of the first is lost. */
  static trigno::InertialFrame inertial()
  {
    trigno::InertialFrame inertial;
    inertial.time = trigno::Clock::now() - std::chrono::milliseconds(200);
    inertial.sensors.resize(2);
    trigno::InertialSample & sensor = inertial.sensors[1];
    sensor.sensor = 1;
    sensor.acceleration = {0.1, 0.2, 9.8};
    sensor.angular_velocity = {1.0, 2.0, 3.0};
    sensor.orientation = {0.5, 0.1, 0.2, 0.3};
    return inertial;
  }

  /**
   * @brief Says how old a message is.
   * @param header Its header.
   * @return Its age [s].
   */
  double ageOf(const std_msgs::msg::Header & header)
  {
    return (node_->now() - rclcpp::Time(header.stamp)).seconds();
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;          /**< the node */
  std::unique_ptr<DataPublisher> publisher_;                       /**< what is tested */
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_; /**< who listens */
  rclcpp::executors::SingleThreadedExecutor executor_;             /**< runs them */
};

TEST_F(DataPublisherTest, TheEmgOfAllSensorsIsInOneMessage)
{
  make();
  const auto all = listen<EmgArray>("/delsys_trignosdk/emg");
  EXPECT_EQ(node_->count_publishers("/delsys_trignosdk/thigh/emg"), 0U);
  publisher_->publish(emg());
  const EmgArray msg = first(all);
  ASSERT_EQ(msg.channels.size(), 3U);
  EXPECT_NEAR(ageOf(msg.header), 0.2, 0.15) << "the time of the first value, not of the message";

  EXPECT_EQ(msg.channels[0].name, "thigh") << "without a muscle it has the name of the sensor";
  EXPECT_EQ(msg.channels[0].muscle.side, Muscle::SIDE_UNKNOWN);
  EXPECT_EQ(msg.channels[0].voltage, (std::vector<float>{1e-6F, 2e-6F}));
  EXPECT_FLOAT_EQ(msg.channels[0].sample_rate, 1259.26F);
  EXPECT_EQ(msg.channels[0].header.stamp, msg.header.stamp);
  EXPECT_TRUE(std::isnan(msg.channels[0].quality)) << "nobody knows it";

  EXPECT_EQ(msg.channels[1].name, "right_tibialis_anterior");
  EXPECT_EQ(msg.channels[1].muscle.name, Muscle::TIBIALIS_ANTERIOR);
  EXPECT_EQ(msg.channels[1].muscle.side, Muscle::SIDE_RIGHT);
  EXPECT_EQ(msg.channels[2].name, "soleus");
  EXPECT_TRUE(std::isnan(msg.channels[2].voltage[1])) << "the radio has lost it";
  EXPECT_EQ(msg.channels[2].quality, 0.0F);
}

TEST_F(DataPublisherTest, TheInertialDataOfAllSensorsIsInOneMessage)
{
  make();
  const auto all = listen<InertialSensorArray>("/delsys_trignosdk/inertial");
  publisher_->publish(inertial());
  const InertialSensorArray msg = first(all);
  ASSERT_EQ(msg.sensors.size(), 2U);
  EXPECT_NEAR(ageOf(msg.header), 0.2, 0.15);
  EXPECT_EQ(msg.sensors[0].name, "thigh");
  EXPECT_EQ(msg.sensors[0].segment.name, "thigh") << "a name is enough";
  EXPECT_EQ(msg.sensors[0].header.frame_id, "delsys_trignosdk_thigh");
  EXPECT_TRUE(std::isnan(msg.sensors[0].linear_acceleration.z));

  const auto & sensor = msg.sensors[1];
  EXPECT_EQ(sensor.segment.name, human_msgs::msg::Segment::RIGHT_LOWER_LEG);
  EXPECT_EQ(sensor.header.frame_id, "my_shank");
  EXPECT_EQ(sensor.header.stamp, msg.header.stamp);
  EXPECT_DOUBLE_EQ(sensor.orientation.w, 0.5);
  EXPECT_DOUBLE_EQ(sensor.orientation.x, 0.1);
  EXPECT_DOUBLE_EQ(sensor.orientation.z, 0.3);
  EXPECT_DOUBLE_EQ(sensor.angular_velocity.y, 2.0);
  EXPECT_DOUBLE_EQ(sensor.linear_acceleration.z, 9.8);
  EXPECT_TRUE(std::isnan(sensor.magnetic_field.x));
}

TEST_F(DataPublisherTest, OrEachSensorHasItsOwnTopics)
{
  make({{"publish_together", false}});
  const auto thigh = listen<EmgArray>("/delsys_trignosdk/thigh/emg");
  const auto shank = listen<EmgArray>("/delsys_trignosdk/shank/emg");
  const auto moved = listen<InertialSensorArray>("/delsys_trignosdk/shank/inertial");
  EXPECT_EQ(node_->count_publishers("/delsys_trignosdk/emg"), 0U);
  EXPECT_EQ(node_->count_publishers("/delsys_trignosdk/inertial"), 0U);
  publisher_->publish(emg());
  publisher_->publish(inertial());
  EXPECT_EQ(first(thigh).channels.size(), 1U);
  const EmgArray msg = first(shank);
  ASSERT_EQ(msg.channels.size(), 2U);
  EXPECT_EQ(msg.channels[0].name, "right_tibialis_anterior");
  ASSERT_EQ(first(moved).sensors.size(), 1U);
  EXPECT_EQ(first(moved).sensors[0].name, "shank");
}

TEST_F(DataPublisherTest, ANewOrientationComesFromANewPublisher)
{
  for (const bool together : {false, true}) {
    make({{"publish_together", together}});
    const auto messages = listen<InertialSensorArray>(
      together ? "/delsys_trignosdk/inertial" : "/delsys_trignosdk/shank/inertial");
    const auto publisher = [&]() {
      return node_->get_publishers_info_by_topic(subscriptions_.back()->get_topic_name())
        .at(0)
        .endpoint_gid();
    };
    const auto send = [&](trigno::Clock::time_point start) {
      trigno::InertialFrame next = inertial();
      next.sensors[1].start = start;
      publisher_->publish(next);
    };
    const auto before = publisher();
    send(trigno::Clock::time_point(std::chrono::seconds(1)));
    send({}); /* without values */
    send(trigno::Clock::time_point(std::chrono::seconds(1)));
    EXPECT_EQ(publisher(), before);
    send(trigno::Clock::time_point(std::chrono::seconds(2)));
    EXPECT_NE(publisher(), before);
    executor_.remove_node(node_->get_node_base_interface());
    subscriptions_.clear();
    publisher_.reset();
    node_.reset();
  }
}

TEST_F(DataPublisherTest, WithoutInertialDataThereIsNoTopicForIt)
{
  make({{"publish_inertial", false}});
  listen<EmgArray>("/delsys_trignosdk/emg"); /* it is there */
  EXPECT_EQ(node_->count_publishers("/delsys_trignosdk/inertial"), 0U);
}

TEST_F(DataPublisherTest, HowTheEmgIsMeasuredWaitsForTheListener)
{
  make();
  trigno::BaseInfo info;
  info.serial = "BID: 0222";
  for (const double high_pass : {20.0, 10.0}) {
    trigno::SensorInfo & sensor = info.sensors.emplace_back();
    sensor.channels.emplace_back().kind = trigno::ChannelKind::EMG;
    sensor.emg_range = 0.011;
    sensor.high_pass = high_pass;
  }
  publisher_->publish(info);
  const EmgInfo msg = first(
    listen<EmgInfo>("/delsys_trignosdk/emg_info", rclcpp::QoS(1).reliable().transient_local()));
  EXPECT_EQ(msg.device.name, "delsys_trignosdk");
  EXPECT_EQ(msg.device.serial_number, "BID: 0222");
  EXPECT_TRUE(msg.signal.calibrated);
  EXPECT_FLOAT_EQ(msg.signal.max_range, 0.011F);
  EXPECT_FLOAT_EQ(msg.signal.min_range, -0.011F);
  EXPECT_EQ(msg.signal.high_pass_cutoff, 0.0F) << "not the same for both";
  EXPECT_EQ(msg.signal.low_pass_cutoff, 0.0F) << "not known";
}

}  // namespace
}  // namespace delsys_trignosdk_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
