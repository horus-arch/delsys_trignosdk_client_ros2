/**
 * @file feature_test.cpp
 * @brief Tests the node with a real base. Lay all sensors flat and still on a table.
 *
 *   ros2 run delsys_trignosdk_client_ros2 feature_test --ros-args --params-file my_sensors.yaml
 *
 * The sensors need mode 64 or another one with raw EMG, accelerometer and gyroscope.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "running_node.hpp"
#include <lifecycle_msgs/msg/state.hpp>

namespace delsys_trignosdk_client_ros2::test
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using human_msgs::msg::Emg;
using human_msgs::msg::EmgArray;
using human_msgs::msg::EmgInfo;
using human_msgs::msg::InertialSensor;
using human_msgs::msg::InertialSensorArray;
using std_srvs::srv::Trigger;
using Transition = RunningNode::Transition;

constexpr double kEnoughData = 0.9;      /**< part of the messages that must arrive */
constexpr double kFrames = 1.0 / 0.0135; /**< messages with EMG per second [Hz] */

/** @brief The node, connected and active for all tests. */
class FeatureTest : public testing::Test
{
protected:
  /** @brief Connects, and turns the data on. */
  static void SetUpTestSuite()
  {
    running_ = std::make_unique<RunningNode>();
    ASSERT_TRUE(running_->node->set_parameter({"publish_together", true}).successful);
    ASSERT_TRUE(running_->node->set_parameter({"publish_inertial", true}).successful);
    std::puts("Lay the sensors flat and still on the table.");
    ASSERT_TRUE(running_->change({Transition::TRANSITION_CONFIGURE}));
    ASSERT_TRUE(running_->change({Transition::TRANSITION_ACTIVATE}));
    names_ = running_->parameter<std::vector<std::string>>("sensors");
    running_->listen(5s); /* the filter finds the vertical */
  }

  /** @brief Disconnects. */
  static void TearDownTestSuite() { running_.reset(); }

  /**
   * @brief Expects messages in the right order, and with the time of now.
   * @param messages The messages.
   */
  template <typename Message>
  static void expectInOrder(const std::vector<Message> & messages)
  {
    const rclcpp::Time now = running_->node->now();
    for (std::size_t i = 1; i < messages.size(); ++i) {
      ASSERT_GT(rclcpp::Time(messages[i].header.stamp), rclcpp::Time(messages[i - 1].header.stamp));
    }
    const rclcpp::Time last(messages.back().header.stamp, now.get_clock_type());
    EXPECT_LT((now - last).seconds(), 0.5);
    EXPECT_GT((now - last).seconds(), 0.0);
  }

  static inline std::unique_ptr<RunningNode> running_; /**< the node */
  static inline std::vector<std::string> names_;       /**< of the sensors */
};

TEST_F(FeatureTest, TheEmgOfAllSensorsIsInOneMessage)
{
  const auto messages = running_->collect<EmgArray>("emg", 2s);
  ASSERT_GT(static_cast<double>(messages.size()), kEnoughData * 2 * kFrames);
  ASSERT_NO_FATAL_FAILURE(expectInOrder(messages));
  for (const EmgArray & message : messages) {
    ASSERT_GE(message.channels.size(), names_.size());
    for (const Emg & channel : message.channels) {
      ASSERT_FALSE(channel.name.empty());
      ASSERT_NEAR(
        static_cast<double>(channel.voltage.size()) / channel.sample_rate, 1.0 / kFrames, 1e-4);
      for (const float voltage : channel.voltage) {
        ASSERT_TRUE(std::isnan(voltage) || std::abs(voltage) < 0.02F) << channel.name;
      }
    }
  }
}

TEST_F(FeatureTest, TheInertialDataOfAllSensorsIsInOneMessage)
{
  const auto messages = running_->collect<InertialSensorArray>("inertial", 2s);
  ASSERT_GT(static_cast<double>(messages.size()), kEnoughData * 2 * kFrames);
  ASSERT_NO_FATAL_FAILURE(expectInOrder(messages));
  ASSERT_EQ(messages.back().sensors.size(), names_.size());
  for (const InertialSensor & sensor : messages.back().sensors) {
    const auto & q = sensor.orientation;
    EXPECT_FALSE(sensor.segment.name.empty());
    EXPECT_FALSE(sensor.header.frame_id.empty());
    EXPECT_NEAR(std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z)), 1.0, 0.01) << sensor.name;
  }
}

TEST_F(FeatureTest, SaysHowTheEmgIsMeasuredAlsoToALateListener)
{
  std::vector<EmgInfo> all;
  const auto subscription = running_->subscribe<EmgInfo>(
    "emg_info", [&all](const EmgInfo & info) { all.push_back(info); },
    rclcpp::QoS(1).reliable().transient_local());
  running_->listen(1s);
  ASSERT_EQ(all.size(), 1U);
  EXPECT_EQ(all.front().device.manufacturer, "Delsys");
  EXPECT_FALSE(all.front().device.serial_number.empty());
}

TEST_F(FeatureTest, NoParameterCanBeChangedWhileItIsConnected)
{
  const auto result = running_->node->set_parameter({"low_data", 0.5});
  EXPECT_FALSE(result.successful);
  EXPECT_FALSE(result.reason.empty());
}

TEST_F(FeatureTest, CalibratesEachSensor)
{
  const auto answer = running_->call<Trigger>("calibrate_imu");
  ASSERT_TRUE(answer) << "no answer";
  EXPECT_TRUE(answer->success) << answer->message;
  for (const std::string & name : names_) {
    EXPECT_NE(answer->message.find(name), std::string::npos) << answer->message;
  }
}

TEST_F(FeatureTest, TellsItsStateOnDiagnostics)
{
  const std::string name = running_->node->get_fully_qualified_name();
  std::size_t own = 0;
  for (const DiagnosticArray & message : running_->collect<DiagnosticArray>("/diagnostics", 3s)) {
    for (const DiagnosticStatus & status : message.status) {
      if (status.name == name) {
        ++own;
        EXPECT_NE(status.level, DiagnosticStatus::ERROR) << status.message;
        EXPECT_FALSE(status.values.empty());
      }
    }
  }
  EXPECT_GE(own, 2U);
}

TEST_F(FeatureTest, SendsNothingWhileItIsInactive)
{
  ASSERT_TRUE(running_->change({Transition::TRANSITION_DEACTIVATE}));
  EXPECT_TRUE(running_->collect<EmgArray>("emg", 1s).empty());
  ASSERT_TRUE(running_->change({Transition::TRANSITION_ACTIVATE}));
  EXPECT_FALSE(running_->collect<EmgArray>("emg", 1s).empty());
}

TEST_F(FeatureTest, ConnectsAgainAndGivesEachSensorItsOwnTopics)
{
  ASSERT_TRUE(
    running_->change({Transition::TRANSITION_DEACTIVATE, Transition::TRANSITION_CLEANUP}));
  ASSERT_TRUE(running_->node->set_parameter({"publish_together", false}).successful);
  ASSERT_TRUE(
    running_->change({Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
  for (const std::string & name : names_) {
    EXPECT_FALSE(running_->collect<EmgArray>(name + "/emg", 1s).empty()) << name;
    const auto messages = running_->collect<InertialSensorArray>(name + "/inertial", 1s);
    ASSERT_FALSE(messages.empty()) << name;
    ASSERT_EQ(messages.back().sensors.size(), 1U);
    EXPECT_EQ(messages.back().sensors.front().name, name);
  }
}

}  // namespace
}  // namespace delsys_trignosdk_client_ros2::test

/**
 * @brief Runs the tests.
 * @param argc Number of words of the command.
 * @param argv The words: options of GoogleTest and of ROS.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
