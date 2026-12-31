/**
 * @file performance_test.cpp
 * @brief Measures how fast and how regularly the messages of the node come, with a real base.
 *
 *   ros2 run delsys_trignosdk_client_ros2 performance_test --ros-args --params-file my_sensors.yaml
 *     --seconds 300          for longer than 30 s
 *     --save /tmp/results    another folder than performance_results
 *
 * The way of the data has three layers here:
 *
 *   sensor --[radio, base, Windows, network]--> computer --[client, node]--> publish
 *          --[ROS 2]--> callback of the listener
 *
 * The base sends no time, so nobody can measure the first one from here: the time in a message is
 * estimated from the arrivals, and layer 2 has the jitter of the network in it. The performance test
 * of delsys_trignosdk_client looks at the network alone. The sensors are those of the parameter file.
 * The limits are at the top of this file.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "results.hpp"
#include "running_node.hpp"

namespace delsys_trignosdk_client_ros2::test
{
namespace
{

using human_msgs::msg::EmgArray;
using human_msgs::msg::InertialSensorArray;
using Transition = RunningNode::Transition;

/* The limits. First guesses, made without a base: set them after the first runs with one. */
constexpr double kPeriod = 13.5;    /**< between two radio frames [ms] */
constexpr double kRateError = 0.02; /**< part that the rate may be wrong */
constexpr double kDriver = 50.0;    /**< p95 from the end of a radio frame to publish [ms] */
constexpr double kRos = 5.0;        /**< p99 from publish to the listener [ms] */

int the_duration = 30;                          /**< how long it measures [s] */
std::string the_folder = "performance_results"; /**< where the results go */

/** @brief One message, and when it came to the listener. */
struct Arrival
{
  double measured{0.0};  /**< the time of its last value, from the message [ms] */
  double published{0.0}; /**< when the node sent it, from the middleware [ms] */
  double arrived{0.0};   /**< when the listener got it [ms] */
};

/** @brief The messages of one topic. */
struct Recording
{
  std::vector<Arrival> messages;            /**< in order */
  std::map<std::string, std::size_t> count; /**< of each channel or sensor: messages with values */
};

/**
 * @brief Writes a time as a number.
 * @param time The time.
 * @return The time [ms].
 */
double toMilliseconds(const rclcpp::Time & time)
{
  return static_cast<double>(time.nanoseconds()) / 1e6;
}

/** @brief One long recording, that all tests look at. */
class PerformanceTest : public testing::Test
{
protected:
  /** @brief Connects and records. */
  static void SetUpTestSuite()
  {
    running_ = std::make_unique<RunningNode>();
    ASSERT_TRUE(running_->node->set_parameter({"publish_together", true}).successful);
    ASSERT_TRUE(
      running_->change({Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
    results_ = std::make_unique<Results>(the_folder, "delsys_trignosdk_client_ros2");

    bool is_on = false;
    const auto emg = running_->subscribe<EmgArray>(
      "emg", [&is_on](const EmgArray & message, const rclcpp::MessageInfo & info) {
        if (is_on) {
          const auto & first = message.channels.front();
          const double length =
            1000.0 * static_cast<double>(first.voltage.size() - 1) / first.sample_rate;
          add(emg_, message, length, info);
          for (const auto & channel : message.channels) {
            emg_.count[channel.name] += std::isnan(channel.voltage.back()) ? 0U : 1U;
          }
        }
      });
    const auto inertial = running_->subscribe<InertialSensorArray>(
      "inertial", [&is_on](const InertialSensorArray & message, const rclcpp::MessageInfo & info) {
        if (is_on) {
          add(inertial_, message, 0.0, info);
        }
      });
    running_->listen(std::chrono::seconds(2));
    is_on = true;
    const std::clock_t start = std::clock();
    running_->listen(std::chrono::seconds(the_duration));
    const double load = static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC / the_duration;
    is_on = false;
    results_->print(
      "TRIGNO SDK ROS 2 PERFORMANCE TEST\n  Sensors: %zu\n  Duration: %d s\n  Middleware: %s\n"
      "  Load: %.1f %% of one processor core, node and listener",
      running_->parameter<std::vector<std::string>>("sensors").size(), the_duration,
      rmw_get_implementation_identifier(), 100.0 * load);
    ASSERT_GT(emg_.messages.size(), 1U);
  }

  /** @brief Disconnects, and saves the results. */
  static void TearDownTestSuite()
  {
    running_.reset();
    results_.reset();
  }

  /**
   * @brief Writes down one message.
   * @param recording Where.
   * @param message The message.
   * @param length From its first value to its last one [ms].
   * @param info What the middleware says about it.
   */
  template <typename Message>
  static void add(
    Recording & recording, const Message & message, double length, const rclcpp::MessageInfo & info)
  {
    recording.messages.push_back(
      {toMilliseconds(message.header.stamp) + length,
       static_cast<double>(info.get_rmw_message_info().source_timestamp) / 1e6,
       toMilliseconds(running_->node->now())});
  }

  static inline std::unique_ptr<Results> results_;     /**< the screen and the files */
  static inline std::unique_ptr<RunningNode> running_; /**< the node */
  static inline Recording emg_;                        /**< from ~/emg */
  static inline Recording inertial_;                   /**< from ~/inertial; can be empty */
};

TEST_F(PerformanceTest, RateOfTheMessages)
{
  results_->begin("RATE OF THE MESSAGES", "from the arrivals at the listener");
  for (const auto & [name, count] : emg_.count) {
    const double rate = static_cast<double>(count) / the_duration;
    results_->print(
      "  EMG of %s: %.2f of %.2f messages per second", name.c_str(), rate, 1000.0 / kPeriod);
    EXPECT_NEAR(rate, 1000.0 / kPeriod, kRateError * 1000.0 / kPeriod) << name;
  }
}

TEST_F(PerformanceTest, MessageJitter)
{
  results_->begin("MESSAGE JITTER", "time between two messages with EMG at the listener");
  std::vector<double> intervals;
  for (std::size_t i = 1; i < emg_.messages.size(); ++i) {
    intervals.push_back(emg_.messages[i].arrived - emg_.messages[i - 1].arrived);
  }
  const Statistics all = results_->add("arrival_interval", intervals, {0.0, 3.0 * kPeriod});
  EXPECT_NEAR(all.mean, kPeriod, kPeriod / 4);
}

TEST_F(PerformanceTest, LayerOfTheDriver)
{
  results_->begin("LAYER 2, DRIVER", "end of a radio frame to publish: network, client, node");
  std::vector<double> needed;
  for (const Arrival & message : emg_.messages) {
    /* A frame that came early begins where the one before ended: its end is then too late. */
    needed.push_back(std::max(0.0, message.published - message.measured));
  }
  EXPECT_LT(results_->add("driver", needed).p95, kDriver);
}

TEST_F(PerformanceTest, LayerOfRos)
{
  results_->begin("LAYER 3, ROS 2", "publish to callback of the listener");
  std::vector<double> needed;
  for (const Recording * const topic : {&emg_, &inertial_}) {
    for (const Arrival & message : topic->messages) {
      needed.push_back(message.arrived - message.published);
    }
  }
  EXPECT_LT(results_->add("ros2", needed).p99, kRos);
}

}  // namespace
}  // namespace delsys_trignosdk_client_ros2::test

/**
 * @brief Measures and prints the results.
 * @param argc Number of words of the command.
 * @param argv The words, see the top of this file.
 * @return 0 when all is within the limits.
 */
int main(int argc, char ** argv)
{
  using namespace delsys_trignosdk_client_ros2;
  testing::InitGoogleTest(&argc, argv);
  const std::vector<std::string> words = rclcpp::init_and_remove_ros_arguments(argc, argv);
  for (std::size_t i = 1; i < words.size(); i += 2) {
    const bool has_value = i + 1 < words.size();
    if (has_value && words[i] == "--seconds") {
      test::the_duration = std::max(1, std::atoi(words[i + 1].c_str()));
    } else if (has_value && words[i] == "--save") {
      test::the_folder = words[i + 1];
    } else {
      std::fprintf(stderr, "%s: only --seconds and --save, with a value.\n", words[i].c_str());
      return 1;
    }
  }
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
