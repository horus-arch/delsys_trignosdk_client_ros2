/**
 * @file data_publisher.hpp
 * @brief Publishes what the sensors measure.
 */

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "delsys_trignosdk_client_ros2/delsys_trignosdk_parameters.hpp"
#include <delsys_trignosdk_client/types.hpp>
#include <human_msgs/msg/emg_array.hpp>
#include <human_msgs/msg/emg_info.hpp>
#include <human_msgs/msg/inertial_sensor_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace delsys_trignosdk_client_ros2
{

/**
 * @brief The topics with the data, and the messages on them. It calculates nothing.
 *
 * These are plain publishers, not those of a lifecycle node: the library sends data only between
 * activate and deactivate.
 */
class DataPublisher
{
public:
  /**
   * @brief Makes the topics.
   * @param node The node that they belong to.
   * @param params Its parameters.
   */
  DataPublisher(rclcpp_lifecycle::LifecycleNode & node, const delsys_trignosdk::Params & params);

  /**
   * @brief Publishes the EMG of one radio frame. What the radio has lost is NaN.
   * @param emg The EMG of all sensors.
   */
  void publish(const delsys_trignosdk_client::Emg & emg);

  /**
   * @brief Publishes one moment of the inertial sensors. What the radio has lost is NaN.
   * @param inertial What they measured.
   */
  void publish(const delsys_trignosdk_client::InertialFrame & inertial);

  /**
   * @brief Publishes how the EMG is measured. Who listens later gets it too.
   * @param info What the base says.
   */
  void publish(const delsys_trignosdk_client::BaseInfo & info);

private:
  using EmgArray = human_msgs::msg::EmgArray;
  using EmgInfo = human_msgs::msg::EmgInfo;
  using InertialSensorArray = human_msgs::msg::InertialSensorArray;

  /**
   * @brief Looks if the orientation of a sensor began again, as after a calibration.
   * @param sample What it measured.
   * @return True when it did: then the topic needs a new publisher, so that listeners notice it.
   */
  [[nodiscard]] bool isNewStart(const delsys_trignosdk_client::InertialSample & sample);

  /**
   * @brief Makes a new publisher for a topic of the sensors.
   * @param publisher The old one, and then the new one.
   */
  void renew(rclcpp::Publisher<InertialSensorArray>::SharedPtr & publisher);

  /**
   * @brief Brings a time of the library to the clock of ROS.
   * @param time The time.
   * @return The same time for a header.
   */
  [[nodiscard]] rclcpp::Time stampOf(delsys_trignosdk_client::Clock::time_point time) const;

  /**
   * @brief Finds the topic of a sensor.
   * @param sensor Its place in `sensors`.
   * @return The place of the topic in emg_ and inertial_.
   */
  [[nodiscard]] std::size_t topicOf(std::size_t sensor) const { return is_together_ ? 0 : sensor; }

  rclcpp_lifecycle::LifecycleNode & node_;
  std::string name_;
  bool is_together_; /**< one topic for all sensors */

  std::vector<std::vector<human_msgs::msg::Emg>> channels_; /**< names of each EMG channel */
  std::vector<human_msgs::msg::InertialSensor> sensors_;    /**< names of each inertial sensor */
  std::vector<delsys_trignosdk_client::Clock::time_point>
    starts_; /**< Inertial::start of each sensor, or zero before the first one */

  std::vector<rclcpp::Publisher<EmgArray>::SharedPtr> emg_; /**< one for all, or for each sensor */
  std::vector<rclcpp::Publisher<InertialSensorArray>::SharedPtr>
    inertial_; /**< the same; empty: nobody wants it */
  rclcpp::Publisher<EmgInfo>::SharedPtr info_;
};

}  // namespace delsys_trignosdk_client_ros2
