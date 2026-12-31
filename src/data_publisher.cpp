/**
 * @file data_publisher.cpp
 * @brief Publishes what the sensors measure.
 */

#include "delsys_trignosdk_client_ros2/data_publisher.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>

#include "delsys_trignosdk_client_ros2/settings.hpp"

namespace delsys_trignosdk_client_ros2
{

namespace trigno = delsys_trignosdk_client;

namespace
{

constexpr std::size_t kDepth = 10; /**< messages that a topic keeps for a slow listener */
constexpr trigno::Clock::time_point kNever{}; /**< InertialSample::start without values */

/**
 * @brief Copies three values.
 * @param from The values.
 * @param to Gets them.
 */
void copy(const trigno::Vector3 & from, geometry_msgs::msg::Vector3 & to)
{
  to.x = from[0];
  to.y = from[1];
  to.z = from[2];
}

/**
 * @brief Splits a name into the side of the body and the muscle.
 * @param name As "right_rectus_femoris".
 * @return Both; without a side in the name it is unknown.
 */
human_msgs::msg::Muscle muscleOf(const std::string & name)
{
  using human_msgs::msg::Muscle;
  Muscle muscle;
  muscle.name = name;
  for (const auto & [word, side] :
       {std::pair("left_", Muscle::SIDE_LEFT), std::pair("right_", Muscle::SIDE_RIGHT)}) {
    if (name.rfind(word, 0) == 0) {
      muscle.side = side;
      muscle.name = name.substr(std::string(word).size());
    }
  }
  return muscle;
}

/**
 * @brief Finds a value that all sensors with raw EMG have.
 * @param info What the base says about them.
 * @param member Which value.
 * @return The value, or 0 when it is not known or not the same: that is how human_msgs says it.
 */
float commonOf(const trigno::BaseInfo & info, double trigno::SensorInfo::*member)
{
  double common = 0.0;
  for (const trigno::SensorInfo & sensor : info.sensors) {
    if (sensor.channels.empty() || sensor.channels.front().kind != trigno::ChannelKind::EMG) {
      continue;
    }
    const double value = sensor.*member;
    if (std::isnan(value) || (common > 0.0 && common != value)) {
      return 0.0F;
    }
    common = value;
  }
  return static_cast<float>(common);
}

}  // namespace

DataPublisher::DataPublisher(
  rclcpp_lifecycle::LifecycleNode & node, const delsys_trignosdk::Params & params)
: node_(node),
  name_(node.get_name()),
  is_together_(params.publish_together),
  starts_(params.sensors.size(), kNever)
{
  const auto topic = [&node](const std::string & name, auto & publisher) {
    using Message = typename std::decay_t<decltype(*publisher)>::ROSMessageType;
    publisher = rclcpp::create_publisher<Message>(node, "~/" + name, rclcpp::QoS(kDepth));
  };
  for (const std::vector<std::string> & names : channelNames(params)) {
    auto & channels = channels_.emplace_back();
    for (const std::string & name : names) {
      human_msgs::msg::Emg & channel = channels.emplace_back();
      channel.name = name;
      channel.muscle = muscleOf(name);
    }
  }
  for (const std::string & name : params.sensors) {
    const auto & sensor = params.sensors_map.at(name);
    human_msgs::msg::InertialSensor & names = sensors_.emplace_back();
    names.name = name;
    names.segment.name = sensor.segment.empty() ? name : sensor.segment;
    names.header.frame_id = sensor.frame.empty() ? name_ + "_" + name : sensor.frame;
    if (!is_together_) {
      topic(name + "/emg", emg_.emplace_back());
    }
    if (!is_together_ && params.publish_inertial) {
      topic(name + "/inertial", inertial_.emplace_back());
    }
  }
  if (is_together_) {
    topic("emg", emg_.emplace_back());
  }
  if (is_together_ && params.publish_inertial) {
    topic("inertial", inertial_.emplace_back());
  }
  info_ = rclcpp::create_publisher<EmgInfo>(
    node, "~/emg_info", rclcpp::QoS(1).reliable().transient_local());
}

void DataPublisher::publish(const trigno::Emg & emg)
{
  const rclcpp::Time stamp = stampOf(emg.time);
  std::vector<EmgArray> messages(emg_.size());
  for (const trigno::EmgChannel & channel : emg.channels) {
    human_msgs::msg::Emg to = channels_.at(channel.sensor).at(channel.channel);
    to.header.stamp = stamp;
    to.sample_rate = static_cast<float>(emg.rate);
    to.voltage.assign(channel.voltage.begin(), channel.voltage.end());
    const bool is_lost = std::all_of(
      channel.voltage.begin(), channel.voltage.end(), [](double v) { return std::isnan(v); });
    to.quality = is_lost ? 0.0F : std::nanf(""); /* nobody says how good the rest is */
    messages.at(topicOf(channel.sensor)).channels.push_back(to);
  }
  for (std::size_t i = 0; i < messages.size(); ++i) {
    if (!messages[i].channels.empty()) {
      messages[i].header.stamp = stamp;
      emg_[i]->publish(messages[i]);
    }
  }
}

void DataPublisher::publish(const trigno::InertialFrame & inertial)
{
  const rclcpp::Time stamp = stampOf(inertial.time);
  std::vector<InertialSensorArray> messages(inertial_.size());
  std::vector<bool> is_new(inertial_.size());
  for (const trigno::InertialSample & sensor : inertial.sensors) {
    human_msgs::msg::InertialSensor to = sensors_.at(sensor.sensor);
    to.header.stamp = stamp;
    to.orientation.w = sensor.orientation[0];
    to.orientation.x = sensor.orientation[1];
    to.orientation.y = sensor.orientation[2];
    to.orientation.z = sensor.orientation[3];
    copy(sensor.angular_velocity, to.angular_velocity);
    copy(sensor.acceleration, to.linear_acceleration);
    copy(sensor.magnetic_field, to.magnetic_field);
    const std::size_t topic = topicOf(sensor.sensor);
    messages.at(topic).sensors.push_back(to);
    is_new.at(topic) = isNewStart(sensor) || is_new.at(topic);
  }
  for (std::size_t i = 0; i < messages.size(); ++i) {
    if (is_new[i]) {
      renew(inertial_[i]);
    }
    if (!messages[i].sensors.empty()) {
      messages[i].header.stamp = stamp;
      inertial_[i]->publish(messages[i]);
    }
  }
}

void DataPublisher::publish(const trigno::BaseInfo & info)
{
  EmgInfo msg;
  msg.header.stamp = node_.now();
  msg.device.name = name_;
  msg.device.manufacturer = "Delsys";
  msg.device.model = "Trigno";
  msg.device.serial_number = info.serial;
  msg.device.firmware_version = info.firmware;
  msg.signal.calibrated = true; /* it is in volts */
  msg.signal.max_range = commonOf(info, &trigno::SensorInfo::emg_range);
  msg.signal.min_range = -msg.signal.max_range;
  msg.signal.high_pass_cutoff = commonOf(info, &trigno::SensorInfo::high_pass);
  msg.signal.low_pass_cutoff = commonOf(info, &trigno::SensorInfo::low_pass);
  msg.electrode_type = EmgInfo::ELECTRODE_SURFACE;
  info_->publish(msg);
}

bool DataPublisher::isNewStart(const trigno::InertialSample & sample)
{
  trigno::Clock::time_point & start = starts_.at(sample.sensor);
  if (sample.start == kNever || sample.start == start) { /* never: it has no values */
    return false;
  }
  return std::exchange(start, sample.start) != kNever;
}

void DataPublisher::renew(rclcpp::Publisher<InertialSensorArray>::SharedPtr & publisher)
{
  const std::string topic = publisher->get_topic_name();
  publisher.reset();
  publisher = rclcpp::create_publisher<InertialSensorArray>(node_, topic, rclcpp::QoS(kDepth));
}

rclcpp::Time DataPublisher::stampOf(trigno::Clock::time_point time) const
{
  /* The library has a clock that never jumps, ROS has another one: take how long ago it was. */
  return node_.now() - rclcpp::Duration(trigno::Clock::now() - time);
}

}  // namespace delsys_trignosdk_client_ros2
