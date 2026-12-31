/**
 * @file settings_test.cpp
 * @brief Each parameter must reach its setting of the library, and have the same default.
 */

#include "delsys_trignosdk_client_ros2/settings.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace delsys_trignosdk_client_ros2
{
namespace
{

namespace trigno = delsys_trignosdk_client;
using Values =
  std::map<std::string, std::string>; /**< the text of each setting, by its parameter */

/** @brief Writes the settings of the library into a list, each with the name of its parameter. */
class Lister
{
public:
  /**
   * @brief Lists the settings.
   * @param s The settings.
   */
  explicit Lister(const trigno::Settings & s)
  {
    add("thigh.number", s.sensors.at(0).number);
    add("thigh.mode", s.sensors.at(0).mode);
    add("address", s.address);
    add("connect_timeout", s.connect_timeout.count());
    add("lost_timeout", s.lost_timeout.count());
    add("critical", s.critical.at(0));
    add("backwards_compatibility", s.backwards_compatibility);
    add("upsampling", s.upsampling);
    add("time_source", static_cast<int>(s.time_source));
    add("publish_inertial", s.inertial);
    add("filter", static_cast<int>(s.filter));
    add("magnetometer", s.magnetometer);
    add("calibration_duration", s.calibration_duration.count());
  }

  Values values; /**< the list */

private:
  /**
   * @brief Adds one setting.
   * @param name Its name.
   * @param value Its value.
   */
  template <typename Value>
  void add(const std::string & name, const Value & value)
  {
    std::ostringstream text;
    text << value;
    values[name] = text.str();
  }
};

/**
 * @brief Reads the settings of a node with one sensor.
 * @param changes Parameters with another value than their default.
 * @param all Gets all parameters of the node, when it is wanted.
 * @return The settings for the library, as a list.
 */
Values valuesWith(
  std::vector<rclcpp::Parameter> changes, std::vector<rclcpp::Parameter> * all = nullptr)
{
  changes.emplace_back("sensors", std::vector<std::string>{"thigh"});
  const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "settings", rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
  const std::vector<std::string> before = node->list_parameters({}, 0).names;
  const delsys_trignosdk::ParamListener listener(node);
  if (all != nullptr) {
    for (const std::string & name : node->list_parameters({}, 0).names) {
      if (std::find(before.begin(), before.end(), name) == before.end()) {
        all->push_back(node->get_parameter(name));
      }
    }
  }
  return Lister(settingsOf(listener.get_params())).values;
}

/**
 * @brief Finds another value that a parameter can have.
 * @param parameter The parameter with its default.
 * @return The parameter with another value.
 */
rclcpp::Parameter changed(const rclcpp::Parameter & parameter)
{
  const std::string & name = parameter.get_name();
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL:
      return {name, !parameter.as_bool()};
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return {name, parameter.as_int() + 3};
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return {name, 0.5 * parameter.as_double() + 0.25};
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      return {name, std::vector<std::string>{"none"}};
    default:
      break;
  }
  const std::map<std::string, std::string> choices{{"filter", "none"}, {"time_source", "arrival"}};
  const auto choice = choices.find(name);
  return {name, choice == choices.end() ? "something" : choice->second};
}

TEST(SettingsTest, TheDefaultsAreThoseOfTheLibrary)
{
  trigno::Settings settings;
  settings.sensors.emplace_back().name = "thigh";
  EXPECT_EQ(valuesWith({}), Lister(settings).values);
}

TEST(SettingsTest, EachParameterChangesOnlyItsSetting)
{
  /* These are only for the node. */
  const std::vector<std::string> of_the_node{
    "sensors",
    "thigh.muscles",
    "thigh.segment",
    "thigh.frame",
    "publish_together",
    "reconnect_attempts",
    "calibrate_imu_at_connect",
    "diagnostics_period",
    "low_data"};
  std::vector<rclcpp::Parameter> all;
  const Values defaults = valuesWith({}, &all);
  EXPECT_EQ(all.size(), defaults.size() + of_the_node.size());
  for (const rclcpp::Parameter & parameter : all) {
    const std::string & name = parameter.get_name();
    if (std::find(of_the_node.begin(), of_the_node.end(), name) != of_the_node.end()) {
      continue;
    }
    const Values values = valuesWith({changed(parameter)});
    std::vector<std::string> different;
    for (const auto & [key, value] : values) {
      if (defaults.at(key) != value) {
        different.push_back(key);
      }
    }
    EXPECT_EQ(different, std::vector<std::string>{name});
  }
}

/* -- What the node checks itself --------------------------------------------------------------- */

/**
 * @brief Reads the parameters of a node with two sensors.
 * @param changes Parameters with another value than their default.
 * @return The parameters.
 */
delsys_trignosdk::Params paramsWith(std::vector<rclcpp::Parameter> changes)
{
  changes.emplace_back("sensors", std::vector<std::string>{"thigh", "shank"});
  const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "settings", rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
  return delsys_trignosdk::ParamListener(node).get_params();
}

TEST(SettingsTest, EachFilterHasItsWord)
{
  const auto filterOf = [](const std::string & word) {
    return settingsOf(paramsWith({{"filter", word}})).filter;
  };
  EXPECT_EQ(filterOf("vqf"), trigno::Filter::VQF);
  EXPECT_EQ(filterOf("complementary"), trigno::Filter::COMPLEMENTARY);
  EXPECT_EQ(filterOf("device"), trigno::Filter::DEVICE);
  EXPECT_EQ(filterOf("none"), trigno::Filter::NONE);
}

/**
 * @brief Writes what the base says about two sensors.
 * @param first What the channels of the first one measure.
 * @param second The same of the second one; empty: it is off.
 * @return The base.
 */
trigno::BaseInfo baseWith(
  const std::vector<trigno::ChannelKind> & first, const std::vector<trigno::ChannelKind> & second)
{
  trigno::BaseInfo info;
  for (const auto * const kinds : {&first, &second}) {
    trigno::SensorInfo & sensor = info.sensors.emplace_back();
    sensor.name = info.sensors.size() == 1 ? "thigh" : "shank";
    sensor.mode = 40;
    sensor.is_on = !kinds->empty();
    for (const trigno::ChannelKind kind : *kinds) {
      sensor.channels.emplace_back().kind = kind;
    }
  }
  return info;
}

TEST(SettingsTest, EachChannelHasAName)
{
  using Names = std::vector<std::string>;
  const auto params = paramsWith({{"shank.muscles", Names{"right_soleus", "", "x"}}});
  const std::vector<Names> names = channelNames(params);
  ASSERT_EQ(names.size(), 2U);
  EXPECT_EQ(names[0], Names{"thigh"});
  EXPECT_EQ(names[1], (Names{"right_soleus", "shank_2", "x"}));
}

TEST(SettingsTest, TheNodeRefusesWhatItCannotPublish)
{
  using trigno::ChannelKind;
  const std::vector<ChannelKind> avanti{ChannelKind::EMG, ChannelKind::ACCELERATION};
  const std::vector<ChannelKind> duo{ChannelKind::EMG, ChannelKind::EMG};
  const auto params = paramsWith({});
  EXPECT_EQ(problemOf(params, baseWith(avanti, avanti)), "");
  EXPECT_EQ(problemOf(params, baseWith(avanti, {})), "") << "it is off, and may be";
  EXPECT_EQ(problemOf(params, baseWith(avanti, {ChannelKind::ANGULAR_VELOCITY})), "");
  EXPECT_EQ(
    problemOf(params, baseWith(avanti, {ChannelKind::EMG_RMS})),
    "shank in mode 40 gives only the RMS of the EMG, not the raw EMG. Choose another mode.");
  EXPECT_EQ(
    problemOf(params, baseWith({ChannelKind::LOAD}, avanti)),
    "thigh in mode 40 gives nothing that this node publishes.");
  EXPECT_EQ(
    problemOf(params, baseWith(duo, avanti)),
    "thigh in mode 40 has 2 EMG channels, and its `muscles` has 1. Write one for each channel.");

  const auto twice = paramsWith({{"shank.muscles", std::vector<std::string>{"thigh"}}});
  EXPECT_EQ(problemOf(twice, baseWith(avanti, avanti)), "Two EMG channels have the name thigh.");
  const auto only_emg = paramsWith({{"publish_inertial", false}});
  EXPECT_NE(problemOf(only_emg, baseWith(avanti, {ChannelKind::ANGULAR_VELOCITY})), "");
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
