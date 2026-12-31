/**
 * @file diagnostics.cpp
 * @brief Writes how well the sensors work, for a person and for /diagnostics.
 */

#include "delsys_trignosdk_client_ros2/diagnostics.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <sstream>

#include <diagnostic_msgs/msg/key_value.hpp>

namespace delsys_trignosdk_client_ros2
{

namespace trigno = delsys_trignosdk_client;
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

constexpr double kDegrees = 180.0 / M_PI; /**< in one rad */

/**
 * @brief Finds the level of the status.
 * @param health How well it works.
 * @return OK, WARN or ERROR.
 */
std::uint8_t levelOf(trigno::Health health)
{
  if (health == trigno::Health::GOOD) {
    return DiagnosticStatus::OK;
  }
  return health == trigno::Health::WARNING ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
}

/**
 * @brief Writes a number.
 * @param value The number.
 * @param decimals How many decimals.
 * @return The number, or "not known" for NaN.
 */
std::string numberOf(double value, int decimals)
{
  if (std::isnan(value)) {
    return "not known";
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(decimals) << value;
  return text.str();
}

/**
 * @brief Finds the sensors with something in common.
 * @param report The report.
 * @param is_one Decides for one sensor.
 * @return Their names, with commas between them.
 */
template <typename Condition>
std::string namesOf(const trigno::Report & report, Condition is_one)
{
  std::string names;
  for (const trigno::SensorReport & sensor : report.sensors) {
    if (is_one(sensor)) {
      names += (names.empty() ? "" : ", ") + sensor.name;
    }
  }
  return names;
}

/**
 * @brief Finds the sensors with too little data.
 * @param report The report.
 * @param info What the base says: the time between two radio frames.
 * @param params The parameters: low_data.
 * @return A sentence, or nothing.
 */
std::string lowData(
  const trigno::Report & report, const trigno::BaseInfo & info,
  const delsys_trignosdk::Params & params)
{
  const std::string names = namesOf(report, [&](const trigno::SensorReport & sensor) {
    return sensor.is_connected && sensor.rate < params.low_data / info.frame_interval;
  });
  return names.empty() ? ""
                       : " Less than " + numberOf(100.0 * params.low_data, 0) +
                           " % of the data arrives, the calibration may be wrong: " + names + ".";
}

}  // namespace

std::string warningOf(
  const trigno::Report & report, const trigno::BaseInfo & info,
  const delsys_trignosdk::Params & params)
{
  const std::string text = report.warning + lowData(report, info, params);
  return text.substr(std::min(text.find_first_not_of(' '), text.size()));
}

DiagnosticStatus statusOf(
  const trigno::Report & report, const trigno::BaseInfo & info,
  const std::vector<trigno::Calibration> & calibration, const delsys_trignosdk::Params & params)
{
  DiagnosticStatus status;
  status.level = levelOf(report.health);
  status.message = report.message;
  if (const std::string low = lowData(report, info, params); !low.empty()) {
    status.level = std::max(status.level, DiagnosticStatus::WARN);
    status.message += low;
  }
  const auto add = [&status](const std::string & key, const std::string & value) {
    auto & pair = status.values.emplace_back();
    pair.key = key;
    pair.value = value;
  };
  add("radio frames per second", numberOf(report.rate, 1));
  add("EMG [Hz]", numberOf(info.emg_rate, 1));
  add("inertial data [Hz]", numberOf(info.inertial_rate, 1));
  add("answer of the base [ms]", numberOf(1000.0 * info.answer_time, 1));
  add("Trigno Control Utility", info.version);
  add("errors while publishing", std::to_string(report.callback_errors));
  if (!report.callback_error.empty()) {
    add("last error while publishing", report.callback_error);
  }

  for (std::size_t i = 0; i < report.sensors.size(); ++i) {
    const trigno::SensorReport & sensor = report.sensors[i];
    const std::string name = sensor.name + ": ";
    add(name + "place in the base", std::to_string(sensor.number));
    add(name + "state", sensor.is_connected ? "sends" : "silent");
    add(name + "radio frames per second", numberOf(sensor.rate, 1));
    if (i < info.sensors.size() && info.sensors[i].is_on) {
      add(name + "type", info.sensors[i].type);
      add(name + "serial number", info.sensors[i].serial);
      add(name + "mode", std::to_string(info.sensors[i].mode));
    }
    add(name + "last data [s ago]", numberOf(sensor.age, 2));
    add(name + "radio frames", std::to_string(sensor.received));
    if (i < calibration.size()) {
      add(name + "calibration of the gyroscope", textOf(calibration[i]));
    }
  }
  return status;
}

std::string textOf(const trigno::Calibration & calibration)
{
  if (!calibration.is_done) {
    return "not calibrated";
  }
  std::string text;
  for (const double offset : calibration.offset) {
    text += numberOf(offset * kDegrees, 2) + " ";
  }
  return text + "deg/s";
}

}  // namespace delsys_trignosdk_client_ros2
