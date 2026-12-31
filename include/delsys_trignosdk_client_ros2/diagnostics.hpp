/**
 * @file diagnostics.hpp
 * @brief Writes how well the sensors work, for a person and for /diagnostics.
 */

#pragma once

#include <string>
#include <vector>

#include "delsys_trignosdk_client_ros2/delsys_trignosdk_parameters.hpp"
#include <delsys_trignosdk_client/types.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace delsys_trignosdk_client_ros2
{

/**
 * @brief Writes the report of the library as a status of ROS, with the warnings of the node.
 * @param report The report.
 * @param info What the base says about the sensors, in the same order.
 * @param calibration The offset of each gyroscope, in the same order.
 * @param params The parameters: low_data.
 * @return The status; its name and its hardware_id are for the node.
 */
[[nodiscard]] diagnostic_msgs::msg::DiagnosticStatus statusOf(
  const delsys_trignosdk_client::Report & report, const delsys_trignosdk_client::BaseInfo & info,
  const std::vector<delsys_trignosdk_client::Calibration> & calibration,
  const delsys_trignosdk::Params & params);

/**
 * @brief Writes what a person should look at.
 * @param report The report.
 * @param info What the base says: the time between two radio frames.
 * @param params The parameters: low_data.
 * @return The warnings of the library and of the node, or nothing.
 */
[[nodiscard]] std::string warningOf(
  const delsys_trignosdk_client::Report & report, const delsys_trignosdk_client::BaseInfo & info,
  const delsys_trignosdk::Params & params);

/**
 * @brief Writes the offset of one gyroscope.
 * @param calibration The offset.
 * @return As "0.52 -0.31 0.10 deg/s", or "not calibrated".
 */
[[nodiscard]] std::string textOf(const delsys_trignosdk_client::Calibration & calibration);

}  // namespace delsys_trignosdk_client_ros2
