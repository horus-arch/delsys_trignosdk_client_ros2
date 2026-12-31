/**
 * @file settings.hpp
 * @brief From the parameters of the node to the settings of the library.
 */

#pragma once

#include <string>
#include <vector>

#include "delsys_trignosdk_client_ros2/delsys_trignosdk_parameters.hpp"
#include <delsys_trignosdk_client/types.hpp>

namespace delsys_trignosdk_client_ros2
{

/**
 * @brief Writes the parameters into the settings of the library, which have the same names. It
 * checks nothing: the library does that when it connects.
 * @param params The parameters.
 * @return The settings.
 */
[[nodiscard]] delsys_trignosdk_client::Settings settingsOf(const delsys_trignosdk::Params & params);

/**
 * @brief Finds the name of each EMG channel.
 * @param params The parameters.
 * @return For each sensor one name for each entry of its `muscles`. An empty one gets the name of
 * the sensor, with _1, _2 and so on when the sensor has several channels.
 */
[[nodiscard]] std::vector<std::vector<std::string>> channelNames(
  const delsys_trignosdk::Params & params);

/**
 * @brief Checks if the node can publish what the sensors measure in their modes.
 * @param params The parameters.
 * @param info What the base says about the sensors.
 * @return What is wrong, for a person, or nothing.
 */
[[nodiscard]] std::string problemOf(
  const delsys_trignosdk::Params & params, const delsys_trignosdk_client::BaseInfo & info);

}  // namespace delsys_trignosdk_client_ros2
