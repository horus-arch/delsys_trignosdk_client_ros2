/**
 * @file diagnostics_test.cpp
 * @brief What a person reads on /diagnostics.
 */

#include "delsys_trignosdk_client_ros2/diagnostics.hpp"

#include <gtest/gtest.h>

#include <map>
#include <string>

namespace delsys_trignosdk_client_ros2
{
namespace
{

namespace trigno = delsys_trignosdk_client;
using diagnostic_msgs::msg::DiagnosticStatus;

TEST(DiagnosticsTest, SaysHowEachSensorIs)
{
  trigno::Report report;
  report.health = trigno::Health::GOOD;
  report.message = "74 radio frames per second.";
  report.rate = 74.07;
  trigno::SensorReport & thigh = report.sensors.emplace_back();
  thigh.name = "thigh";
  thigh.number = 5;
  thigh.is_connected = true;
  thigh.received = 3;
  thigh.rate = 59.0;
  trigno::BaseInfo info;
  info.frame_interval = 0.0135;
  info.emg_rate = 1259.26;
  trigno::SensorInfo & sensor = info.sensors.emplace_back();
  sensor.is_on = true;
  sensor.type = "Trigno Avanti";
  sensor.mode = 64;
  trigno::Calibration calibration;
  calibration.is_done = true;
  calibration.offset = {0.01, -0.02, 0.0};

  const DiagnosticStatus status = statusOf(report, info, {calibration}, delsys_trignosdk::Params());
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    status.message,
    "74 radio frames per second. Less than 80 % of the data arrives, the calibration may be wrong: "
    "thigh.");
  EXPECT_EQ(
    "74 radio frames per second. " + warningOf(report, info, delsys_trignosdk::Params()),
    status.message);
  std::map<std::string, std::string> values;
  for (const auto & pair : status.values) {
    values[pair.key] = pair.value;
  }
  EXPECT_EQ(values.size(), status.values.size()) << "each name is there once";
  EXPECT_EQ(values["radio frames per second"], "74.1");
  EXPECT_EQ(values["EMG [Hz]"], "1259.3");
  EXPECT_EQ(values["answer of the base [ms]"], "not known");
  EXPECT_EQ(values["thigh: place in the base"], "5");
  EXPECT_EQ(values["thigh: state"], "sends");
  EXPECT_EQ(values["thigh: type"], "Trigno Avanti");
  EXPECT_EQ(values["thigh: mode"], "64");
  EXPECT_EQ(values["thigh: radio frames"], "3");
  EXPECT_EQ(values["thigh: radio frames per second"], "59.0");
  EXPECT_EQ(values["thigh: calibration of the gyroscope"], "0.57 -1.15 0.00 deg/s");
}

TEST(DiagnosticsTest, TheLevelIsThatOfTheLibrary)
{
  trigno::Report report;
  EXPECT_EQ(statusOf(report, {}, {}, delsys_trignosdk::Params()).level, DiagnosticStatus::ERROR);
  report.health = trigno::Health::GOOD;
  EXPECT_EQ(statusOf(report, {}, {}, delsys_trignosdk::Params()).level, DiagnosticStatus::OK);
  EXPECT_EQ(textOf(trigno::Calibration{}), "not calibrated");
}

TEST(DiagnosticsTest, TheWarningsOfTheLibraryComeFirst)
{
  trigno::Report report;
  const delsys_trignosdk::Params params;
  trigno::BaseInfo info;
  EXPECT_EQ(warningOf(report, info, params), "");
  report.warning = "Not calibrated: thigh.";
  EXPECT_EQ(warningOf(report, info, params), "Not calibrated: thigh.");
  info.frame_interval = 0.0135;
  trigno::SensorReport & thigh = report.sensors.emplace_back();
  thigh.name = "thigh";
  thigh.is_connected = true;
  EXPECT_EQ(warningOf(report, info, params), "Not calibrated: thigh.") << "no rate is known yet";
  thigh.rate = 20.0;
  EXPECT_EQ(warningOf(report, info, params).rfind("Not calibrated: thigh. Less than", 0), 0U);
}

}  // namespace
}  // namespace delsys_trignosdk_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
