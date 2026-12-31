/**
 * @file delsys_trignosdk_node.cpp
 * @brief The node of the Delsys Trigno sensors.
 */

#include "delsys_trignosdk_client_ros2/delsys_trignosdk_node.hpp"

#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include "delsys_trignosdk_client_ros2/diagnostics.hpp"
#include "delsys_trignosdk_client_ros2/settings.hpp"
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace delsys_trignosdk_client_ros2
{

namespace trigno = delsys_trignosdk_client;
using lifecycle_msgs::msg::State;

namespace
{

constexpr std::chrono::seconds kPairing{30}; /**< longest wait for the person who pairs a sensor */

/**
 * @brief Checks if a thread still works.
 * @param result What it will give. Empty: there is no thread.
 * @param wait How long to wait for its end.
 * @return True when it works.
 */
template <typename Result>
bool isRunning(const std::future<Result> & result, std::chrono::milliseconds wait)
{
  return result.valid() && result.wait_for(wait) != std::future_status::ready;
}

}  // namespace

DelsysTrignosdkNode::DelsysTrignosdkNode(const rclcpp::NodeOptions & options)
: LifecycleNode("delsys_trignosdk", options),
  listener_(std::make_shared<delsys_trignosdk::ParamListener>(
    get_node_parameters_interface(), get_logger())),
  diagnostics_(rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    *this, "/diagnostics", rclcpp::QoS(10)))
{
  change_handle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changes) { return allowChange(changes); });

  calibrate_service_ = create_service<Trigger>(
    "~/calibrate_imu",
    [this](
      const std::shared_ptr<rclcpp::Service<Trigger>> & /*service*/,
      const std::shared_ptr<rmw_request_id_t> & request_id,
      const std::shared_ptr<Trigger::Request> & /*request*/) { calibrate(request_id); });
  pair_service_ = create_service<Trigger>(
    "~/pair", [this](
                const std::shared_ptr<rclcpp::Service<Trigger>> & /*service*/,
                const std::shared_ptr<rmw_request_id_t> & request_id,
                const std::shared_ptr<Trigger::Request> & /*request*/) { pair(request_id); });

  client_.onEmg([this](const trigno::Emg & emg) { publisher_->publish(emg); });
  client_.onInertial([this](const trigno::InertialFrame & data) { publisher_->publish(data); });
  client_.onError([this](const trigno::Error & error) {
    RCLCPP_ERROR(get_logger(), "%s", error.message.c_str());
    has_error_ = true;
  });
  client_.onWarning(
    [this](const std::string & warning) { RCLCPP_WARN(get_logger(), "%s", warning.c_str()); });

  /* Ctrl-C ends the step configure, which can take long. */
  shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() { client_.disconnect(); });
}

DelsysTrignosdkNode::~DelsysTrignosdkNode()
{
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
  close();
}

/* -- The steps of the lifecycle ---------------------------------------------------------------- */

DelsysTrignosdkNode::CallbackReturn DelsysTrignosdkNode::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  if (isBusy()) {
    RCLCPP_ERROR(get_logger(), "A sensor is being paired: wait for the answer of ~/pair.");
    return CallbackReturn::FAILURE;
  }
  listener_->refresh_dynamic_parameters(); /* a name that is new in `sensors` gets its block */
  params_ = listener_->get_params();
  findUnknownParameters();

  publisher_ = std::make_unique<DataPublisher>(*this, params_); /* throws for a wrong name */
  std::string problem = client_.connect(settingsOf(params_)).message;
  if (problem.empty()) {
    problem = readBase();
  }
  if (!problem.empty()) {
    RCLCPP_ERROR(get_logger(), "%s", problem.c_str());
    close();
    return CallbackReturn::FAILURE;
  }

  if (params_.calibrate_imu_at_connect) {
    if (const trigno::Error error = client_.calibrate(); error) {
      RCLCPP_WARN(get_logger(), "%s", error.message.c_str());
    }
  }
  return CallbackReturn::SUCCESS;
}

DelsysTrignosdkNode::CallbackReturn DelsysTrignosdkNode::on_activate(
  const rclcpp_lifecycle::State & /*state*/)
{
  if (client_.startStreaming()) {
    return CallbackReturn::ERROR; /* the base is gone, and the log says so already */
  }
  report_timer_ = create_wall_timer(
    std::chrono::duration<double>(params_.diagnostics_period), [this]() { report(); });
  return CallbackReturn::SUCCESS;
}

DelsysTrignosdkNode::CallbackReturn DelsysTrignosdkNode::on_deactivate(
  const rclcpp_lifecycle::State & /*state*/)
{
  report_timer_.reset();
  if (client_.stopStreaming()) {
    return CallbackReturn::ERROR; /* the base is gone, and the log says so already */
  }
  return CallbackReturn::SUCCESS;
}

DelsysTrignosdkNode::CallbackReturn DelsysTrignosdkNode::on_cleanup(
  const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

DelsysTrignosdkNode::CallbackReturn DelsysTrignosdkNode::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

DelsysTrignosdkNode::CallbackReturn DelsysTrignosdkNode::on_error(
  const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

void DelsysTrignosdkNode::close()
{
  report_timer_.reset();
  client_.disconnect(); /* first: its thread uses the publisher, and it ends a calibration */
  while (isRunning(attempt_, std::chrono::milliseconds(100))) {
    client_.disconnect(); /* the attempt can have begun after the last one */
  }
  attempt_ = {};
  attempts_ = 0;
  client_.disconnect();
  has_error_ = false;
  warning_.clear();
  if (task_.valid()) {
    task_.wait();
  }
  publisher_.reset();
}

std::string DelsysTrignosdkNode::readBase()
{
  const trigno::BaseInfo info = client_.info();
  if (std::string problem = problemOf(params_, info); !problem.empty()) {
    return problem;
  }
  publisher_->publish(info);
  RCLCPP_INFO(
    get_logger(), "Trigno base %s. EMG at %.0f Hz, inertial data at %.0f Hz.", info.serial.c_str(),
    info.emg_rate, info.inertial_rate);
  for (const trigno::SensorInfo & sensor : info.sensors) {
    if (sensor.is_on) {
      RCLCPP_INFO(
        get_logger(), "%s: %s, serial number %s, mode %d.", sensor.name.c_str(),
        sensor.type.c_str(), sensor.serial.c_str(), sensor.mode);
    }
  }
  return "";
}

/* -- Parameters -------------------------------------------------------------------------------- */

rcl_interfaces::msg::SetParametersResult DelsysTrignosdkNode::allowChange(
  const std::vector<rclcpp::Parameter> & changes)
{
  rcl_interfaces::msg::SetParametersResult result;
  const auto state = get_current_state().id();
  result.successful =
    state != State::PRIMARY_STATE_INACTIVE && state != State::PRIMARY_STATE_ACTIVE;
  if (!result.successful && !changes.empty()) {
    result.reason = "Only the step configure reads '" + changes.front().get_name() +
                    "': do the step cleanup first, change it, then configure again.";
  }
  return result;
}

void DelsysTrignosdkNode::findUnknownParameters()
{
  for (const auto & [name, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(name)) {
      RCLCPP_WARN(
        get_logger(), "The parameter '%s' does nothing: its name is wrong, or not in `sensors`.",
        name.c_str());
    }
  }
}

/* -- The services ------------------------------------------------------------------------------ */

bool DelsysTrignosdkNode::isBusy() const
{
  return isRunning(task_, std::chrono::milliseconds(0));
}

void DelsysTrignosdkNode::calibrate(const std::shared_ptr<rmw_request_id_t> & request_id)
{
  if (isBusy()) {
    Trigger::Response response;
    response.message = "Not now: a calibration or a pairing runs.";
    calibrate_service_->send_response(*request_id, response);
    return;
  }
  task_ = std::async(std::launch::async, [this, request_id]() {
    const trigno::Error error = client_.calibrate();
    Trigger::Response response;
    response.success = !error;
    response.message = error.message;
    if (!error) {
      const std::vector<trigno::Calibration> all = client_.calibration();
      for (std::size_t i = 0; i < all.size(); ++i) {
        response.message += (i == 0 ? "" : ", ") + params_.sensors[i] + " " + textOf(all[i]);
      }
    }
    calibrate_service_->send_response(*request_id, response);
  });
}

void DelsysTrignosdkNode::pair(const std::shared_ptr<rmw_request_id_t> & request_id)
{
  Trigger::Response response;
  if (get_current_state().id() != State::PRIMARY_STATE_UNCONFIGURED) {
    response.message = "Not while the node is connected: do the step cleanup first.";
  } else if (isBusy()) {
    response.message = "Not now: a pairing runs.";
  }
  if (!response.message.empty()) {
    pair_service_->send_response(*request_id, response);
    return;
  }
  listener_->refresh_dynamic_parameters();
  task_ = std::async(std::launch::async, [this, request_id, params = listener_->get_params()]() {
    Trigger::Response result = pairFirst(params);
    pair_service_->send_response(*request_id, result);
  });
}

DelsysTrignosdkNode::Trigger::Response DelsysTrignosdkNode::pairFirst(
  const delsys_trignosdk::Params & params)
{
  RCLCPP_INFO(
    get_logger(),
    "Pairing the first sensor of the list that the base does not have. Hold its button for 3 s, or "
    "touch the magnet with an Avanti. There are %d s for it.",
    static_cast<int>(kPairing.count()));
  Trigger::Response response;
  const trigno::Settings settings = settingsOf(params);
  for (const trigno::SensorSettings & sensor : settings.sensors) {
    const trigno::Error error = client_.pairSensor(settings, sensor.number, kPairing);
    if (error.code == trigno::ErrorCode::PLACE_TAKEN) {
      continue; /* the base has this one */
    }
    response.success = !error;
    response.message = error ? error.message : sensor.name + " is paired.";
    return response;
  }
  response.message = "The base has all sensors of the list already. This service replaces none.";
  return response;
}

/* -- /diagnostics ------------------------------------------------------------------------------ */

void DelsysTrignosdkNode::report()
{
  const trigno::Report report = client_.report();
  const trigno::BaseInfo info = client_.info();
  logChange(report, info);
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(statusOf(report, info, client_.calibration(), params_));
  msg.status.front().name = get_fully_qualified_name();
  msg.status.front().hardware_id = "Trigno base " + info.serial;
  diagnostics_->publish(msg);

  const bool is_critical = params_.critical != std::vector<std::string>{"none"};
  const bool is_lost = attempt_.valid() || report.health == trigno::Health::ERROR;
  if (is_lost && (is_critical || !connectAgain())) {
    client_.disconnect();
    deactivate(); /* without a connection it ends with an error: then on_error(), unconfigured */
  }
}

void DelsysTrignosdkNode::logChange(const trigno::Report & report, const trigno::BaseInfo & info)
{
  if (report.health == trigno::Health::ERROR) {
    return; /* onError() has written it already */
  }
  if (has_error_.exchange(false)) {
    RCLCPP_INFO(get_logger(), "The data is back.");
  }
  const std::string warning = warningOf(report, info, params_);
  if (warning.empty() && !warning_.empty()) {
    RCLCPP_INFO(get_logger(), "The warning is over.");
  } else if (warning != warning_) {
    RCLCPP_WARN(get_logger(), "%s", warning.c_str());
  }
  warning_ = warning;
}

bool DelsysTrignosdkNode::connectAgain()
{
  if (isRunning(attempt_, std::chrono::milliseconds(0))) {
    return true;
  }
  if (attempt_.valid()) {
    std::string problem = attempt_.get().message;
    problem = problem.empty() ? readBase() : problem;
    problem = problem.empty() ? client_.startStreaming().message : problem;
    if (problem.empty()) {
      attempts_ = 0;
      RCLCPP_WARN(get_logger(), "Connected again, but not calibrated: call ~/calibrate_imu again.");
      return true;
    }
    RCLCPP_WARN(
      get_logger(), "Attempt %d of %d to connect again: %s", attempts_,
      static_cast<int>(params_.reconnect_attempts), problem.c_str());
  }
  if (attempts_ >= params_.reconnect_attempts) {
    return false;
  }
  ++attempts_;
  attempt_ = std::async(std::launch::async, [this, settings = settingsOf(params_)]() {
    client_.disconnect(); /* it can be silent, and still connected */
    return client_.connect(settings);
  });
  return true;
}

}  // namespace delsys_trignosdk_client_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(delsys_trignosdk_client_ros2::DelsysTrignosdkNode)
