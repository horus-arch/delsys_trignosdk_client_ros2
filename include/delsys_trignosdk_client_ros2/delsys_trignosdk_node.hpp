/**
 * @file delsys_trignosdk_node.hpp
 * @brief The node of the Delsys Trigno sensors.
 */

#pragma once

#include <atomic>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "delsys_trignosdk_client_ros2/data_publisher.hpp"
#include "delsys_trignosdk_client_ros2/delsys_trignosdk_parameters.hpp"
#include <delsys_trignosdk_client/client.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace delsys_trignosdk_client_ros2
{

/**
 * @brief A lifecycle node around the library: configure connects, activate turns the data on,
 * deactivate turns it off, cleanup disconnects.
 *
 * Threads: ROS calls the steps, the services and the timer one after the other. The library calls
 * back on a thread of its own, which publishes the data. A calibration, or the pairing of a sensor,
 * waits on a third one, so that the node goes on meanwhile.
 */
class DelsysTrignosdkNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Makes the node, its parameters and its services. It does not look for the base yet.
   * @param options Options of the node.
   */
  explicit DelsysTrignosdkNode(const rclcpp::NodeOptions & options);

  /** @brief Disconnects. */
  ~DelsysTrignosdkNode() override;

  DelsysTrignosdkNode(const DelsysTrignosdkNode &) = delete;
  DelsysTrignosdkNode & operator=(const DelsysTrignosdkNode &) = delete;
  DelsysTrignosdkNode(DelsysTrignosdkNode &&) = delete;
  DelsysTrignosdkNode & operator=(DelsysTrignosdkNode &&) = delete;

  /**
   * @brief Reads the parameters, connects to the base, gives the sensors their mode and starts to
   * measure.
   * @return FAILURE when something is missing: the log says what. It can be tried again.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Turns the data on.
   * @return ERROR when the base is gone: then on_error() disconnects.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Turns the data off. The sensors go on measuring, so their orientation stays right.
   * @return ERROR when the base is gone: then on_error() disconnects.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops the data and disconnects. */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops the data and disconnects, whatever the state is. */
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  /** @brief Disconnects after an error: then the node can be configured again. */
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  using Trigger = std_srvs::srv::Trigger;

  /**
   * @brief Refuses a change of a parameter while the node is connected: it would do nothing.
   * @param changes The parameters that somebody wants to change.
   * @return Yes, or no and what to do first.
   */
  [[nodiscard]] rcl_interfaces::msg::SetParametersResult allowChange(
    const std::vector<rclcpp::Parameter> & changes);

  /** @brief Warns about names in the parameter file that the node does not have. */
  void findUnknownParameters();

  /** @brief Ends all that runs, and disconnects. */
  void close();

  /**
   * @brief Reads what a new connection says about the base, publishes it and writes it to the log.
   * @return What this node cannot publish, or nothing.
   */
  std::string readBase();

  /**
   * @brief The service ~/calibrate_imu. It answers when the measurement is done.
   * @param request_id Who asks.
   */
  void calibrate(const std::shared_ptr<rmw_request_id_t> & request_id);

  /**
   * @brief The service ~/pair. It answers when a sensor is paired, or nobody has done it in time.
   * @param request_id Who asks.
   */
  void pair(const std::shared_ptr<rmw_request_id_t> & request_id);

  /**
   * @brief Pairs the first sensor of `sensors` that the base does not have.
   * @param params The parameters.
   * @return If it worked, and a text for a person.
   */
  Trigger::Response pairFirst(const delsys_trignosdk::Params & params);

  /**
   * @brief Checks if a calibration or a pairing runs.
   * @return True while it runs.
   */
  [[nodiscard]] bool isBusy() const;

  /** @brief Publishes how well the sensors work, and leaves active when what must work is lost. */
  void report();

  /**
   * @brief Writes into the log when a warning begins or ends, and when the data is back.
   * @param report How the sensors work now.
   * @param info What the base says.
   */
  void logChange(
    const delsys_trignosdk_client::Report & report, const delsys_trignosdk_client::BaseInfo & info);

  /**
   * @brief Connects to a lost base again, `reconnect_attempts` times. Each attempt runs in a thread:
   * call this at each report(), until the base is connected.
   * @return False after the last attempt: it stays lost.
   */
  bool connectAgain();

  /* -- Parameters ------------------------------ */
  std::shared_ptr<delsys_trignosdk::ParamListener>
    listener_;                      /**< the parameters, as they are now */
  delsys_trignosdk::Params params_; /**< as the last configure has read them */
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    change_handle_; /**< asks allowChange() */

  /* -- ROS ------------------------------------- */
  std::unique_ptr<DataPublisher> publisher_; /**< the data, from configure to cleanup */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr report_timer_; /**< calls report() while active */
  rclcpp::Service<Trigger>::SharedPtr calibrate_service_;
  rclcpp::Service<Trigger>::SharedPtr pair_service_;
  rclcpp::PreShutdownCallbackHandle shutdown_handle_;

  /* -- Sensors --------------------------------- */
  std::future<void> task_;             /**< the thread of calibrate() and pair() */
  std::atomic<bool> has_error_{false}; /**< onError() has told one, and it lasts */
  std::string warning_;                /**< the last one in the log, while it lasts */
  int attempts_{0};                    /**< to connect again, since the base was lost */
  std::future<delsys_trignosdk_client::Error> attempt_; /**< the one that runs, or its result */
  delsys_trignosdk_client::Client client_; /**< the last member: its thread uses the others */
};

}  // namespace delsys_trignosdk_client_ros2
