/**
 * @file small_base.hpp
 * @brief What the node test connects to: it answers from a table, and sends a few numbers.
 */

#pragma once

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <thread>
#include <vector>

namespace delsys_trignosdk_client_ros2::test
{

/** @brief A base with one Avanti sensor in mode 64, at place 1. A person pairs one to place 2. */
class SmallBase
{
public:
  SmallBase()
  {
    const std::array<std::uint16_t, 3> ports{50040, 50043, 50044}; /* the node knows only these */
    for (std::size_t i = 0; i < ports.size(); ++i) {
      sockaddr_in own{};
      own.sin_family = AF_INET;
      own.sin_port = htons(ports[i]);
      ::inet_pton(AF_INET, address().c_str(), &own.sin_addr);
      const int yes = 1;
      listeners_[i] = ::socket(AF_INET, SOCK_STREAM, 0);
      ::setsockopt(listeners_[i], SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
      EXPECT_EQ(::bind(listeners_[i], reinterpret_cast<sockaddr *>(&own), sizeof(own)), 0);
      EXPECT_EQ(::listen(listeners_[i], 1), 0);
    }
    thread_ = std::thread([this] { run(); });
  }

  ~SmallBase()
  {
    is_ending_ = true;
    thread_.join();
    for (const int socket : listeners_) {
      ::close(socket);
    }
  }

  SmallBase(const SmallBase &) = delete;
  SmallBase & operator=(const SmallBase &) = delete;
  SmallBase(SmallBase &&) = delete;
  SmallBase & operator=(SmallBase &&) = delete;

  /** @brief An address of this computer that only this process uses. */
  static std::string address() { return "127.0.77." + std::to_string(1 + getpid() % 250); }

  /** @brief Ends the connections, as a network that is gone. It waits for new ones. */
  void cut() { is_cut_ = true; }

  std::atomic<bool> is_silent{false}; /**< it sends no data */
  std::atomic<bool> is_deaf{false};   /**< it answers nobody */

private:
  /** @brief The thread: new connections, questions, and data every 13.5 ms. */
  void run()
  {
    auto next = std::chrono::steady_clock::now();
    while (!is_ending_) {
      if (is_cut_.exchange(false)) {
        for (std::size_t i = 0; i < sockets_.size(); ++i) {
          close(i);
        }
        text_.clear();
        is_sending_ = false;
      }
      for (std::size_t i = 0; i < listeners_.size() && !is_deaf; ++i) {
        pollfd news{listeners_[i], POLLIN, 0};
        if (::poll(&news, 1, 0) > 0) {
          close(i);
          sockets_[i] = ::accept(listeners_[i], nullptr, nullptr);
          if (i == 0) {
            next = std::chrono::steady_clock::now();
            say("Delsys Trigno System Digital Protocol Version 3.6.0");
          }
        }
      }
      pollfd news{sockets_[0], POLLIN, 0};
      if (::poll(&news, 1, 1) > 0) {
        read();
      }
      if (is_sending_ && !is_silent && std::chrono::steady_clock::now() >= next) {
        send(1, std::vector<float>(17U * 16U, 1e-4F));
        std::vector<float> rest(2U * 144U, 0.0F);
        rest[2] = rest[144 + 2] = 1.0F; /* z of the accelerometer [g] */
        send(2, rest);
        next += std::chrono::microseconds(13500);
      }
    }
    for (std::size_t i = 0; i < sockets_.size(); ++i) {
      close(i);
    }
  }

  /** @brief Reads what has come, and answers each question. */
  void read()
  {
    std::array<char, 256> bytes{};
    const auto count = ::recv(sockets_[0], bytes.data(), bytes.size(), 0);
    if (count <= 0) {
      close(0);
      is_sending_ = false;
      return;
    }
    text_.append(bytes.data(), static_cast<std::size_t>(count));
    for (auto end = text_.find("\r\n\r\n"); end != std::string::npos;
         end = text_.find("\r\n\r\n")) {
      const std::string question = text_.substr(0, end);
      text_.erase(0, end + 4);
      say(answerTo(question));
      is_sending_ =
        question == "START" || (is_sending_ && question != "STOP" && question != "QUIT");
      if (question == "SENSOR 2 PAIR") {
        say("SENSOR 2 PAIR COMPLETE");
      }
    }
  }

  /** @brief Finds an answer. */
  static std::string answerTo(const std::string & question)
  {
    static const std::map<std::string, std::string> kAnswers{
      {"MASTER?", "YES"},
      {"QUIT", "BYE"},
      {"VERSION?", "3.6.0"},
      {"BASE SERIAL?", "BID: 0222"},
      {"BASE FIRMWARE?", "Firmware: MA2902"},
      {"TRIGGER?", "START OFF STOP OFF"},
      {"FRAME INTERVAL?", "0.0135"},
      {"MAX SAMPLES EMG?", "17"},
      {"MAX SAMPLES AUX?", "2"},
      {"SENSOR 1 PAIRED?", "YES"},
      {"SENSOR 1 ACTIVE?", "YES"},
      {"SENSOR 1 TYPE?", "14"},
      {"SENSOR 1 SERIAL?", "SID-1001"},
      {"SENSOR 1 FIRMWARE?", "40.45"},
      {"SENSOR 1 MODE?", "MODE 64"},
      {"SENSOR 1 RANGE?", "HIGH"},
      {"SENSOR 1 BANDWIDTH?", "NARROW"},
      {"SENSOR 1 STARTINDEX?", "1"},
      {"SENSOR 1 EMGCHANNELCOUNT?", "1"},
      {"SENSOR 1 AUXCHANNELCOUNT?", "6"},
      {"SENSOR 1 CHANNEL 1 UNITS?", "Volts"},
      {"SENSOR 1 CHANNEL 1 RATE?", "1259.259"},
      {"SENSOR 1 CHANNEL 2 UNITS?", "g"},
      {"SENSOR 1 CHANNEL 3 UNITS?", "g"},
      {"SENSOR 1 CHANNEL 4 UNITS?", "g"},
      {"SENSOR 1 CHANNEL 5 UNITS?", "deg/s"},
      {"SENSOR 1 CHANNEL 6 UNITS?", "deg/s"},
      {"SENSOR 1 CHANNEL 7 UNITS?", "deg/s"},
      {"SENSOR 2 PAIR", "PAIR INITIATED, PRESS AND HOLD SENSOR BUTTON TO COMPLETE PAIR"},
    };
    const auto found = kAnswers.find(question);
    if (found != kAnswers.end()) {
      return found->second;
    }
    return question.find("PAIRED?") != std::string::npos ? "NO" : "OK";
  }

  /** @brief Sends a line of text. */
  void say(const std::string & text)
  {
    const std::string line = text + "\r\n\r\n";
    ::send(sockets_[0], line.data(), line.size(), MSG_NOSIGNAL);
  }

  /** @brief Sends the numbers of one radio frame; this computer writes them as the base does. */
  void send(std::size_t i, const std::vector<float> & numbers)
  {
    ::send(sockets_[i], numbers.data(), numbers.size() * sizeof(float), MSG_NOSIGNAL);
  }

  /** @brief Ends a connection, if there is one. */
  void close(std::size_t i)
  {
    if (sockets_[i] >= 0) {
      ::close(sockets_[i]);
      sockets_[i] = -1;
    }
  }

  std::array<int, 3> listeners_{}; /**< wait for connections: questions, EMG, the rest */
  std::array<int, 3> sockets_{-1, -1, -1};
  std::string text_;                /**< what is not yet a whole question */
  bool is_sending_{false};          /**< between START and STOP */
  std::atomic<bool> is_cut_{false}; /**< the connections must end */
  std::atomic<bool> is_ending_{false};
  std::thread thread_;
};

}  // namespace delsys_trignosdk_client_ros2::test
