// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// ROS input for one motor topic (scn_msgs/CrawlerMotor, e.g. /crawler/motor1/raw): commits a window
// of the latest messages, so no message is lost.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <string>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/create_generic_subscription.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <crawler_estimator_msgs/msg/motor_status_window.hpp>
#include <scn_msgs/msg/crawler_motor.hpp>

#include "block_plugin_engine/block_config.hpp"
#include "block_plugin_engine/iblock_plugin.hpp"
#include "block_plugin_engine/iros_boundary_block.hpp"
#include "block_plugin_engine/typed_blackboard.hpp"

namespace crawler_estimator_plugins {

class MotorStatusWindowInputBlock final : public bpe::IBlockPlugin, public bpe::IRosBoundaryBlock {
public:
  void set_ros_interface(
      const rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr& topics) override {
    topics_ = topics;
  }

  bpe::BlockResult configure(const bpe::BlockConfig& config) override {
    try {
      if (topics_ == nullptr || !config["topic"] || !config["blackboard_output"]) {
        std::cerr << "MotorStatusWindowInputBlock: needs topic and blackboard_output" << std::endl;
        return bpe::BlockResult::FAILURE;
      }
      const std::string topic = config["topic"].as<std::string>();
      if (config["window_size"]) {
        window_size_ = config["window_size"].as<std::size_t>();
      }
      std::size_t qos_depth = 100;
      if (config["qos_depth"]) {
        qos_depth = config["qos_depth"].as<std::size_t>();
      }
      if (window_size_ == 0 || qos_depth == 0) {
        std::cerr << "MotorStatusWindowInputBlock: window_size and qos_depth must be > 0"
                  << std::endl;
        return bpe::BlockResult::FAILURE;
      }

      producer_.bind(config["blackboard_output"].as<std::string>());
      subscription_ = rclcpp::create_generic_subscription(
          topics_,
          topic,
          "scn_msgs/msg/CrawlerMotor",
          rclcpp::QoS(qos_depth),
          std::bind(&MotorStatusWindowInputBlock::onMessage, this, std::placeholders::_1));
      return bpe::BlockResult::SUCCESS;
    } catch (const std::exception& error) {
      std::cerr << "MotorStatusWindowInputBlock::configure() failed: " << error.what() << std::endl;
      return bpe::BlockResult::FAILURE;
    }
  }

  bpe::BlockResult start() override {
    active_.store(true, std::memory_order_release);
    return bpe::BlockResult::SUCCESS;
  }

  bpe::BlockResult stop() override {
    active_.store(false, std::memory_order_release);
    return bpe::BlockResult::SUCCESS;
  }

  bpe::BlockResult cleanup() override {
    active_.store(false, std::memory_order_release);
    subscription_.reset();
    return bpe::BlockResult::SUCCESS;
  }

private:
  // ROS executor thread.
  void onMessage(std::shared_ptr<rclcpp::SerializedMessage> serialized) {
    if (!active_.load(std::memory_order_acquire)) {
      return;
    }
    const auto receive_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count();

    scn_msgs::msg::CrawlerMotor message;
    serialization_.deserialize_message(serialized.get(), &message);
    samples_.push_back(std::move(message));
    receive_times_.push_back(static_cast<std::uint64_t>(receive_time));
    ++last_index_;
    while (samples_.size() > window_size_) {
      samples_.pop_front();
      receive_times_.pop_front();
    }

    auto output = producer_.write_access();
    auto& window = output.value();
    window.last_index = last_index_;
    window.samples.assign(samples_.begin(), samples_.end());
    window.receive_time_ns.assign(receive_times_.begin(), receive_times_.end());
  }

  bpe::TypedProducer<crawler_estimator_msgs::msg::MotorStatusWindow> producer_;
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::GenericSubscription::SharedPtr subscription_;
  rclcpp::Serialization<scn_msgs::msg::CrawlerMotor> serialization_;

  std::size_t window_size_{32};
  std::deque<scn_msgs::msg::CrawlerMotor> samples_;
  std::deque<std::uint64_t> receive_times_;
  std::uint64_t last_index_{0};
  std::atomic<bool> active_{false};
};

} // namespace crawler_estimator_plugins

PLUGINLIB_EXPORT_CLASS(crawler_estimator_plugins::MotorStatusWindowInputBlock, bpe::IBlockPlugin)
