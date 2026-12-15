// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Offline estimate of a rosbag: scn_msgs observations (as recorded from the robot's receiver or the
// simulator)
// -> estimator pipeline -> estimate CSV, as fast as the bag can be read and repeatable.
//
//   crawler_estimator_bag --config estimator.yaml --bag BAG_DIR --out estimate.csv
//
// The messages go to the pipeline as the StateEstimatorBlock gets them: in recorded order, the
// record time as the arrival time, collected per block period (the block's timer,
// `execution.period` of the config) and passed on through the same GatewayObservationBatch, one
// pipeline update per period. The input topics are those of the input blocks of the config
// (gyro_input, imu_accel_input, motor1_input, motor2_input, inclinometer_input,
// inclinometer_accel_input).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rcutils/error_handling.h>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <yaml-cpp/yaml.h>

#include <scn_msgs/msg/crawler_acceleration.hpp>
#include <scn_msgs/msg/crawler_angular_velocity.hpp>
#include <scn_msgs/msg/crawler_inclination.hpp>
#include <scn_msgs/msg/crawler_motor.hpp>

#include "crawler_estimator_core/estimator_pipeline.hpp"
#include "crawler_estimator_core/gateway_observation_adapter.hpp"
#include "crawler_estimator_core/hull_geometry.hpp"

namespace ce = crawler_estimator;

namespace {

// Record time [ns]: `time_stamp` up to Humble, `recv_timestamp` from Jazzy.
template <typename Message>
auto recordTime(const Message& message) -> decltype(message.time_stamp) {
  return message.time_stamp;
}

template <typename Message>
auto recordTime(const Message& message) -> decltype(message.recv_timestamp) {
  return message.recv_timestamp;
}

void merge(YAML::Node config, const YAML::Node& changes) {
  for (const auto& entry : changes) {
    const std::string key = entry.first.as<std::string>();
    if (entry.second.IsMap() && config[key] && config[key].IsMap())
      merge(config[key], entry.second);
    else
      config[key] = entry.second;
  }
}

std::optional<YAML::Node> findBlock(const YAML::Node& root, const std::string& name) {
  for (const auto& entry : root["blocks"]) {
    if (entry["name"] && entry["name"].as<std::string>() == name)
      return entry;
  }
  return std::nullopt;
}

// "5ms", "0.005s", "5000us" -> seconds.
double periodSeconds(const std::string& text) {
  std::size_t end = 0;
  const double value = std::stod(text, &end);
  const std::string unit = text.substr(end);
  if (unit == "s")
    return value;
  if (unit == "ms")
    return 1e-3 * value;
  if (unit == "us")
    return 1e-6 * value;
  if (unit == "ns")
    return 1e-9 * value;
  throw std::runtime_error("unknown period unit: " + text);
}

// A bag directory; if its metadata cannot be read (e.g. recorded by a newer ROS 2), its storage
// file directly.
void openBag(rosbag2_cpp::Reader& reader, const std::string& path) {
  rosbag2_storage::StorageOptions storage;
  storage.uri = path;
  try {
    reader.open(storage);
    return;
  } catch (const std::exception& error) {
    if (!std::filesystem::is_directory(path))
      throw;
    for (const auto& entry : std::filesystem::directory_iterator(path)) {
      const std::string extension = entry.path().extension().string();
      if (extension != ".mcap" && extension != ".db3")
        continue;
      std::cerr << "crawler_estimator_bag: " << error.what() << "; reading "
                << entry.path().filename().string() << " directly" << std::endl;
      storage.uri = entry.path().string();
      storage.storage_id = extension == ".mcap" ? "mcap" : "sqlite3";
      reader.open(storage);
      return;
    }
    throw;
  }
}

enum class Input { kGyro, kImuAccel, kMotor1, kMotor2, kInclination, kInclinometerAccel };

void usage() {
  std::cerr
      << "usage: crawler_estimator_bag --config estimator.yaml --bag DIR --out FILE [--block "
         "NAME]\n"
         "                             [--override YAML] [--period SECONDS]\n"
         "  --config    estimator yaml (BPE configuration with the state estimator block and its "
         "inputs)\n"
         "  --bag       rosbag2 directory or storage file (sqlite3 or mcap) with the scn_msgs "
         "topics\n"
         "  --out       estimate CSV to write\n"
         "  --block     name of the state estimator block (default: state_estimator)\n"
         "  --override  YAML map merged into the block config (repeatable)\n"
         "  --period    block period [s] (default: execution.period of the block, else 0.005)\n";
}

} // namespace

int main(int argc, char** argv) {
  std::string config_path, bag_path, out_path, block = "state_estimator";
  std::vector<std::string> overrides;
  double period = -1.0;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (i + 1 >= argc) {
      usage();
      return 2;
    }
    if (arg == "--config")
      config_path = argv[++i];
    else if (arg == "--bag")
      bag_path = argv[++i];
    else if (arg == "--out")
      out_path = argv[++i];
    else if (arg == "--block")
      block = argv[++i];
    else if (arg == "--override")
      overrides.push_back(argv[++i]);
    else if (arg == "--period")
      period = std::stod(argv[++i]);
    else {
      usage();
      return 2;
    }
  }
  if (config_path.empty() || bag_path.empty() || out_path.empty()) {
    usage();
    return 2;
  }

  try {
    const YAML::Node root = YAML::LoadFile(config_path);
    const std::optional<YAML::Node> estimator_block = findBlock(root, block);
    if (!estimator_block)
      throw std::runtime_error(config_path + ": no block named " + block);
    YAML::Node block_config = YAML::Clone((*estimator_block)["config"]);
    for (const std::string& changes : overrides)
      merge(block_config, YAML::Load(changes));
    if (period <= 0.0) {
      const YAML::Node execution = (*estimator_block)["execution"];
      period = execution && execution["period"]
                   ? periodSeconds(execution["period"].as<std::string>())
                   : 0.005;
    }
    const std::size_t slash = config_path.find_last_of('/');
    const ce::EstimatorSetup setup = ce::parseEstimatorSetup(
        block_config, slash == std::string::npos ? "." : config_path.substr(0, slash));
    ce::EstimatorPipeline pipeline(setup);
    const ce::TrackSide motor1_side =
        block_config["motor1_side"] && block_config["motor1_side"].as<std::string>() == "left"
            ? ce::TrackSide::kLeft
            : ce::TrackSide::kRight;
    const ce::TrackSide motor2_side =
        motor1_side == ce::TrackSide::kLeft ? ce::TrackSide::kRight : ce::TrackSide::kLeft;

    // Topics of the input blocks.
    std::map<std::string, Input> topics;
    const std::pair<const char*, Input> inputs[] = {
        {"gyro_input", Input::kGyro},
        {"imu_accel_input", Input::kImuAccel},
        {"motor1_input", Input::kMotor1},
        {"motor2_input", Input::kMotor2},
        {"inclinometer_input", Input::kInclination},
        {"inclinometer_accel_input", Input::kInclinometerAccel}};
    for (const auto& [name, input] : inputs) {
      const std::optional<YAML::Node> node = findBlock(root, name);
      if (node && (*node)["config"]["topic"])
        topics[(*node)["config"]["topic"].as<std::string>()] = input;
    }
    if (topics.empty())
      throw std::runtime_error(config_path + ": no input blocks with a topic");

    rosbag2_cpp::Reader reader;
    openBag(reader, bag_path);
    rosbag2_storage::StorageFilter filter;
    for (const auto& entry : topics)
      filter.topics.push_back(entry.first);
    reader.set_filter(filter);

    rclcpp::Serialization<scn_msgs::msg::CrawlerAngularVelocity> gyro_serialization;
    rclcpp::Serialization<scn_msgs::msg::CrawlerAcceleration> accel_serialization;
    rclcpp::Serialization<scn_msgs::msg::CrawlerInclination> inclination_serialization;
    rclcpp::Serialization<scn_msgs::msg::CrawlerMotor> motor_serialization;

    std::FILE* out = std::fopen(out_path.c_str(), "w");
    if (out == nullptr)
      throw std::runtime_error("cannot open " + out_path);
    std::fprintf(
        out,
        "t,x,y,yaw,v,r,gyro_bias,inclination,std_x,std_y,std_yaw,std_v,"
        "world_x,world_y,world_z,qw,qx,qy,qz,track_l,track_r,slip_p_l,slip_p_r,slip_v_l,slip_v_r,"
        "context_turn_ratio,context_current,context_turning,slide_along,slide_across\n");
    const double speed_per_rpm =
        2.0 * ce::kPi / 60.0 * setup.kinematics.sprocket_radius / setup.kinematics.gear_ratio;

    ce::GatewayObservationAdapter adapter;
    ce::GatewayObservationBatch batch;
    std::map<Input, std::uint64_t> counts;
    std::map<std::string, std::uint64_t> undecodable; // per topic
    std::uint64_t updates = 0;
    std::optional<double> first_arrival;
    std::int64_t current_cycle = 0;
    const auto cycle = [&]() {
      batch.flush(adapter, pipeline.measurements());
      if (!pipeline.update())
        return;
      ++updates;
      const ce::PlanarHullState& state = pipeline.state();
      const ce::StateVector& m = state.mean;
      const ce::StateCovariance& P = state.covariance;
      const ce::SpatialState spatial = ce::toSpatialState(state, setup.hull_reference);
      const ce::SlipEstimate& slip = pipeline.slipEstimate();
      const ce::MotorEncoderMeasurement& encoder = pipeline.lastEncoderMeasurement();
      const ce::ContextEstimator& context = pipeline.context();
      std::fprintf(out,
                   "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6g,%.6f,%.6g,%.6g,%.6g,%.6g,%.6f,%.6f,%.6f,%."
                   "6f,%.6f,%.6f,%.6f,"
                   "%.6g,%.6g,%.3g,%.3g,%.6g,%.6g,%.6g,%.6g,%.4g,%.6g,%.6g\n",
                   state.stamp,
                   m[ce::kXHull],
                   m[ce::kYHull],
                   m[ce::kYawHull],
                   m[ce::kForwardVelocity],
                   m[ce::kYawRate],
                   m[ce::kGyroBiasZ],
                   m[ce::kHullInclination],
                   std::sqrt(std::max(0.0, P(ce::kXHull, ce::kXHull))),
                   std::sqrt(std::max(0.0, P(ce::kYHull, ce::kYHull))),
                   std::sqrt(std::max(0.0, P(ce::kYawHull, ce::kYawHull))),
                   std::sqrt(std::max(0.0, P(ce::kForwardVelocity, ce::kForwardVelocity))),
                   spatial.position_world.x(),
                   spatial.position_world.y(),
                   spatial.position_world.z(),
                   spatial.orientation_world_body.w(),
                   spatial.orientation_world_body.x(),
                   spatial.orientation_world_body.y(),
                   spatial.orientation_world_body.z(),
                   speed_per_rpm * encoder.left_rpm,
                   speed_per_rpm * encoder.right_rpm,
                   slip.left_probability,
                   slip.right_probability,
                   slip.left_velocity_mean,
                   slip.right_velocity_mean,
                   context.turnRatio(),
                   context.turningCurrent(),
                   context.turningTime(),
                   pipeline.turnSlide().along,
                   pipeline.turnSlide().across);
    };

    while (reader.has_next()) {
      const auto message = reader.read_next();
      const auto topic = topics.find(message->topic_name);
      if (topic == topics.end())
        continue;
      const double arrival = 1e-9 * static_cast<double>(recordTime(*message)); // record time
      // The block's timer: everything that arrived within one period is read in one cycle.
      if (!first_arrival)
        first_arrival = arrival;
      const auto index = static_cast<std::int64_t>(std::floor((arrival - *first_arrival) / period));
      if (index > current_cycle) {
        if (!batch.empty())
          cycle();
        current_cycle = index;
      }
      const rclcpp::SerializedMessage serialized(*message->serialized_data);
      try {
        switch (topic->second) {
          case Input::kGyro: {
            scn_msgs::msg::CrawlerAngularVelocity msg;
            gyro_serialization.deserialize_message(&serialized, &msg);
            batch.addVector(ce::MeasurementKind::kGyroscope,
                            msg.gateway_timestamp_ms,
                            Eigen::Vector3d(msg.x, msg.y, msg.z),
                            arrival);
            break;
          }
          case Input::kImuAccel:
          case Input::kInclinometerAccel: {
            scn_msgs::msg::CrawlerAcceleration msg;
            accel_serialization.deserialize_message(&serialized, &msg);
            batch.addVector(topic->second == Input::kImuAccel
                                ? ce::MeasurementKind::kImuSpecificForce
                                : ce::MeasurementKind::kSpecificForce,
                            msg.gateway_timestamp_ms,
                            Eigen::Vector3d(msg.x, msg.y, msg.z),
                            arrival);
            break;
          }
          case Input::kInclination: {
            scn_msgs::msg::CrawlerInclination msg;
            inclination_serialization.deserialize_message(&serialized, &msg);
            batch.addInclination(
                msg.gateway_timestamp_ms, Eigen::Vector3d(msg.x, msg.y, msg.z), arrival);
            break;
          }
          case Input::kMotor1:
          case Input::kMotor2: {
            scn_msgs::msg::CrawlerMotor msg;
            motor_serialization.deserialize_message(&serialized, &msg);
            // As the StateEstimatorBlock converts it.
            ce::GatewayMotorReport report;
            report.side = topic->second == Input::kMotor1 ? motor1_side : motor2_side;
            report.gateway_timestamp_ms = msg.gateway_timestamp_ms;
            report.ticks = msg.raw_ticks;
            report.velocity_rpm = msg.angular_velocity * 60.0 / (2.0 * ce::kPi);
            report.current = 1.0e-3 * static_cast<double>(msg.current_q); // raw current [mA]
            report.arrival = arrival;
            batch.addMotor(report, msg.motor_id);
            break;
          }
        }
        ++counts[topic->second];
      } catch (const std::runtime_error&) {
        rcutils_reset_error();
        ++undecodable[message->topic_name];
      }
    }
    if (!batch.empty())
      cycle();
    std::fclose(out);
    if (!undecodable.empty()) {
      std::cerr << "crawler_estimator_bag: messages that do not decode as this build's scn_msgs "
                   "(the bag was "
                   "recorded with other message definitions, e.g. before the scn_msgs refactor):";
      for (const auto& [name, count] : undecodable)
        std::cerr << " " << name << " " << count;
      std::cerr << std::endl;
    }
    if (updates == 0)
      throw std::runtime_error("no estimate: no usable observations in " + bag_path);

    const char* names[] = {
        "gyro", "imu accel", "motor 1", "motor 2", "inclination", "inclinometer accel"};
    std::cerr << "crawler_estimator_bag: " << updates << " updates (period " << 1e3 * period
              << " ms); messages:";
    for (const auto& [input, count] : counts)
      std::cerr << " " << names[static_cast<int>(input)] << " " << count;
    const ce::PlanarHullState& state = pipeline.state();
    std::cerr << "\n  final state t " << state.stamp << " s: x " << state.mean[ce::kXHull] << " y "
              << state.mean[ce::kYHull] << " m, yaw " << state.mean[ce::kYawHull] * 180.0 / ce::kPi
              << " deg; slip updates left " << pipeline.slipLeft() << " right "
              << pipeline.slipRight() << "; context turn ratio " << pipeline.context().turnRatio()
              << ", turning current " << pipeline.context().turningCurrent() << std::endl;
  } catch (const std::exception& error) {
    std::cerr << "crawler_estimator_bag: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
