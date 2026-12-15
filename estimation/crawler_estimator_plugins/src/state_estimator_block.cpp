// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <iostream>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <crawler_estimator_msgs/msg/estimator_diagnostics.hpp>
#include <crawler_estimator_msgs/msg/motor_status_window.hpp>
#include <scn_msgs/msg/crawler_acceleration.hpp>
#include <scn_msgs/msg/crawler_angular_velocity.hpp>
#include <scn_msgs/msg/crawler_inclination.hpp>
#include <scn_msgs/msg/crawler_motor.hpp>

#include "block_plugin_engine/block_config.hpp"
#include "block_plugin_engine/iblock_plugin.hpp"
#include "block_plugin_engine/itimer_block.hpp"
#include "block_plugin_engine/typed_blackboard.hpp"

#include "crawler_estimator_core/estimator_pipeline.hpp"
#include "crawler_estimator_core/gateway_observation_adapter.hpp"
#include "crawler_estimator_core/hull_geometry.hpp"
#include "crawler_estimator_core/math.hpp"

namespace crawler_estimator_plugins {

namespace ce = crawler_estimator;

namespace {

builtin_interfaces::msg::Time secondsToStamp(double stamp) {
  builtin_interfaces::msg::Time result;

  if (!std::isfinite(stamp) || stamp < 0.0)
    return result;

  const double seconds_floor = std::floor(stamp);
  result.sec = static_cast<std::int32_t>(seconds_floor);
  result.nanosec = static_cast<std::uint32_t>(std::llround((stamp - seconds_floor) * 1.0e9));

  if (result.nanosec >= 1000000000u) {
    ++result.sec;
    result.nanosec -= 1000000000u;
  }
  return result;
}

using SlipEstimateMsg = crawler_estimator_msgs::msg::SlipEstimate;
static_assert(SlipEstimateMsg::SOURCE_NONE == static_cast<std::uint8_t>(ce::SlipSource::kNone));
static_assert(SlipEstimateMsg::SOURCE_GYRO_YAW ==
              static_cast<std::uint8_t>(ce::SlipSource::kGyroYaw));
static_assert(SlipEstimateMsg::SOURCE_ACCELEROMETER ==
              static_cast<std::uint8_t>(ce::SlipSource::kAccelerometer));
static_assert(SlipEstimateMsg::SOURCE_ORACLE_LABELS ==
              static_cast<std::uint8_t>(ce::SlipSource::kOracleLabels));
static_assert(SlipEstimateMsg::SOURCE_ORACLE_VELOCITY ==
              static_cast<std::uint8_t>(ce::SlipSource::kOracleVelocity));
static_assert(SlipEstimateMsg::SOURCE_FILTER == static_cast<std::uint8_t>(ce::SlipSource::kFilter));

// Arrival time of a blackboard sample (host monotonic clock) [s].
double arrivalSeconds(std::uint64_t timestamp_ns) {
  return 1.0e-9 * static_cast<double>(timestamp_ns);
}

} // namespace

// BPE block of the estimator pipeline: blackboard inputs (scn_msgs observations) -> pipeline ->
// state and diagnostics. The standard carries only the gateway time; GatewayObservationAdapter
// numbers the samples and rebuilds the combined motor status from the two motor topics.
class StateEstimatorBlock final : public bpe::IBlockPlugin, public bpe::ITimerBlock {
public:
  bpe::BlockResult configure(const bpe::BlockConfig& config) override {
    try {
      if (!config["gyro_input"] || !config["motor1_input"] || !config["motor2_input"] ||
          !config["state_output"]) {
        std::cerr
            << "StateEstimatorBlock: needs gyro_input, motor1_input, motor2_input and state_output"
            << std::endl;
        return bpe::BlockResult::FAILURE;
      }
      // Gateway motor 1 is the right track (CrawlerSenderBlock: rpm1 = +v_right, rpm2 = -v_left).
      const std::string motor1_side =
          config["motor1_side"] ? config["motor1_side"].as<std::string>() : "right";
      if (motor1_side != "right" && motor1_side != "left") {
        std::cerr << "StateEstimatorBlock: motor1_side must be right or left" << std::endl;
        return bpe::BlockResult::FAILURE;
      }
      motor1_side_ = motor1_side == "left" ? ce::TrackSide::kLeft : ce::TrackSide::kRight;
      // Relative files (delay PDFs, timing model) are found in config_directory: a path or
      // package://NAME/path.
      std::string directory;
      if (config["config_directory"]) {
        directory = config["config_directory"].as<std::string>();
        const std::string scheme = "package://";
        if (directory.rfind(scheme, 0) == 0) {
          const std::string rest = directory.substr(scheme.size());
          const std::size_t slash = rest.find('/');
          directory = ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) +
                      (slash == std::string::npos ? "" : rest.substr(slash));
        }
      }
      setup_ = ce::parseEstimatorSetup(config, directory);
      pipeline_ = ce::EstimatorPipeline(setup_);
      if (config["world_frame"]) {
        world_frame_ = config["world_frame"].as<std::string>();
      }
      if (config["base_frame"]) {
        base_frame_ = config["base_frame"].as<std::string>();
      }
      if (config["hull_frame"]) {
        hull_frame_ = config["hull_frame"].as<std::string>();
      }

      // Inclinometer frame selected by inclinometer_source.
      const char* attitude_key =
          setup_.measurement.use_specific_force ? "specific_force_input" : "inclinometer_input";
      if (!config[attitude_key]) {
        std::cerr << "StateEstimatorBlock: missing " << attitude_key << std::endl;
        return bpe::BlockResult::FAILURE;
      }

      gyro_input_.bind(config["gyro_input"].as<std::string>());
      motor_inputs_[0].bind(config["motor1_input"].as<std::string>());
      motor_inputs_[1].bind(config["motor2_input"].as<std::string>());
      has_inclinometer_input_ = static_cast<bool>(config["inclinometer_input"]);
      has_specific_force_input_ = static_cast<bool>(config["specific_force_input"]);
      if (has_inclinometer_input_) {
        inclinometer_input_.bind(config["inclinometer_input"].as<std::string>());
      }
      if (has_specific_force_input_) {
        specific_force_input_.bind(config["specific_force_input"].as<std::string>());
      }
      // IMU accelerometer, optional.
      has_imu_accel_input_ = static_cast<bool>(config["imu_accel_input"]);
      if (setup_.measurement.use_imu_accelerometer && !has_imu_accel_input_) {
        std::cerr << "StateEstimatorBlock: imu_accelerometer is on but imu_accel_input is missing"
                  << std::endl;
        return bpe::BlockResult::FAILURE;
      }
      if (has_imu_accel_input_) {
        imu_accel_input_.bind(config["imu_accel_input"].as<std::string>());
      }
      state_output_.bind(config["state_output"].as<std::string>());
      has_hull_state_output_ = static_cast<bool>(config["hull_state_output"]);
      if (has_hull_state_output_) {
        hull_state_output_.bind(config["hull_state_output"].as<std::string>());
      }
      has_diagnostics_output_ = static_cast<bool>(config["diagnostics_output"]);
      if (has_diagnostics_output_) {
        diagnostics_output_.bind(config["diagnostics_output"].as<std::string>());
      }

      return bpe::BlockResult::SUCCESS;
    } catch (const std::exception& error) {
      std::cerr << "StateEstimatorBlock::configure() failed: " << error.what() << std::endl;
      return bpe::BlockResult::FAILURE;
    }
  }

  bpe::BlockResult start() override {
    pipeline_ = ce::EstimatorPipeline(setup_);
    adapter_ = ce::GatewayObservationAdapter();
    batch_ = ce::GatewayObservationBatch();
    last_motor_index_ = {0, 0};
    updates_ = 0;
    update_time_sum_ = update_time_max_ = 0.0;
    return bpe::BlockResult::SUCCESS;
  }

  bpe::BlockResult stop() override {
    printStatistics();
    return bpe::BlockResult::SUCCESS;
  }

  bpe::ExecutionResult execute() override {
    collectGyroscope();
    collectImuAcceleration();
    collectMotorStatus();
    // Both inclinometer frames are drained; the manager keeps the selected one.
    collectInclination();
    collectInclinometerAcceleration();
    // Numbered and passed on in arrival order, not in the order the streams are read.
    batch_.flush(adapter_, pipeline_.measurements());

    const bool was_initialized = pipeline_.initialized();
    const auto begin = std::chrono::steady_clock::now();
    const bool updated = pipeline_.update();
    const double duration =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    if (!updated) {
      return bpe::ExecutionResult::SUCCESS;
    }
    ++updates_;
    update_time_sum_ += duration;
    update_time_max_ = std::max(update_time_max_, duration);
    if (!was_initialized) {
      const auto yaw = pipeline_.initialYaw();
      std::cout << "StateEstimatorBlock: initialized at t = " << pipeline_.state().stamp
                << " s, yaw "
                << (yaw ? std::to_string(*yaw * 180.0 / ce::kPi) + " deg (from gravity)"
                        : std::string("unknown"))
                << ", publishing state" << std::endl;
    }
    reportSlip();

    publishState();
    publishHullState();
    publishDiagnostics();

    return bpe::ExecutionResult::SUCCESS;
  }

private:
  template <typename Input>
  static void
  reportMissed(Input& input, ce::MeasurementManager& manager, ce::MeasurementKind kind) {
    if (input.has_missed()) {
      manager.reportMissed(kind, input.missed());
    }
  }

  void collectGyroscope() {
    auto input = gyro_input_.read_access();
    reportMissed(input, pipeline_.measurements(), ce::MeasurementKind::kGyroscope);
    if (!input.has_new_value()) {
      return;
    }
    const auto& message = input.value();
    batch_.addVector(ce::MeasurementKind::kGyroscope,
                     message.gateway_timestamp_ms,
                     Eigen::Vector3d(message.x, message.y, message.z),
                     arrivalSeconds(input.timestamp_ns()));
  }

  void collectImuAcceleration() {
    if (!has_imu_accel_input_) {
      return;
    }
    auto input = imu_accel_input_.read_access();
    reportMissed(input, pipeline_.measurements(), ce::MeasurementKind::kImuSpecificForce);
    if (!input.has_new_value()) {
      return;
    }
    const auto& message = input.value();
    batch_.addVector(ce::MeasurementKind::kImuSpecificForce,
                     message.gateway_timestamp_ms,
                     Eigen::Vector3d(message.x, message.y, message.z),
                     arrivalSeconds(input.timestamp_ns()));
  }

  // Motor message windows: take every message not seen yet of both motors.
  void collectMotorStatus() {
    for (std::size_t motor = 0; motor < 2; ++motor) {
      auto input = motor_inputs_[motor].read_access();
      if (!input.has_new_value()) {
        continue;
      }
      const auto& window = input.value();
      const std::size_t count = window.samples.size();
      if (count == 0 || window.receive_time_ns.size() != count) {
        continue;
      }
      std::uint64_t& last_index = last_motor_index_[motor];
      if (window.last_index < last_index) {
        last_index = 0; // the input block restarted its numbering
      }
      const std::uint64_t first_index = window.last_index - count + 1;
      if (last_index > 0 && first_index > last_index + 1) {
        // More messages arrived since the last read than the window holds.
        pipeline_.measurements().reportMissed(ce::MeasurementKind::kMotorEncoder,
                                              first_index - last_index - 1);
      }
      const ce::TrackSide side = motor == 0                             ? motor1_side_
                                 : motor1_side_ == ce::TrackSide::kLeft ? ce::TrackSide::kRight
                                                                        : ce::TrackSide::kLeft;
      for (std::size_t i = 0; i < count; ++i) {
        if (first_index + i <= last_index) {
          continue; // already taken in an earlier read
        }
        const scn_msgs::msg::CrawlerMotor& message = window.samples[i];
        ce::GatewayMotorReport report;
        report.side = side;
        report.gateway_timestamp_ms = message.gateway_timestamp_ms;
        report.ticks = message.raw_ticks;
        report.velocity_rpm = message.angular_velocity * 60.0 / (2.0 * ce::kPi);
        report.current = 1.0e-3 * static_cast<double>(message.current_q); // raw current [mA]
        report.arrival = arrivalSeconds(window.receive_time_ns[i]);
        // The receiver publishes motor 1 then motor 2 of a frame: equal arrivals are ordered by
        // motor id.
        batch_.addMotor(report, message.motor_id);
      }
      last_index = window.last_index;
    }
  }

  void collectInclination() {
    if (!has_inclinometer_input_) {
      return;
    }
    auto input = inclinometer_input_.read_access();
    reportMissed(input, pipeline_.measurements(), ce::MeasurementKind::kInclinometer);
    if (!input.has_new_value()) {
      return;
    }
    const auto& message = input.value();
    batch_.addInclination(message.gateway_timestamp_ms,
                          Eigen::Vector3d(message.x, message.y, message.z),
                          arrivalSeconds(input.timestamp_ns()));
  }

  void collectInclinometerAcceleration() {
    if (!has_specific_force_input_) {
      return;
    }
    auto input = specific_force_input_.read_access();
    reportMissed(input, pipeline_.measurements(), ce::MeasurementKind::kSpecificForce);
    if (!input.has_new_value()) {
      return;
    }
    const auto& message = input.value();
    batch_.addVector(ce::MeasurementKind::kSpecificForce,
                     message.gateway_timestamp_ms,
                     Eigen::Vector3d(message.x, message.y, message.z),
                     arrivalSeconds(input.timestamp_ns()));
  }

  // One line whenever the set of slipping tracks changes.
  void reportSlip() {
    const ce::SlipEstimate& slip = pipeline_.slipEstimate();
    if (slip.leftSlipping() == reported_left_ && slip.rightSlipping() == reported_right_) {
      return;
    }
    reported_left_ = slip.leftSlipping();
    reported_right_ = slip.rightSlipping();
    const char* sides = reported_left_ && reported_right_ ? "both tracks"
                        : reported_left_                  ? "left track"
                                                          : "right track";
    if (slip.anySlipping()) {
      std::cout << "StateEstimatorBlock: SLIP of the " << sides
                << " at t = " << pipeline_.state().stamp << " s (" << ce::toString(slip.source)
                << ")" << std::endl;
    } else {
      std::cout << "StateEstimatorBlock: slip over at t = " << pipeline_.state().stamp << " s"
                << std::endl;
    }
  }

  void printStatistics() const {
    const auto& s = pipeline_.measurements().statistics();
    const auto& names = kKindNames;
    std::cout << "StateEstimatorBlock: measurements (received / duplicate / out of order / missed "
                 "/ invalid):";
    for (std::size_t i = 0; i < ce::kMeasurementKindCount; ++i) {
      std::cout << "  " << names[i] << " " << s.received[i] << "/" << s.duplicates[i] << "/"
                << s.out_of_order[i] << "/" << s.missed[i] << "/" << s.invalid[i];
    }
    std::cout << "; held motor updates " << s.synthetic_holds << ", motor messages without encoder "
              << s.motor_without_encoder << ", skipped " << pipeline_.skipped()
              << ", gated specific force " << pipeline_.gatedSpecificForce() << " (IMU "
              << pipeline_.gatedImuSpecificForce() << ")"
              << "; encoder updates with left / right track slip " << pipeline_.slipLeft() << " / "
              << pipeline_.slipRight() << "; update time mean / max "
              << 1e3 * (updates_ > 0 ? update_time_sum_ / static_cast<double>(updates_) : 0.0)
              << " / " << 1e3 * update_time_max_ << " ms" << std::endl;
  }

  void publishDiagnostics() {
    if (!has_diagnostics_output_) {
      return;
    }
    auto output = diagnostics_output_.write_access();
    crawler_estimator_msgs::msg::EstimatorDiagnostics& message = output.value();
    message.header.stamp = secondsToStamp(pipeline_.state().stamp);
    message.header.frame_id = base_frame_;

    const ce::SlipEstimate& slip = pipeline_.slipEstimate();
    message.slip.stamp = secondsToStamp(slip.stamp);
    message.slip.left_probability = slip.left_probability;
    message.slip.right_probability = slip.right_probability;
    message.slip.left_velocity_mean = slip.left_velocity_mean;
    message.slip.right_velocity_mean = slip.right_velocity_mean;
    message.slip.left_velocity_variance = slip.left_velocity_variance;
    message.slip.right_velocity_variance = slip.right_velocity_variance;
    message.slip.source = static_cast<std::uint8_t>(slip.source);

    const ce::SlipDetector* detector = pipeline_.slipDetector();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    message.slip_yaw_residual = detector ? detector->status().yaw_residual : nan;
    message.slip_accel_sigma = detector ? detector->status().accel_sigma : nan;

    const auto& s = pipeline_.measurements().statistics();
    message.measurement_kinds.assign(std::begin(kKindNames), std::end(kKindNames));
    message.received.assign(s.received.begin(), s.received.end());
    message.duplicates.assign(s.duplicates.begin(), s.duplicates.end());
    message.out_of_order.assign(s.out_of_order.begin(), s.out_of_order.end());
    message.missed.assign(s.missed.begin(), s.missed.end());
    message.invalid.assign(s.invalid.begin(), s.invalid.end());
    message.held_motor_updates = s.synthetic_holds;
    message.hold_current_pauses = s.hold_current_pauses;

    message.skipped = pipeline_.skipped();
    message.gated_specific_force = pipeline_.gatedSpecificForce();
    message.gated_imu_specific_force = pipeline_.gatedImuSpecificForce();
    message.slip_left_updates = pipeline_.slipLeft();
    message.slip_right_updates = pipeline_.slipRight();
    message.dropped_for_slip = pipeline_.droppedForSlip();

    const ce::ContextEstimator& context = pipeline_.context();
    message.context_turn_ratio = context.turnRatio();
    message.context_turning_current = context.turningCurrent();
    message.context_turning_time = context.turningTime();
    message.context_out_of_range = context.outOfRange();
    message.turn_slide_along = pipeline_.turnSlide().along;
    message.turn_slide_across = pipeline_.turnSlide().across;

    message.too_old = pipeline_.tooOld();
    message.repeated = pipeline_.repeated();
    if (const ce::DelayDistributionProvider* provider = pipeline_.delayProvider()) {
      const ce::TimingStatistics& timing = provider->statistics();
      message.delay_predictions = timing.predictions;
      message.delay_lattice = timing.lattice;
      message.delay_encoder_clock = timing.encoder_clock;
      message.delay_hypotheses_mean =
          timing.predictions > 0 ? static_cast<double>(timing.hypotheses) / timing.predictions
                                 : 0.0;
    }
    message.delay_probability_beyond_lag = pipeline_.backend().probabilityBeyondLag();
    const Eigen::VectorXd offsets = pipeline_.timeOffsets();
    const Eigen::VectorXd offset_std = pipeline_.timeOffsetStd();
    message.time_offsets.assign(offsets.data(), offsets.data() + offsets.size());
    message.time_offset_std.assign(offset_std.data(), offset_std.data() + offset_std.size());
    message.update_time_mean =
        updates_ > 0 ? update_time_sum_ / static_cast<double>(updates_) : 0.0;
    message.update_time_max = update_time_max_;

    const Eigen::Vector3d& bias = pipeline_.imuAccelerometerBias();
    message.imu_accel_bias.x = bias.x();
    message.imu_accel_bias.y = bias.y();
    message.imu_accel_bias.z = bias.z();
  }

  void publishState() {
    const ce::PlanarHullState& planar = pipeline_.state();
    const ce::SpatialState spatial = ce::toSpatialState(planar, pipeline_.setup().hull_reference);
    auto output = state_output_.write_access();
    nav_msgs::msg::Odometry& message = output.value();

    message.header.stamp = secondsToStamp(spatial.stamp);
    message.header.frame_id = world_frame_;
    message.child_frame_id = base_frame_;

    message.pose.pose.position.x = spatial.position_world.x();
    message.pose.pose.position.y = spatial.position_world.y();
    message.pose.pose.position.z = spatial.position_world.z();
    message.pose.pose.orientation.w = spatial.orientation_world_body.w();
    message.pose.pose.orientation.x = spatial.orientation_world_body.x();
    message.pose.pose.orientation.y = spatial.orientation_world_body.y();
    message.pose.pose.orientation.z = spatial.orientation_world_body.z();

    message.twist.twist.linear.x = spatial.linear_velocity_body.x();
    message.twist.twist.linear.y = spatial.linear_velocity_body.y();
    message.twist.twist.linear.z = spatial.linear_velocity_body.z();
    message.twist.twist.angular.x = spatial.angular_velocity_body.x();
    message.twist.twist.angular.y = spatial.angular_velocity_body.y();
    message.twist.twist.angular.z = spatial.angular_velocity_body.z();

    // Row-major 6x6, the same order as SpatialState.
    for (int row = 0; row < 6; ++row) {
      for (int col = 0; col < 6; ++col) {
        message.pose.covariance[6 * row + col] = spatial.pose_covariance(row, col);
        message.twist.covariance[6 * row + col] = spatial.twist_covariance(row, col);
      }
    }
  }

  // The planar state in the hull plane frame (x, y in the plate, yaw about its normal), as the
  // simulator's /truth/odom: for consumers that work in the plate, such as the motion controller.
  void publishHullState() {
    if (!has_hull_state_output_) {
      return;
    }
    const ce::PlanarHullState& planar = pipeline_.state();
    auto output = hull_state_output_.write_access();
    nav_msgs::msg::Odometry& message = output.value();

    message.header.stamp = secondsToStamp(planar.stamp);
    message.header.frame_id = hull_frame_;
    message.child_frame_id = base_frame_;

    message.pose.pose.position.x = planar.xHull();
    message.pose.pose.position.y = planar.yHull();
    message.pose.pose.position.z = 0.0;
    message.pose.pose.orientation.w = std::cos(0.5 * planar.yawHull());
    message.pose.pose.orientation.x = 0.0;
    message.pose.pose.orientation.y = 0.0;
    message.pose.pose.orientation.z = std::sin(0.5 * planar.yawHull());

    message.twist.twist.linear.x = planar.forwardVelocity();
    message.twist.twist.linear.y = 0.0;
    message.twist.twist.linear.z = 0.0;
    message.twist.twist.angular.x = 0.0;
    message.twist.twist.angular.y = 0.0;
    message.twist.twist.angular.z = planar.yawRate();

    // Row-major 6x6 (x, y, z, roll, pitch, yaw): only x, y, yaw and v_x, w_z are states.
    message.pose.covariance.fill(0.0);
    message.twist.covariance.fill(0.0);
    const std::array<std::pair<int, int>, 3> pose_states{
        {{0, ce::kXHull}, {1, ce::kYHull}, {5, ce::kYawHull}}};
    for (const auto& [row, row_state] : pose_states) {
      for (const auto& [col, col_state] : pose_states) {
        message.pose.covariance[6 * row + col] = planar.covariance(row_state, col_state);
      }
    }
    message.twist.covariance[0] = planar.covariance(ce::kForwardVelocity, ce::kForwardVelocity);
    message.twist.covariance[35] = planar.covariance(ce::kYawRate, ce::kYawRate);
  }

  bpe::TypedConsumer<scn_msgs::msg::CrawlerAngularVelocity> gyro_input_;
  bpe::TypedConsumer<scn_msgs::msg::CrawlerAcceleration> imu_accel_input_;
  std::array<bpe::TypedConsumer<crawler_estimator_msgs::msg::MotorStatusWindow>, 2>
      motor_inputs_; // motor 1, 2
  bpe::TypedConsumer<scn_msgs::msg::CrawlerInclination> inclinometer_input_;
  bpe::TypedConsumer<scn_msgs::msg::CrawlerAcceleration> specific_force_input_;
  bpe::TypedProducer<nav_msgs::msg::Odometry> state_output_;
  bpe::TypedProducer<nav_msgs::msg::Odometry> hull_state_output_;
  bool has_hull_state_output_{false};
  bpe::TypedProducer<crawler_estimator_msgs::msg::EstimatorDiagnostics> diagnostics_output_;
  bool has_diagnostics_output_{false};

  // Measurement kind names, in MeasurementKind order.
  static constexpr const char* kKindNames[ce::kMeasurementKindCount] = {
      "gyro", "motor", "inclinometer", "specific_force", "imu_accel"};

  ce::EstimatorSetup setup_;
  ce::EstimatorPipeline pipeline_;
  std::uint64_t updates_{0};
  double update_time_sum_{0.0}; // [s]
  double update_time_max_{0.0}; // [s]
  bool reported_left_{false};
  bool reported_right_{false};

  bool has_inclinometer_input_{false};
  bool has_specific_force_input_{false};
  bool has_imu_accel_input_{false};
  std::array<std::uint64_t, 2> last_motor_index_{
      0, 0}; // running number of the last message taken, per motor
  ce::TrackSide motor1_side_{ce::TrackSide::kRight};
  ce::GatewayObservationAdapter adapter_;
  ce::GatewayObservationBatch batch_;

  std::string world_frame_{"world"};
  std::string base_frame_{"base_link"};
  std::string hull_frame_{"hull"};
};

} // namespace crawler_estimator_plugins

PLUGINLIB_EXPORT_CLASS(crawler_estimator_plugins::StateEstimatorBlock, bpe::IBlockPlugin)