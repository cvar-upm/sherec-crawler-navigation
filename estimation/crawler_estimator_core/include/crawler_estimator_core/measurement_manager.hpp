// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <type_traits>
#include <variant>
#include <vector>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/discrete_delay_distribution.hpp"
#include "crawler_estimator_core/measurements.hpp"

namespace crawler_estimator
{

// Measurement manager: raw gateway samples -> ordered estimator measurements.

// ---------------------------------------------------------------- raw inputs (gateway samples)

// Vector sample (gyro or accelerometer), sensor frame.
struct RawVector3Sample
{
    double stamp{0.0};              // gateway timestamp [s]
    std::uint64_t sequence{0};      // gateway output counter (shared by all streams)
    Eigen::Vector3d vector{Eigen::Vector3d::Zero()};
};

// Inclinometer angles [rad].
struct RawInclination
{
    double stamp{0.0};
    std::uint64_t sequence{0};
    double angle_x{0.0};
    double angle_y{0.0};
    double angle_z{0.0};
};

struct RawMotorChannel
{
    bool encoder_valid{false};      // the TPDO has arrived at least once
    bool encoder_fresh{false};      // the TPDO triggered this message
    double velocity_rpm{0.0};       // driver speed estimate, motor shaft
    bool current_valid{false};
    bool current_fresh{false};
    double current{0.0};            // [A]
    std::optional<std::int64_t> position;  // encoder counts, motor shaft (same sample as the speed)
};

struct RawMotorStatus
{
    double stamp{0.0};
    std::uint64_t sequence{0};
    RawMotorChannel left;
    RawMotorChannel right;
};

// ---------------------------------------------------------------- managed measurements

enum class MeasurementKind
{
    kGyroscope,
    kMotorEncoder,
    kInclinometer,
    kSpecificForce,
    kImuSpecificForce,
};
constexpr std::size_t kMeasurementKindCount = 5;

enum class MeasurementOrigin
{
    kSensor,          // from a sensor
    kSyntheticHold,   // held encoder speeds
};

// Physical sample behind a measurement (offline oracle only).
struct OracleSample
{
    double stamp{0.0};            // sampling time [s], NaN if only the id is given
    std::uint64_t id{0};          // sample id: equal ids = the same sample repeated
};

struct MeasurementTime
{
    double gateway_stamp{0.0};    // [s]
    double arrival_time{std::numeric_limits<double>::quiet_NaN()};  // host monotonic clock [s], NaN if unknown
    double effective_stamp{0.0};  // time it is applied at [s]

    // Offline oracle only. Empty in the real online estimator.
    std::optional<OracleSample> sample;                        // single-sensor measurements
    std::array<std::optional<OracleSample>, 2> track_samples;  // motor encoder: left, right

    // Online sample identity (delay model): equal ids = the same sample again. The oracle's ids come first.
    std::optional<std::uint64_t> sample_id;                       // single-sensor measurements
    std::array<std::optional<std::uint64_t>, 2> track_sample_ids;  // motor encoder: left, right

    // Delay prior (delay = gateway stamp - sampling time); empty without a delay model.
    std::shared_ptr<const DiscreteDelayDistribution> delay;                  // single-sensor measurements
    std::array<std::shared_ptr<const DiscreteDelayDistribution>, 2> track_delays;  // motor encoder: left, right
    // Timing features of the delay model (offline export only).
    std::vector<double> timing_features;
    std::array<std::vector<double>, 2> track_timing_features;
};

// One motor, forward positive.
struct MotorSideTelemetry
{
    double rpm{0.0};
    double current{0.0};          // [A]
    bool encoder_valid{false};
    bool encoder_fresh{false};
    bool current_valid{false};
    bool current_fresh{false};
    std::optional<std::int64_t> position;  // encoder counts, forward positive
    // A sample not seen before: counts or speed differ from the track's previous message (the gateway may
    // forward a sample before the message its TPDO triggers, and resend a stale one as fresh); before the
    // track's first fresh sample (the initial value), only a fresh one.
    bool encoder_new{false};
};

struct MotorTelemetry
{
    MeasurementTime time;
    std::uint64_t sequence{0};
    MotorSideTelemetry left;
    MotorSideTelemetry right;
};

// In MeasurementKind order: payload.index() is the kind.
using MeasurementPayload = std::variant<GyroscopeMeasurement, MotorEncoderMeasurement,
                                        InclinometerMeasurement, SpecificForceMeasurement,
                                        ImuSpecificForceMeasurement>;
static_assert(std::variant_size_v<MeasurementPayload> == kMeasurementKindCount);
static_assert(std::is_same_v<std::variant_alternative_t<static_cast<std::size_t>(MeasurementKind::kGyroscope),
                                                        MeasurementPayload>, GyroscopeMeasurement>);
static_assert(std::is_same_v<std::variant_alternative_t<static_cast<std::size_t>(MeasurementKind::kMotorEncoder),
                                                        MeasurementPayload>, MotorEncoderMeasurement>);
static_assert(std::is_same_v<std::variant_alternative_t<static_cast<std::size_t>(MeasurementKind::kInclinometer),
                                                        MeasurementPayload>, InclinometerMeasurement>);
static_assert(std::is_same_v<std::variant_alternative_t<static_cast<std::size_t>(MeasurementKind::kSpecificForce),
                                                        MeasurementPayload>, SpecificForceMeasurement>);
static_assert(std::is_same_v<std::variant_alternative_t<static_cast<std::size_t>(MeasurementKind::kImuSpecificForce),
                                                        MeasurementPayload>, ImuSpecificForceMeasurement>);

struct ManagedMeasurement
{
    MeasurementTime time;
    std::uint64_t sequence{0};
    MeasurementOrigin origin{MeasurementOrigin::kSensor};
    bool out_of_order{false};   // older than one already released
    bool duplicate{false};      // same sequence as the previous one of its stream
    bool repeated_values{false};  // raw values equal to the previous message of its stream (a resent sample)
    MeasurementPayload payload;
    std::optional<MotorTelemetry> motor_telemetry;  // motor encoder measurements only

    MeasurementKind kind() const { return static_cast<MeasurementKind>(payload.index()); }
    double stamp() const { return time.effective_stamp; }
};

// ---------------------------------------------------------------- configuration

struct MeasurementManagerConfig
{
    bool use_specific_force{false};     // inclinometer frame: specific force, else angles
    bool use_imu_accelerometer{false};

    // Sensor mountings R_BS (sensor -> body).
    Eigen::Matrix3d R_body_imu{Eigen::Matrix3d::Identity()};
    Eigen::Matrix3d R_body_inclinometer{Eigen::Matrix3d::Identity()};
    double left_motor_sign{1.0};
    double right_motor_sign{1.0};
    // Track speed: the driver's rpm, or the counts moved since the side's previous sample (a mean over whole
    // sample periods; the driver's rpm may lag its counts by an unknown phase).
    enum class MotorSpeedSource { kRpm, kCounts };
    MotorSpeedSource motor_speed_source{MotorSpeedSource::kRpm};
    double motor_counts_per_rev{16384.0};
    double motor_sample_period{0.1};        // [s] encoder TPDO period

    // Measurement noise.
    double gyro_std{0.002};                 // [rad/s]
    double motor_rpm_std{1.0};              // [rpm]
    double stale_rpm_std{500.0};            // [rpm] added to the non-triggering side
    double inclinometer_std{4.0e-4};        // [rad]
    double specific_force_std{4.0e-3};      // [m/s^2]
    double imu_accel_std{0.05};             // [m/s^2]

    // Held encoder update.
    double motor_hold_timeout{0.15};        // [s], 0 = off
    double motor_hold_period{0.02};         // [s]
    double motor_hold_current_change{0.0};  // [A] current change that pauses it, 0 = off
    // [s] the pause ends when every current stayed within motor_hold_current_change of one value this long (it
    // becomes the reference); 0 = only a new encoder sample ends it
    double motor_hold_current_settle{0.0};

    double history_window{0.5};             // [s]
};

// Rz(yaw) Ry(pitch) Rx(roll) from [roll, pitch, yaw] in degrees.
Eigen::Matrix3d mountingFromRpyDeg(const YAML::Node& rpy);

// Parses the `measurement_manager` yaml map.
MeasurementManagerConfig parseMeasurementManagerConfig(const YAML::Node& node);

// ---------------------------------------------------------------- manager

struct MeasurementManagerStatistics
{
    std::array<std::uint64_t, kMeasurementKindCount> received{};
    std::array<std::uint64_t, kMeasurementKindCount> released{};
    std::array<std::uint64_t, kMeasurementKindCount> duplicates{};
    std::array<std::uint64_t, kMeasurementKindCount> out_of_order{};
    std::array<std::uint64_t, kMeasurementKindCount> missed{};
    std::array<std::uint64_t, kMeasurementKindCount> invalid{};
    std::uint64_t motor_without_encoder{0};
    std::uint64_t synthetic_holds{0};
    std::uint64_t hold_current_pauses{0};
    std::uint64_t hold_current_settles{0};  // pauses ended by a settled current
    std::uint64_t ignored_inclinometer_frames{0};
    std::uint64_t ignored_imu_accelerometer{0};
};

class MeasurementManager
{
public:
    explicit MeasurementManager(const MeasurementManagerConfig& config = {});

    const MeasurementManagerConfig& config() const { return config_; }

    // Inputs.
    void addGyroscope(const RawVector3Sample& sample, double arrival_time = kUnknownTime);
    void addMotorStatus(const RawMotorStatus& status, double arrival_time = kUnknownTime);
    void addInclination(const RawInclination& sample, double arrival_time = kUnknownTime);
    void addInclinometerAcceleration(const RawVector3Sample& sample, double arrival_time = kUnknownTime);
    void addImuAcceleration(const RawVector3Sample& sample, double arrival_time = kUnknownTime);
    // Samples lost before the manager.
    void reportMissed(MeasurementKind kind, std::uint64_t count);

    // Pending measurements in order, plus a held encoder update when due.
    std::vector<ManagedMeasurement> takeReady();

    // Starts the held encoder update at standstill.
    void startMotorHold(double stamp);

    // Clears everything but the statistics.
    void reset();

    const std::deque<ManagedMeasurement>& history() const { return history_; }
    const std::deque<MotorTelemetry>& motorHistory() const { return motor_history_; }
    const MeasurementManagerStatistics& statistics() const { return statistics_; }

    static constexpr double kUnknownTime = std::numeric_limits<double>::quiet_NaN();

private:
    // Counts speed source: the speeds of the sides with a new sample.
    void settleHoldCurrent(const MotorTelemetry& telemetry, bool fresh_encoder);
    void countSpeeds(const MotorTelemetry& telemetry);
    // The side's speed for an encoder measurement [rpm].
    double speed(const MotorTelemetry& telemetry, std::size_t side) const;
    ManagedMeasurement make(MeasurementKind kind, double stamp, std::uint64_t sequence, double arrival_time);
    void rejectInvalid(MeasurementKind kind);
    // Sets repeated_values from the raw values of a sensor message.
    void markRepeat(ManagedMeasurement& measurement, const Eigen::Vector3d& values);
    void enqueue(ManagedMeasurement measurement);
    void appendHeldMotor(std::vector<ManagedMeasurement>& batch);
    void prune(double latest);

    MeasurementManagerConfig config_;
    struct Pending
    {
        ManagedMeasurement measurement;
        std::uint64_t insertion{0};
    };
    std::vector<Pending> pending_;
    std::uint64_t insertions_{0};
    std::deque<ManagedMeasurement> history_;
    std::deque<MotorTelemetry> motor_history_;
    MeasurementManagerStatistics statistics_;

    std::array<std::optional<std::uint64_t>, kMeasurementKindCount> last_sequence_{};
    std::array<std::optional<Eigen::Vector3d>, kMeasurementKindCount> last_values_{};
    std::array<std::optional<std::pair<std::int64_t, double>>, 2> last_encoder_{};  // counts, rpm, since a fresh one
    double last_released_stamp_{-std::numeric_limits<double>::infinity()};

    bool hold_started_{false};
    bool hold_valid_{false};
    double held_left_rpm_{0.0};
    double held_right_rpm_{0.0};
    // Counts speed source, per side: the previous new sample and the speed from it [rpm].
    struct CountSample
    {
        std::int64_t position;
        double stamp;
        double rpm;
    };
    std::array<std::optional<CountSample>, 2> count_samples_{};
    double last_encoder_stamp_{0.0};
    double last_motor_update_stamp_{0.0};
    std::array<std::optional<double>, 2> hold_reference_current_{};  // at the last encoder TPDO
    // Settling of a paused hold: per track the value the current stays near, and since when.
    std::array<std::optional<std::pair<double, double>>, 2> hold_settle_current_{};  // value, stamp
    bool hold_paused_by_current_{false};
};

} // namespace crawler_estimator
