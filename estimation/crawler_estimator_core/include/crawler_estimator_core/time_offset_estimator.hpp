// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <deque>
#include <vector>

#include <Eigen/Core>

#include "crawler_estimator_core/measurements.hpp"
#include "crawler_estimator_core/motor_model.hpp"

namespace crawler_estimator
{

// Groups: inclinometer, left motor, right motor; offsets relative to the IMU.
constexpr std::size_t kOffsetGroupCount = 3;

struct TimeOffsetEstimatorConfig
{
    bool enabled{false};
    double window{8.0};          // [s] of data
    double range{0.06};          // [s] offsets searched in -range..range
    double step{0.001};          // [s] of the search grid
    double update_period{0.5};   // [s]
    std::array<double, kOffsetGroupCount> prior_std{0.02, 0.02, 0.02};  // [s]
};

// Time offsets of sensor groups relative to the IMU from the sensors themselves, outside the filter:
// true sampling time = estimated sampling time - offset.
// - inclinometer: its specific force (in-plane axes) against the IMU's at time - offset - filter_tau, the mean
//   of each axis over the window removed (accelerometer biases);
// - motor track: its speed change between two samples without slip against the integral of the IMU's forward
//   acceleration and the gyro's yaw rate change over the shifted interval, with a fitted acceleration bias.
// Over a grid of offsets: likelihood (residual sum of squares)^(-n/2) with a normal prior.
class TimeOffsetEstimator
{
public:
    TimeOffsetEstimator(const TimeOffsetEstimatorConfig& config, const MotorKinematics& kinematics,
                        double inclinometer_tau);

    // Inputs at their estimated sampling times, in about increasing time.
    void addImu(double time, const Eigen::Vector3d& specific_force, double forward_acceleration);
    void addGyro(double time, double yaw_rate);
    void addInclinometer(double time, const Eigen::Vector3d& specific_force);
    void addTrack(TrackSide side, double time, double speed, bool slipping);
    // Re-estimates once per update period.
    void update(double now);

    double offset(std::size_t group) const { return offsets_[group]; }
    double std(std::size_t group) const { return stds_[group]; }
    // Samples used by the last estimate of a group.
    int samples(std::size_t group) const { return samples_[group]; }

private:
    struct Imu
    {
        double time;
        Eigen::Vector3d force;
        double acceleration;
        double velocity;  // integral of the forward acceleration
    };
    struct Track
    {
        double time;
        double speed;
        bool slipping;
    };

    // Residual sums of squares over the grid; empty if there is too little data.
    std::vector<double> inclinometerCost(int& samples) const;
    std::vector<double> trackCost(std::size_t side, int& samples) const;
    void estimate(std::size_t group, const std::vector<double>& cost, int samples);
    // Interpolated IMU at a time; false outside the data.
    bool imuAt(double time, Imu& value) const;
    bool yawRateAt(double time, double& rate) const;
    void prune(double now);

    TimeOffsetEstimatorConfig config_;
    double half_track_{0.15};
    double inclinometer_tau_{0.0};
    std::deque<Imu> imu_;
    std::deque<std::pair<double, double>> gyro_;
    std::deque<std::pair<double, Eigen::Vector3d>> inclinometer_;
    std::array<std::deque<Track>, 2> tracks_;
    std::array<double, kOffsetGroupCount> offsets_{};
    std::array<double, kOffsetGroupCount> stds_{};
    std::array<int, kOffsetGroupCount> samples_{};
    double last_update_{-1.0e9};
};

} // namespace crawler_estimator
