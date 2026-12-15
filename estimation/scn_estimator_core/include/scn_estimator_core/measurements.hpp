// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Core>

namespace crawler_estimator
{

struct GyroscopeMeasurement
{
    double stamp{0.0};                  // [s]
    double angular_velocity_z{0.0};     // [rad/s] body z
    double variance{1.0e-4};
};

struct MotorEncoderMeasurement
{
    double stamp{0.0};
    double left_rpm{0.0};
    double right_rpm{0.0};

    double left_rpm_variance{1.0};      // [rpm^2]
    double right_rpm_variance{1.0};
};

enum class TrackSide
{
    kLeft,
    kRight,
};

// One track's speed, from one side of a motor encoder measurement.
struct TrackEncoderMeasurement
{
    double stamp{0.0};
    TrackSide side{TrackSide::kLeft};
    double track_velocity{0.0};         // [m/s]
    double variance{1.0e-4};            // [(m/s)^2]
};

struct InclinometerMeasurement
{
    double stamp{0.0};
    // Axis angles to the horizontal [rad]; their sines = gravity direction.
    double angle_x{0.0};
    double angle_y{0.0};
    double angle_z{1.5707963267948966};
    double direction_variance{1.0e-4};  // [rad^2]
};

// Inclinometer specific force, body frame.
struct SpecificForceMeasurement
{
    double stamp{0.0};
    Eigen::Vector3d specific_force{0.0, 0.0, 9.81};  // [m/s^2]
    // [(m/s^2)^2] per axis at rest
    double variance{1.6e-5};
};

// IMU accelerometer specific force, body frame.
struct ImuSpecificForceMeasurement : SpecificForceMeasurement
{
};

}