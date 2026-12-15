// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/process_model.hpp"

namespace crawler_estimator
{

// Power law of a turn slide coefficient in the context: C (1 - turn ratio)^a X^b.
struct ContextLaw
{
    double scale{0.0};      // C [m/rad]
    double ratio_exponent{0.0};   // a
    double current_exponent{0.0}; // b
};

// Contact context from turning (M10.2): the turn ratio rho = yaw rate * B_geometric / (v_R - v_L) and the turning
// current X = differential current * force per current * efficiency / (m g) (~ k mu N / (m g) * L / (4 B)), as
// forgetting averages over turning samples without slip. Both rise or fall with the hull's friction; the turn slide
// coefficients follow from them (laws fitted on randomized physics, doc 14.0.1).
struct ContextConfig
{
    bool enabled{false};
    bool apply{true};                       // false: estimate only, keep the configured turn slide
    double geometric_track_separation{0.30};  // [m]
    double force_per_current{62.5};         // [N/A] at the track: torque constant * gear ratio / sprocket radius
    double efficiency{0.73};                // nominal gear efficiency
    double mass{15.0};                      // [kg] with payload
    double gravity{9.81};                   // [m/s^2]
    double min_track_difference{0.1};       // [m/s] |v_R - v_L| of a turning sample
    double max_mean_speed{0.05};            // [m/s] |v_R + v_L| / 2 of a turning sample (in place)
    double max_yaw_acceleration{0.3};       // [rad/s^2]
    double memory{60.0};                    // [s] of turning: forgetting time constant
    double min_turning{2.0};                // [s] of turning before the context is used
    ContextLaw along;
    ContextLaw across;
    double ratio_range[2]{0.2, 0.8};        // trained inputs; outside: clamped and counted out of range
    double current_range[2]{0.05, 1.0};
    // Scale of turn_slide_std: before the context is ready (the configured coefficients, for any hull) and with
    // inputs outside the trained ranges.
    double unready_noise_scale{1.0};
    double out_of_range_noise_scale{1.0};
};

ContextConfig parseContextConfig(const YAML::Node& node);

class ContextEstimator
{
public:
    explicit ContextEstimator(const ContextConfig& config = {});

    // One encoder update: track speeds [m/s], forward-positive currents [A], yaw rate [rad/s] of the state.
    void observe(double stamp, double left_speed, double right_speed, double left_current, double right_current,
                 double yaw_rate, bool slipping);

    // Turn slide from the context; before min_turning the configured one, with its noise scale (unchanged when
    // not applied).
    TurnSlide turnSlide(const TurnSlide& configured) const;

    bool ready() const { return turning_time_ >= config_.min_turning; }
    double turnRatio() const;
    double turningCurrent() const;
    double turningTime() const { return turning_time_; }
    // The latest output used inputs outside the trained ranges.
    bool outOfRange() const;
    const ContextConfig& config() const { return config_; }

private:
    ContextConfig config_;
    double ratio_numerator_{0.0};    // sum w B r dv
    double ratio_denominator_{0.0};  // sum w dv^2
    double current_sum_{0.0};        // sum w X
    double weight_sum_{0.0};
    double turning_time_{0.0};       // effective [s], forgotten like the sums
    std::optional<double> last_stamp_;
    std::optional<double> last_yaw_rate_;
};

} // namespace crawler_estimator
