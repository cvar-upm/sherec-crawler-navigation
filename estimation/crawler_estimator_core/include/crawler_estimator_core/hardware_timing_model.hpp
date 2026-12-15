// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/delay_distribution_provider.hpp"
#include "crawler_estimator_core/discrete_delay_distribution.hpp"
#include "crawler_estimator_core/sample_identity.hpp"
#include "crawler_estimator_core/timing_features.hpp"

namespace crawler_estimator
{

// One delay component [s]: shift + (0 with probability `idle`, else constant a, uniform in [a, b] or gamma
// with mean a and std b).
struct DelayComponent
{
    enum class Type { kConstant, kUniform, kGamma };
    Type type{Type::kConstant};
    double a{0.0};
    double b{0.0};
    double idle{0.0};
    double shift{0.0};
};

// Timing of a channel: sampling -> periodic event (e.g. the MCU read) -> gateway stamp.
struct ChannelTiming
{
    double period{0.0};                    // [s] of the periodic event, 0 = not periodic
    std::vector<DelayComponent> age;       // sampling -> periodic event: not seen in the stamps
    std::vector<DelayComponent> transport; // periodic event -> gateway, without the stamp rounding
    double offset_std{0.0};                // [s] of the median transport between windows (load changes)
    double offset_walk{0.0};               // [s/sqrt(s)] its random walk
    // Motor: encoder counts per motor revolution (0 = no encoder clock) and the speed window [s].
    double counts_per_rev{0.0};
    double velocity_window{0.0};
};

// Channels: gyro, accel, inclinometer, inclinometer_accel, motor_encoder_l, motor_encoder_r.
constexpr std::size_t kTimingChannelCount = 6;
const char* timingChannelName(std::size_t channel);

struct HardwareTimingConfig
{
    double resolution{0.001};         // [s] of the delay PDFs
    double stamp_resolution{0.001};   // [s] the gateway floors its stamps to this
    double min_probability{1e-3};     // smaller hypotheses are dropped
    bool lattice{true};               // track the sampling lattice of periodic channels
    int lattice_window{50};           // samples
    bool imu_offset_only{false};      // offset_std of the IMU only (the others' offsets are estimated)
    bool encoder_clock{true};         // motor sampling intervals from the encoder counts
    bool export_features{false};      // TimingFeatures in the predictions (dataset export)
    std::array<ChannelTiming, kTimingChannelCount> channels;
};

// Parses a hardware timing file (calibrate_timing_model.py) and the options of the `delay_model` map.
HardwareTimingConfig parseHardwareTimingConfig(const YAML::Node& timing, const YAML::Node& options);

// Delay = age + transport (with the stamp rounding), each from the hardware, convolved on a fine grid.
// With the lattice: a periodic channel samples at phase + k period. With the phase at the median of the
// stamps over a window, the stamp's excess x over the lattice is observed, and the delay is
// x + median transport (+- offset_std) + age (+- half a stamp resolution of phase). Without a lock (the excess spreads over
// half a period: the sample index may be wrong) the delay is the hardware PDF alone.
// Encoder clock: a motor samples on its own period; the number of periods between two samples is its count
// change over its mean speed (the speeds lag by half the speed window), rounded. So the sample indices stay
// unambiguous even when the stamps jitter by more than half a period; the delay then follows as on the lattice.
// The chain breaks at low speed or when the count interval is far from a whole number of periods. It is used
// when the lattice is not locked.
class HardwareTimingModel final : public DelayDistributionProvider
{
public:
    explicit HardwareTimingModel(const HardwareTimingConfig& config);

    TimingPrediction predict(const TimingMetadata& metadata) override;

    // Without the lattice.
    std::shared_ptr<const DiscreteDelayDistribution> prior(std::size_t channel) const { return priors_[channel]; }
    // The last prediction used the lattice or the encoder clock.
    bool locked() const { return locked_; }
    bool onEncoderClock() const { return on_encoder_clock_; }
    const TimingPredictionDetails& details() const { return details_; }

    // Probabilities on a grid: p[i] at (offset + i) * step.
    struct Grid
    {
        int offset{0};
        std::vector<double> p;
    };

private:
    struct Lattice
    {
        std::deque<std::pair<std::int64_t, double>> samples;  // index, stamp
        double period{0.0};
    };

    struct EncoderClock
    {
        std::optional<std::int64_t> position;
        double rpm{0.0};
        double stamp{0.0};
        double time{0.0};                               // along the chain
        std::deque<std::pair<double, double>> samples;  // time along the chain, stamp
    };
    std::array<double, kTimingChannelCount> prior_medians_{};

    TimingPrediction predictTiming(const TimingMetadata& metadata);
    std::shared_ptr<const DiscreteDelayDistribution> latticeDelay(std::size_t channel, double excess) const;
    // Excess of the stamp over the encoder clock; empty without a chain long enough.
    std::optional<double> encoderClock(std::size_t channel, const TimingMetadata& metadata);

    HardwareTimingConfig config_;
    std::array<std::shared_ptr<const DiscreteDelayDistribution>, kTimingChannelCount> priors_;
    std::array<Grid, kTimingChannelCount> locked_offset_;  // median transport + age + phase, before the excess
    std::array<Lattice, kTimingChannelCount> lattices_;
    std::array<EncoderClock, 2> encoder_clocks_;
    SampleIdentity identity_;
    bool locked_{false};
    bool on_encoder_clock_{false};
    TimingPredictionDetails details_;
    std::optional<TimingFeatures> features_;
};

} // namespace crawler_estimator
