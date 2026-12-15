// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "crawler_estimator_core/estimator_backend.hpp"
#include "crawler_estimator_core/motor_model.hpp"
#include "crawler_estimator_core/process_model.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"

namespace crawler_estimator
{

// Time offsets of the delay model's PDFs, relative to the IMU: true delay = PDF delay + offset.
// Groups: inclinometer, left motor, right motor.
constexpr std::size_t kTimeOffsetCount = 3;
struct TimeOffsetConfig
{
    bool enabled{false};
    std::array<double, kTimeOffsetCount> prior_std{};  // [s]
    std::array<double, kTimeOffsetCount> walk_std{};   // [s/sqrt(s)] random walk
};

struct FixedLagConfig
{
    double clone_period{0.02};  // [s] between state clones
    int clones{10};             // lag >= clones x clone_period, kept by at most clones + 1 clones
    // Delay hypotheses in groups spanning at most this (in time order): one update per group at its mean time,
    // the group's time spread as measurement noise, the groups a mixture (the mixture of close hypotheses is
    // poor when the residual changes quickly with the time; a narrow core and wide tails keep their shape).
    // 0 = every hypothesis its own update.
    double collapse_span{0.0};  // [s]
    TimeOffsetConfig time_offsets;
};

// Fixed-lag estimator with stochastic cloning: the current state plus clones of past states.
// A measurement updates the state at its sampling time, interpolated between the neighbouring clones:
// - with a delay PDF: one update per delay hypothesis from the same prior, moment matched (Choi et al. 2012);
// - else at a known sampling time (offline oracle);
// - else at the current state, like the sequential EKF.
// With time offsets, a delay PDF of a non-IMU sensor is shifted by its group's offset, a state estimated
// from the consistency of the sensors (online temporal calibration).
class FixedLagEstimator final : public EstimatorBackend
{
public:
    FixedLagEstimator(const FixedLagConfig& config, const ProcessNoise& process_noise,
                      const MotorKinematics& kinematics, const SpecificForceParameters& specific_force,
                      double specific_force_gate, int specific_force_gate_patience,
                      const SpecificForceParameters& imu_specific_force, const TurnSlide& turn_slide = TurnSlide{});

    void reset(double stamp, const StateVector& mean, const StateCovariance& covariance) override;
    MeasurementResult process(const ManagedMeasurement& measurement) override;
    void zeroYawRate(double variance) override;
    void setTurnSlide(const TurnSlide& slide) override { turn_slide_ = slide; }
    const PlanarHullState& state() const override { return state_; }

    // Clone stamps, oldest first.
    const std::vector<double>& cloneStamps() const { return clone_stamps_; }
    // [current state, clones oldest first, time offsets].
    const Eigen::VectorXd& augmentedMean() const { return mean_; }
    const Eigen::MatrixXd& augmentedCovariance() const { return covariance_; }
    // Delay probability beyond the lag, summed over the measurements.
    double probabilityBeyondLag() const override { return probability_beyond_lag_; }
    // Time offsets [s] and their std; empty without them.
    Eigen::VectorXd timeOffsets() const override { return mean_.tail(offsets_); }
    Eigen::VectorXd timeOffsetStd() const override
    {
        return covariance_.bottomRightCorner(offsets_, offsets_).diagonal().cwiseSqrt();
    }

private:
    // State at a past time: blocks a and b, weight w on b; its rate of change along the clones.
    struct Placement
    {
        int a{0};
        int b{0};
        double w{0.0};
        StateVector mean{StateVector::Zero()};
        StateVector rate{StateVector::Zero()};
    };
    struct WeightedPlacement
    {
        Placement at;
        double probability{1.0};
        double time_variance{0.0};  // [s^2] of the hypotheses merged into it
    };
    // Sampling time hypothesis.
    struct Hypothesis
    {
        double stamp{0.0};
        double probability{1.0};
    };
    // Residual z - h(x), its Jacobian and noise at a state.
    struct Linearization
    {
        Eigen::VectorXd residual;
        Eigen::MatrixXd H;
        Eigen::MatrixXd R;
    };
    using MeasurementModel = std::function<Linearization(const StateVector&)>;

    void predict(double stamp);
    void addClone();
    void dropOldestClone();
    std::optional<Placement> place(double stamp) const;
    // Updates from the same prior at each placement, moment matched; false if gated. With an offset group,
    // the measurement time depends on that offset.
    bool update(const std::vector<WeightedPlacement>& placements, const MeasurementModel& model, bool wrap_yaw,
                int* gate_rejections = nullptr, int offset_group = -1);
    // Places the hypotheses within the lag and updates.
    MeasurementResult apply(const std::vector<Hypothesis>& hypotheses, const MeasurementModel& model,
                            bool wrap_yaw, int* gate_rejections = nullptr, int offset_group = -1);
    // End of the clones, start of the time offsets.
    Eigen::Index statesEnd() const { return mean_.size() - offsets_; }
    void normalizeHullSide();
    void refreshState();

    // Sampling time hypotheses; empty if the sample (oracle id, else online id) was applied before.
    std::optional<std::vector<Hypothesis>> hypotheses(const std::optional<OracleSample>& sample,
                                                      const std::optional<std::uint64_t>& online_id,
                                                      const DiscreteDelayDistribution* delay,
                                                      std::optional<std::uint64_t>& last_id,
                                                      double gateway_stamp, double offset = 0.0) const;
    // Offset group of a delay PDF of this measurement (track for motors); -1 = none.
    int offsetGroup(const ManagedMeasurement& measurement, std::size_t track = 0) const;
    double offset(int group) const { return group < 0 ? 0.0 : mean_[statesEnd() + group]; }
    MeasurementResult processMotor(const ManagedMeasurement& measurement, const MotorEncoderMeasurement& motor);

    FixedLagConfig config_;
    ProcessNoise process_noise_;
    TurnSlide turn_slide_;
    MotorModel motor_model_;
    SpecificForceModel specific_force_model_;
    double specific_force_gate_{0.0};
    int specific_force_gate_patience_{10};
    int specific_force_rejections_{0};
    SpecificForceModel imu_specific_force_model_;
    int imu_specific_force_rejections_{0};

    Eigen::VectorXd mean_;
    Eigen::MatrixXd covariance_;
    std::vector<double> clone_stamps_;
    PlanarHullState state_;
    bool initialized_{false};
    double probability_beyond_lag_{0.0};
    Eigen::Index offsets_{0};

    // Last applied sample id per measurement kind, and per track.
    std::array<std::optional<std::uint64_t>, kMeasurementKindCount> last_id_{};
    std::array<std::optional<std::uint64_t>, 2> last_track_id_{};
};

} // namespace crawler_estimator
