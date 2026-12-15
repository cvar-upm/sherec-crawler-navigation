// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Offline replay: simulator CSV output -> estimator pipeline -> estimate CSV (no ROS).
//
//   crawler_estimator_replay --config estimator.yaml --data sim_out/ --out estimate.csv
//
// By default the estimator gets what it gets on the robot: the scn_msgs observations as
// crawler_sim_node publishes them (gateway time in whole ms, no gateway sequence, motors reported
// on a change). The gateway sequence of the CSV only joins the observations with the simulator
// truth. --gateway-raw replays the raw gateway output.

#include <algorithm>
#include <chrono>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/estimator_pipeline.hpp"
#include "crawler_estimator_core/gateway_observation_adapter.hpp"
#include "crawler_estimator_core/timing_features.hpp"

namespace ce = crawler_estimator;

namespace {

// CSV file with a header line.
class CsvTable {
public:
  explicit CsvTable(const std::string& path) {
    std::ifstream file(path);
    if (!file)
      throw std::runtime_error("cannot open " + path);
    std::string line;
    std::getline(file, line);
    const std::vector<std::string> header = split(line);
    for (std::size_t i = 0; i < header.size(); ++i)
      columns_[header[i]] = i;
    while (std::getline(file, line)) {
      if (!line.empty())
        rows_.push_back(split(line));
    }
    path_ = path;
  }

  std::size_t size() const {
    return rows_.size();
  }
  bool has(const std::string& column) const {
    return columns_.count(column) > 0;
  }
  const std::string& text(std::size_t row, const std::string& column) const {
    const auto it = columns_.find(column);
    if (it == columns_.end())
      throw std::runtime_error(path_ + ": no column " + column);
    return rows_.at(row).at(it->second);
  }
  double number(std::size_t row, const std::string& column) const {
    return std::stod(text(row, column));
  }
  std::uint64_t integer(std::size_t row, const std::string& column) const {
    return std::stoull(text(row, column));
  }
  bool flag(std::size_t row, const std::string& column) const {
    return text(row, column) != "0";
  }

private:
  static std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> cells;
    std::stringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ','))
      cells.push_back(cell);
    return cells;
  }

  std::string path_;
  std::map<std::string, std::size_t> columns_;
  std::vector<std::vector<std::string>> rows_;
};

using RawSample = std::variant<ce::RawVector3Sample, ce::RawMotorStatus, ce::RawInclination>;

struct Event {
  std::uint64_t sequence{0};
  std::int64_t stamp_raw{0}; // gateway timestamp in its integer units (0.1 ms)
  double arrival{ce::MeasurementManager::kUnknownTime}; // host arrival, if the CSV has it
  enum class Vector { kGyro, kImuAccel, kInclinometerAccel };
  Vector vector{Vector::kGyro}; // which sensor a RawVector3Sample comes from
  RawSample sample;
  // Motor status: filtered current [mA], power and logic voltage [mV] per track (0 = left); only
  // for deciding when a receiver reports a motor.
  std::array<std::array<std::int32_t, 3>, 2> motor_extra{};
};

// Host arrival time, NaN if the CSV has none.
double arrival(const CsvTable& table, std::size_t row) {
  return table.has("arrival") ? table.number(row, "arrival") : ce::MeasurementManager::kUnknownTime;
}

std::vector<Event> readEvents(const std::string& directory) {
  std::vector<Event> events;

  const CsvTable imu(directory + "/obs_imu.csv");
  for (std::size_t i = 0; i < imu.size(); ++i) {
    const auto vector =
        imu.text(i, "channel") == "gyro" ? Event::Vector::kGyro : Event::Vector::kImuAccel;
    ce::RawVector3Sample sample;
    sample.stamp = imu.number(i, "stamp");
    sample.sequence = imu.integer(i, "seq");
    sample.vector = Eigen::Vector3d(imu.number(i, "x"), imu.number(i, "y"), imu.number(i, "z"));
    events.push_back(
        {sample.sequence, std::stoll(imu.text(i, "stamp_raw")), arrival(imu, i), vector, sample});
  }

  const CsvTable motor(directory + "/obs_motor_status.csv");
  for (std::size_t i = 0; i < motor.size(); ++i) {
    auto channel = [&](const std::string& side) {
      ce::RawMotorChannel result;
      result.encoder_valid = motor.flag(i, "enc_valid_" + side);
      result.encoder_fresh = motor.flag(i, "enc_fresh_" + side);
      result.velocity_rpm = motor.number(i, "rpm_" + side);
      if (motor.has("counts_" + side))
        result.position = std::stoll(motor.text(i, "counts_" + side));
      result.current_valid = motor.flag(i, "cur_valid_" + side);
      result.current_fresh = motor.flag(i, "cur_fresh_" + side);
      result.current = motor.number(i, "current_" + side);
      return result;
    };
    ce::RawMotorStatus status;
    status.stamp = motor.number(i, "stamp");
    status.sequence = motor.integer(i, "seq");
    status.left = channel("l");
    status.right = channel("r");
    Event event{status.sequence,
                std::stoll(motor.text(i, "stamp_raw")),
                arrival(motor, i),
                Event::Vector::kGyro,
                status};
    const auto milli = [](double value) {
      return static_cast<std::int32_t>(std::lround(value * 1000.0));
    };
    for (const auto& [k, side] : {std::pair<std::size_t, const char*>{0, "l"}, {1, "r"}}) {
      const std::string s = side;
      if (motor.has("current_filt_" + s)) {
        event.motor_extra[k] = {milli(motor.number(i, "current_filt_" + s)),
                                milli(motor.number(i, "v_power_" + s)),
                                milli(motor.number(i, "v_logic_" + s))};
      }
    }
    events.push_back(event);
  }

  const CsvTable angles(directory + "/obs_inclinometer.csv");
  for (std::size_t i = 0; i < angles.size(); ++i) {
    ce::RawInclination sample;
    sample.stamp = angles.number(i, "stamp");
    sample.sequence = angles.integer(i, "seq");
    sample.angle_x = angles.number(i, "angle_x");
    sample.angle_y = angles.number(i, "angle_y");
    sample.angle_z = angles.number(i, "angle_z");
    events.push_back({sample.sequence,
                      std::stoll(angles.text(i, "stamp_raw")),
                      arrival(angles, i),
                      Event::Vector::kGyro,
                      sample});
  }

  const CsvTable accel(directory + "/obs_inclinometer_accel.csv");
  for (std::size_t i = 0; i < accel.size(); ++i) {
    ce::RawVector3Sample sample;
    sample.stamp = accel.number(i, "stamp");
    sample.sequence = accel.integer(i, "seq");
    sample.vector =
        Eigen::Vector3d(accel.number(i, "x"), accel.number(i, "y"), accel.number(i, "z"));
    events.push_back({sample.sequence,
                      std::stoll(accel.text(i, "stamp_raw")),
                      arrival(accel, i),
                      Event::Vector::kInclinometerAccel,
                      sample});
  }

  // Gateway output order.
  std::stable_sort(events.begin(), events.end(), [](const Event& lhs, const Event& rhs) {
    return lhs.sequence < rhs.sequence;
  });
  return events;
}

// Adapter sequence -> gateway sequence of the CSV, for the truth.
using SequenceMap = std::map<std::uint64_t, std::uint64_t>;

// Ablation of the scn_msgs observations (evaluation only): each flag puts back one property of the
// raw gateway output, to tell which of the differences changes the estimate.
struct ObservationAblation {
  bool gateway_sequence{false}; // the gateway output counter instead of the adapter's numbering
  bool every_frame{false};      // report both motors in every gateway frame, not only on a change
  bool gateway_flags{false}; // the TPDO valid/fresh flags of the gateway instead of "reported now"
  bool exact_values{false};  // the simulator's rpm and current instead of whole rpm and mA
  bool exact_stamp{
      false}; // the CSV's gateway stamp instead of whole ms (differs with ideal timing only)
};

// The scn_msgs observations of the gateway output, as crawler_sim_node publishes them and the
// estimator block reads them: gateway time in whole ms; per motor a report only when its int32
// ticks or whole rpm changed (motor 1 first), current in whole mA; numbered by
// GatewayObservationAdapter. `dropped` gets the gateway sequences of the motor outputs the receiver
// does not report.
std::vector<Event> toObservations(const std::vector<Event>& gateway,
                                  ce::TrackSide motor1_side,
                                  bool report_on_any,
                                  SequenceMap& sequences,
                                  std::vector<std::uint64_t>& dropped,
                                  const ObservationAblation& ablation) {
  const ce::TrackSide motor2_side =
      motor1_side == ce::TrackSide::kLeft ? ce::TrackSide::kRight : ce::TrackSide::kLeft;
  ce::GatewayObservationAdapter adapter;
  // Last reported ticks, rpm, current, filtered current, power and logic voltage; 0 = left.
  std::array<std::optional<std::array<std::int32_t, 6>>, 2> last;
  std::vector<Event> events;
  for (const Event& event : gateway) {
    const auto ms = static_cast<std::uint64_t>(std::max<std::int64_t>(0, event.stamp_raw)) / 10;
    Event out = event;
    if (const auto* vector = std::get_if<ce::RawVector3Sample>(&event.sample)) {
      out.sample = adapter.vector(ms, vector->vector);
    } else if (const auto* angles = std::get_if<ce::RawInclination>(&event.sample)) {
      out.sample = adapter.inclination(
          ms, Eigen::Vector3d(angles->angle_x, angles->angle_y, angles->angle_z));
    } else {
      const auto& status = std::get<ce::RawMotorStatus>(event.sample);
      std::vector<ce::GatewayMotorReport> reports;
      for (const ce::TrackSide side : {motor1_side, motor2_side}) {
        const bool left = side == ce::TrackSide::kLeft;
        const ce::RawMotorChannel& channel = left ? status.left : status.right;
        if (!channel.encoder_valid)
          continue;
        if (!channel.position) {
          throw std::runtime_error(
              "obs_motor_status.csv has no encoder counts: replay with --gateway-raw");
        }
        const auto ticks = static_cast<std::int32_t>(static_cast<std::uint32_t>(*channel.position));
        const auto rpm = static_cast<std::int32_t>(std::lround(channel.velocity_rpm));
        const auto current_ma = static_cast<std::int32_t>(std::lround(channel.current * 1000.0));
        const auto& extra = event.motor_extra[left ? 0 : 1];
        const std::array<std::int32_t, 6> values{ticks,
                                                 rpm,
                                                 report_on_any ? current_ma : 0,
                                                 report_on_any ? extra[0] : 0,
                                                 report_on_any ? extra[1] : 0,
                                                 report_on_any ? extra[2] : 0};
        auto& previous = last[left ? 0 : 1];
        if (!ablation.every_frame && previous && *previous == values)
          continue;
        previous = values;
        ce::GatewayMotorReport report;
        report.side = side;
        report.gateway_timestamp_ms = ms;
        report.ticks = ticks;
        report.velocity_rpm = ablation.exact_values ? channel.velocity_rpm : rpm;
        report.current =
            ablation.exact_values ? channel.current : 1.0e-3 * static_cast<double>(current_ma);
        report.arrival = event.arrival;
        reports.push_back(report);
      }
      const std::vector<ce::GatewayMotorStatus> statuses = adapter.motors(reports);
      if (statuses.empty()) { // nothing changed: the receiver publishes nothing
        dropped.push_back(event.sequence);
        continue;
      }
      ce::RawMotorStatus observed =
          statuses.front().status; // the reports of one frame make one status
      if (ablation.gateway_flags) {
        for (const auto side : {&ce::RawMotorStatus::left, &ce::RawMotorStatus::right}) {
          (observed.*side).encoder_valid = (status.*side).encoder_valid;
          (observed.*side).encoder_fresh = (status.*side).encoder_fresh;
          (observed.*side).current_valid = (status.*side).current_valid;
          (observed.*side).current_fresh = (status.*side).current_fresh;
        }
      }
      out.sample = observed;
    }
    out.sequence = ablation.gateway_sequence ? event.sequence : adapter.lastSequence();
    const double stamp = std::visit([](const auto& sample) { return sample.stamp; }, event.sample);
    std::visit(
        [&](auto& sample) {
          sample.sequence = out.sequence;
          if (ablation.exact_stamp)
            sample.stamp = stamp;
        },
        out.sample);
    sequences[out.sequence] = event.sequence;
    events.push_back(std::move(out));
  }
  return events;
}

// Oracle slip estimator from the simulator truth: labels, or true slip velocities.
class TruthSlipOracle : public ce::SlipEstimator {
public:
  enum class Mode { kLabels, kVelocity };

  TruthSlipOracle(const std::string& truth_path, Mode mode, double unknown_velocity_std)
    : mode_(mode), unknown_variance_(unknown_velocity_std * unknown_velocity_std) {
    const CsvTable truth(truth_path);
    for (std::size_t i = 0; i < truth.size(); ++i) {
      t_.push_back(truth.number(i, "t"));
      slip_l_.push_back(truth.flag(i, "label_slip_l"));
      slip_r_.push_back(truth.flag(i, "label_slip_r"));
      velocity_l_.push_back(truth.number(i, "slip_velocity_l"));
      velocity_r_.push_back(truth.number(i, "slip_velocity_r"));
    }
    if (t_.empty())
      throw std::runtime_error(truth_path + ": no rows");
  }

  // Encoder sampling times, when the timing oracle gives them.
  void observe(const ce::ManagedMeasurement& measurement, const ce::PlanarHullState&) override {
    if (measurement.kind() == ce::MeasurementKind::kMotorEncoder) {
      sample_times_ = measurement.time.track_samples;
    }
  }

  // Each track's slip at its sampling time if known, else at the stamp.
  ce::SlipEstimate estimate(double stamp, const ce::PlanarHullState&) override {
    const auto row = [this](double t) {
      const auto it = std::upper_bound(t_.begin(), t_.end(), t);
      return it == t_.begin() ? std::size_t{0} : static_cast<std::size_t>(it - t_.begin()) - 1;
    };
    const auto first = [this](double t) {
      return static_cast<std::size_t>(std::lower_bound(t_.begin(), t_.end(), t - kEncoderPeriod) -
                                      t_.begin());
    };
    const auto time = [stamp](const std::optional<ce::OracleSample>& sample) {
      return sample && std::isfinite(sample->stamp) ? std::min(sample->stamp, stamp) : stamp;
    };
    const double t_l = time(sample_times_[0]);
    const double t_r = time(sample_times_[1]);
    const std::size_t l = row(t_l);
    const std::size_t r = row(t_r);
    ce::SlipEstimate estimate;
    estimate.stamp = stamp;
    estimate.left_probability = slip_l_[l] ? 1.0 : 0.0;
    estimate.right_probability = slip_r_[r] ? 1.0 : 0.0;
    if (mode_ == Mode::kLabels) {
      estimate.source = ce::SlipSource::kOracleLabels;
      estimate.left_velocity_variance = slip_l_[l] ? unknown_variance_ : 0.0;
      estimate.right_velocity_variance = slip_r_[r] ? unknown_variance_ : 0.0;
    } else {
      estimate.source = ce::SlipSource::kOracleVelocity;
      estimate.left_velocity_mean = velocity_l_[l];
      estimate.right_velocity_mean = velocity_r_[r];
      estimate.left_velocity_variance = squaredRange(velocity_l_, first(t_l), l);
      estimate.right_velocity_variance = squaredRange(velocity_r_, first(t_r), r);
    }
    sample_times_ = {};
    return estimate;
  }

private:
  static constexpr double kEncoderPeriod = 0.1; // [s] encoder TPDO check period

  // (max - min)^2 of values[from..to].
  static double squaredRange(const std::vector<double>& values, std::size_t from, std::size_t to) {
    if (from > to)
      return 0.0;
    const auto [low, high] = std::minmax_element(values.begin() + from, values.begin() + to + 1);
    return (*high - *low) * (*high - *low);
  }

public:
private:
  Mode mode_;
  double unknown_variance_;
  std::vector<double> t_, velocity_l_, velocity_r_;
  std::vector<bool> slip_l_, slip_r_;
  std::array<std::optional<ce::OracleSample>, 2> sample_times_{};
};

// Sampling times from the simulator timing truth, by gateway sequence and channel; or only the
// sample ids.
class TruthTimingOracle : public ce::TimingOracle {
public:
  // `sequences` maps the replayed sequences to the gateway's; null when they are the gateway's.
  TruthTimingOracle(const std::string& path,
                    bool ids_only,
                    std::shared_ptr<const SequenceMap> sequences)
    : sequences_(std::move(sequences)) {
    const CsvTable timing(path);
    for (std::size_t i = 0; i < timing.size(); ++i) {
      ce::OracleSample sample;
      sample.stamp = ids_only ? std::numeric_limits<double>::quiet_NaN() : timing.number(i, "t_s");
      sample.id = timing.integer(i, "measurement_id");
      samples_[{timing.integer(i, "gateway_seq"), timing.text(i, "channel")}] = sample;
    }
  }

  void annotate(ce::ManagedMeasurement& measurement) const override {
    if (measurement.origin != ce::MeasurementOrigin::kSensor)
      return;
    if (measurement.kind() == ce::MeasurementKind::kMotorEncoder) {
      measurement.time.track_samples[0] = find(measurement.sequence, "motor_encoder_l");
      measurement.time.track_samples[1] = find(measurement.sequence, "motor_encoder_r");
    } else {
      measurement.time.sample = find(measurement.sequence, channel(measurement.kind()));
    }
  }

  std::uint64_t found() const {
    return found_;
  }
  std::uint64_t missing() const {
    return missing_;
  }

  std::uint64_t gatewaySequence(std::uint64_t sequence) const {
    if (!sequences_)
      return sequence;
    const auto it = sequences_->find(sequence);
    return it == sequences_->end() ? 0 : it->second;
  }

  std::optional<ce::OracleSample> lookup(std::uint64_t sequence, const std::string& channel) const {
    return lookupGateway(gatewaySequence(sequence), channel);
  }

  std::optional<ce::OracleSample> lookupGateway(std::uint64_t gateway_sequence,
                                                const std::string& channel) const {
    const auto it = samples_.find({gateway_sequence, channel});
    if (it == samples_.end())
      return std::nullopt;
    return it->second;
  }

  static const char* channel(ce::MeasurementKind kind) {
    switch (kind) {
      case ce::MeasurementKind::kGyroscope:
        return "gyro";
      case ce::MeasurementKind::kImuSpecificForce:
        return "accel";
      case ce::MeasurementKind::kInclinometer:
        return "inclinometer";
      case ce::MeasurementKind::kSpecificForce:
        return "inclinometer_accel";
      case ce::MeasurementKind::kMotorEncoder:
        break;
    }
    return "";
  }

private:
  std::optional<ce::OracleSample> find(std::uint64_t sequence, const std::string& channel) const {
    const std::optional<ce::OracleSample> sample = lookup(sequence, channel);
    ++(sample ? found_ : missing_);
    return sample;
  }

  std::shared_ptr<const SequenceMap> sequences_;
  std::map<std::pair<std::uint64_t, std::string>, ce::OracleSample> samples_;
  mutable std::uint64_t found_{0};
  mutable std::uint64_t missing_{0};
};

// Per measurement (per track of a motor message): the true delay and whether it is a new sample
// (timing truth), with the delay model's PDF and online sample identity.
class DelayReport {
public:
  static constexpr double kNearWidth = 0.001; // [s] resolution of the log score

  // `dropped`: gateway sequences of the motor outputs the observations leave out (ascending). The
  // encoder samples they delivered count as seen, so a later delivery of one (the other track of a
  // reported output) is not taken for a new sample: the estimator cannot see it as one either.
  DelayReport(const std::string& path,
              std::shared_ptr<const TruthTimingOracle> truth,
              std::vector<std::uint64_t> dropped)
    : file_(std::fopen(path.c_str(), "w")), truth_(std::move(truth)), dropped_(std::move(dropped)) {
    if (!file_)
      throw std::runtime_error("cannot write " + path);
    std::fprintf(
        file_,
        "gateway_seq,channel,stamp,true_delay,new_sample,online_new,"
        "pdf_mean,pdf_std,pdf_q05,pdf_q95,pdf_crps,pdf_q025,pdf_q25,pdf_q75,pdf_q975,pdf_pit,"
        "pdf_near,pdf_hypotheses");
    // Timing features of the delay model (when it exports them), prefixed f_.
    for (const std::string& name : ce::TimingFeatures::names())
      std::fprintf(file_, ",f_%s", name.c_str());
    std::fprintf(file_, "\n");
  }
  ~DelayReport() {
    std::fclose(file_);
  }
  DelayReport(const DelayReport&) = delete;
  DelayReport& operator=(const DelayReport&) = delete;

  void observe(const ce::ManagedMeasurement& measurement) {
    if (measurement.origin != ce::MeasurementOrigin::kSensor)
      return;
    const std::uint64_t gateway_sequence = truth_->gatewaySequence(measurement.sequence);
    for (; next_dropped_ < dropped_.size() && dropped_[next_dropped_] < gateway_sequence;
         ++next_dropped_) {
      for (const char* channel : {"motor_encoder_l", "motor_encoder_r"}) {
        if (const auto sample = truth_->lookupGateway(dropped_[next_dropped_], channel)) {
          seen_[channel].insert(sample->id);
        }
      }
    }
    const ce::MeasurementTime& time = measurement.time;
    if (measurement.kind() == ce::MeasurementKind::kMotorEncoder) {
      row(measurement,
          "motor_encoder_l",
          time.track_sample_ids[0],
          time.track_delays[0].get(),
          time.track_timing_features[0]);
      row(measurement,
          "motor_encoder_r",
          time.track_sample_ids[1],
          time.track_delays[1].get(),
          time.track_timing_features[1]);
    } else {
      row(measurement,
          TruthTimingOracle::channel(measurement.kind()),
          time.sample_id,
          time.delay.get(),
          time.timing_features);
    }
  }

private:
  void row(const ce::ManagedMeasurement& measurement,
           const std::string& channel,
           const std::optional<std::uint64_t>& online_id,
           const ce::DiscreteDelayDistribution* pdf,
           const std::vector<double>& features) {
    const std::optional<ce::OracleSample> truth = truth_->lookup(measurement.sequence, channel);
    if (!truth)
      return;
    const bool new_sample = seen_[channel].insert(truth->id).second;
    const double delay = measurement.time.gateway_stamp - truth->stamp;

    std::string online_new;
    if (online_id) {
      auto& last = last_online_[channel];
      online_new = !last || *online_id > *last ? "1" : "0";
      last = online_id;
    }
    std::fprintf(file_,
                 "%llu,%s,%.6f,%.6f,%d,%s,",
                 static_cast<unsigned long long>(truth_->gatewaySequence(measurement.sequence)),
                 channel.c_str(),
                 measurement.time.gateway_stamp,
                 delay,
                 new_sample ? 1 : 0,
                 online_new.c_str());
    if (pdf) {
      std::fprintf(file_,
                   "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6g,%zu",
                   pdf->mean(),
                   pdf->standardDeviation(),
                   pdf->quantile(0.05),
                   pdf->quantile(0.95),
                   pdf->crps(delay),
                   pdf->quantile(0.025),
                   pdf->quantile(0.25),
                   pdf->quantile(0.75),
                   pdf->quantile(0.975),
                   pdf->cdf(delay),
                   pdf->probabilityNear(delay, kNearWidth),
                   pdf->hypotheses().size());
    } else {
      std::fprintf(file_, ",,,,,,,,,,,");
    }
    const std::size_t names = ce::TimingFeatures::names().size();
    for (std::size_t i = 0; i < names; ++i) {
      if (i < features.size() && std::isfinite(features[i]))
        std::fprintf(file_, ",%.6g", features[i]);
      else
        std::fprintf(file_, ",");
    }
    std::fprintf(file_, "\n");
  }

  std::FILE* file_;
  std::shared_ptr<const TruthTimingOracle> truth_;
  std::vector<std::uint64_t> dropped_;
  std::size_t next_dropped_{0};
  std::map<std::string, std::set<std::uint64_t>> seen_;
  std::map<std::string, std::optional<std::uint64_t>> last_online_;
};

// Merges `changes` into `config`: maps key by key, everything else replaced.
void merge(YAML::Node config, const YAML::Node& changes) {
  for (const auto& entry : changes) {
    const std::string key = entry.first.as<std::string>();
    if (entry.second.IsMap() && config[key] && config[key].IsMap())
      merge(config[key], entry.second);
    else
      config[key] = entry.second;
  }
}

YAML::Node blockConfig(const std::string& path, const std::string& block) {
  const YAML::Node root = YAML::LoadFile(path);
  for (const auto& entry : root["blocks"]) {
    if (entry["name"] && entry["name"].as<std::string>() == block)
      return entry["config"];
  }
  throw std::runtime_error(path + ": no block named " + block);
}

void usage() {
  std::cerr
      << "usage: crawler_estimator_replay --config estimator.yaml --data DIR --out FILE [--block "
         "NAME]\n"
         "                                [--slip-oracle labels|velocity [--truth FILE] | "
         "--no-slip-estimator]\n"
         "                                [--timing-oracle | --sample-ids] [--backend NAME] "
         "[--override YAML]\n"
         "                                [--delay-report FILE] [--gateway-raw]\n"
         "                                [--ablate-sequence] [--ablate-change-filter] "
         "[--ablate-fresh]\n"
         "                                [--ablate-quantization] [--ablate-stamp] "
         "[--motor-reports encoder|any]\n"
         "  --config       estimator yaml (BPE configuration with the state estimator block)\n"
         "  --data         output directory of crawler_sim_cli\n"
         "  --out          estimate CSV to write\n"
         "  --block        name of the state estimator block (default: state_estimator)\n"
         "  --slip-oracle  labels | velocity: slip from the simulator truth\n"
         "  --truth        truth CSV for the oracle (default: DIR/truth_state.csv)\n"
         "  --no-slip-estimator  no slip estimator, also when the config enables one\n"
         "  --slip-estimator     none | detector | filter: overrides slip_estimator of the config\n"
         "  --timing-oracle      sampling times from DIR/truth_timing.csv\n"
         "  --sample-ids         only the sample ids from DIR/truth_timing.csv (no sampling "
         "times)\n"
         "  --backend            sequential_ekf | fixed_lag: overrides estimator_backend\n"
         "  --delay-report       CSV per measurement: true delay and new sample "
         "(DIR/truth_timing.csv),\n"
         "                       PDF and online sample identity of the delay model\n"
         "  --gateway-raw        the raw gateway output (gateway sequence, 0.1 ms stamps, combined "
         "motor\n"
         "                       status) instead of the scn_msgs observations\n"
         "  --motor-reports      encoder: a motor is reported when its ticks or rpm changed (the "
         "receiver\n"
         "                       today, default); any: also when its currents or voltages changed\n"
         "  --ablate-sequence    (evaluation) scn_msgs, but with the gateway output counter\n"
         "  --ablate-change-filter  (evaluation) scn_msgs, but both motors in every gateway frame\n"
         "  --ablate-fresh       (evaluation) scn_msgs, but with the gateway's TPDO valid/fresh "
         "flags\n"
         "  --ablate-quantization  (evaluation) scn_msgs, but with the exact rpm and current\n"
         "  --ablate-stamp       (evaluation) scn_msgs, but with the CSV's gateway stamp, not "
         "whole ms\n"
         "  --override           yaml map merged into the block config, may be repeated,\n"
         "                       e.g. '{delay_model: {type: static, pdf_file: pdf.yaml}}'\n";
}

} // namespace

int main(int argc, char** argv) {
  std::string config_path, data_dir, out_path, block = "state_estimator", oracle, truth_path,
                                               slip_estimator, backend;
  std::vector<std::string> overrides;
  std::string delay_report_path;
  bool no_slip_estimator = false;
  bool timing_oracle = false;
  bool sample_ids = false;
  bool gateway_raw = false;
  ObservationAblation ablation;
  bool report_on_any = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--no-slip-estimator") {
      no_slip_estimator = true;
      continue;
    }
    if (arg == "--gateway-raw") {
      gateway_raw = true;
      continue;
    }
    if (arg == "--ablate-sequence" || arg == "--ablate-change-filter" || arg == "--ablate-fresh" ||
        arg == "--ablate-quantization" || arg == "--ablate-stamp") {
      (arg == "--ablate-sequence"        ? ablation.gateway_sequence
       : arg == "--ablate-change-filter" ? ablation.every_frame
       : arg == "--ablate-fresh"         ? ablation.gateway_flags
       : arg == "--ablate-quantization"  ? ablation.exact_values
                                         : ablation.exact_stamp) = true;
      continue;
    }
    if (arg == "--timing-oracle" || arg == "--sample-ids") {
      (arg == "--timing-oracle" ? timing_oracle : sample_ids) = true;
      continue;
    }
    if (i + 1 >= argc) {
      usage();
      return 2;
    }
    if (arg == "--motor-reports") {
      const std::string mode = argv[++i];
      if (mode != "encoder" && mode != "any") {
        usage();
        return 2;
      }
      report_on_any = mode == "any";
    } else if (arg == "--config")
      config_path = argv[++i];
    else if (arg == "--data")
      data_dir = argv[++i];
    else if (arg == "--out")
      out_path = argv[++i];
    else if (arg == "--block")
      block = argv[++i];
    else if (arg == "--slip-oracle")
      oracle = argv[++i];
    else if (arg == "--truth")
      truth_path = argv[++i];
    else if (arg == "--slip-estimator")
      slip_estimator = argv[++i];
    else if (arg == "--backend")
      backend = argv[++i];
    else if (arg == "--override")
      overrides.push_back(argv[++i]);
    else if (arg == "--delay-report")
      delay_report_path = argv[++i];
    else {
      usage();
      return 2;
    }
  }
  if (config_path.empty() || data_dir.empty() || out_path.empty() ||
      !(oracle.empty() || oracle == "none" || oracle == "labels" || oracle == "velocity") ||
      (no_slip_estimator && !(oracle.empty() || oracle == "none")) ||
      (timing_oracle && sample_ids)) {
    usage();
    return 2;
  }
  if (truth_path.empty())
    truth_path = data_dir + "/truth_state.csv";

  try {
    YAML::Node block_config = blockConfig(config_path, block);
    if (!slip_estimator.empty())
      block_config["slip_estimator"] = slip_estimator;
    if (!backend.empty())
      block_config["estimator_backend"] = backend;
    for (const std::string& changes : overrides)
      merge(block_config, YAML::Load(changes));
    const std::size_t slash = config_path.find_last_of('/');
    const ce::EstimatorSetup setup = ce::parseEstimatorSetup(
        block_config, slash == std::string::npos ? "." : config_path.substr(0, slash));
    ce::EstimatorPipeline pipeline(setup);
    if (no_slip_estimator) {
      pipeline.setSlipEstimator(nullptr);
    } else if (oracle == "labels" || oracle == "velocity") {
      pipeline.setSlipEstimator(std::make_shared<TruthSlipOracle>(
          truth_path,
          oracle == "labels" ? TruthSlipOracle::Mode::kLabels : TruthSlipOracle::Mode::kVelocity,
          setup.slip_detector.unknown_slip_velocity_std));
    }
    std::vector<Event> events = readEvents(data_dir);
    std::shared_ptr<SequenceMap> sequences;
    std::vector<std::uint64_t> dropped;
    if (!gateway_raw) {
      const std::string motor1_side =
          block_config["motor1_side"] ? block_config["motor1_side"].as<std::string>() : "right";
      sequences = std::make_shared<SequenceMap>();
      events = toObservations(events,
                              motor1_side == "left" ? ce::TrackSide::kLeft : ce::TrackSide::kRight,
                              report_on_any,
                              *sequences,
                              dropped,
                              ablation);
    }
    std::shared_ptr<TruthTimingOracle> timing;
    if (timing_oracle || sample_ids) {
      timing = std::make_shared<TruthTimingOracle>(
          data_dir + "/truth_timing.csv", sample_ids, sequences);
      pipeline.setTimingOracle(timing);
    }
    std::shared_ptr<DelayReport> delay_report;
    if (!delay_report_path.empty()) {
      delay_report = std::make_shared<DelayReport>(
          delay_report_path,
          std::make_shared<TruthTimingOracle>(data_dir + "/truth_timing.csv", false, sequences),
          dropped);
      pipeline.setMeasurementObserver([delay_report](const ce::ManagedMeasurement& measurement) {
        delay_report->observe(measurement);
      });
    }
    const double speed_per_rpm =
        2.0 * ce::kPi / 60.0 * setup.kinematics.sprocket_radius / setup.kinematics.gear_ratio;

    std::FILE* out = std::fopen(out_path.c_str(), "w");
    if (out == nullptr)
      throw std::runtime_error("cannot open " + out_path);
    std::fprintf(out,
                 "t,x,y,yaw,v,a,r,gyro_bias,inclination,"
                 "std_x,std_y,std_yaw,std_v,std_a,std_r,std_gyro_bias,std_inclination,"
                 "cov_x_y,cov_x_yaw,cov_y_yaw,track_l,track_r,slip_l,slip_r,"
                 "slip_p_l,slip_p_r,slip_v_l,slip_v_r,slip_var_l,slip_var_r,slip_source,"
                 "slip_yaw_residual,slip_accel_sigma,"
                 "filter_p_grip,filter_p_left,filter_p_right,filter_p_both,filter_differential,"
                 "filter_common_change%s%s\n",
                 setup.fixed_lag.time_offsets.enabled || setup.time_offset_estimation.enabled
                     ? ",offset_incl,offset_l,offset_r,std_offset_incl,std_offset_l,std_offset_r"
                     : "",
                 setup.context.enabled ? ",context_turn_ratio,context_current,context_turning,"
                                         "context_out_of_range,slide_along,slide_across"
                                       : "");

    auto& manager = pipeline.measurements();
    std::uint64_t updates = 0;
    double update_time = 0.0, update_time_max = 0.0; // [s]
    for (const Event& event : events) {
      if (const auto* vector = std::get_if<ce::RawVector3Sample>(&event.sample)) {
        switch (event.vector) {
          case Event::Vector::kGyro:
            manager.addGyroscope(*vector, event.arrival);
            break;
          case Event::Vector::kImuAccel:
            manager.addImuAcceleration(*vector, event.arrival);
            break;
          case Event::Vector::kInclinometerAccel:
            manager.addInclinometerAcceleration(*vector, event.arrival);
            break;
        }
      } else if (const auto* status = std::get_if<ce::RawMotorStatus>(&event.sample)) {
        manager.addMotorStatus(*status, event.arrival);
      } else {
        manager.addInclination(std::get<ce::RawInclination>(event.sample), event.arrival);
      }
      const auto begin = std::chrono::steady_clock::now();
      const bool updated = pipeline.update();
      const double duration =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
      if (!updated)
        continue;
      ++updates;
      update_time += duration;
      update_time_max = std::max(update_time_max, duration);

      const ce::PlanarHullState& state = pipeline.state();
      const ce::StateVector& m = state.mean;
      const ce::StateCovariance& P = state.covariance;
      std::fprintf(out,
                   "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
                   state.stamp,
                   m[ce::kXHull],
                   m[ce::kYHull],
                   m[ce::kYawHull],
                   m[ce::kForwardVelocity],
                   m[ce::kForwardAcceleration],
                   m[ce::kYawRate],
                   m[ce::kGyroBiasZ],
                   m[ce::kHullInclination]);
      for (const int k : {ce::kXHull,
                          ce::kYHull,
                          ce::kYawHull,
                          ce::kForwardVelocity,
                          ce::kForwardAcceleration,
                          ce::kYawRate,
                          ce::kGyroBiasZ,
                          ce::kHullInclination}) {
        std::fprintf(out, ",%.6g", std::sqrt(std::max(0.0, P(k, k))));
      }
      const ce::SlipDetector* detector = pipeline.slipDetector();
      const double nan = std::numeric_limits<double>::quiet_NaN();
      const ce::SlipEstimate& slip = pipeline.slipEstimate();
      const ce::MotorEncoderMeasurement& encoder = pipeline.lastEncoderMeasurement();
      std::fprintf(out,
                   ",%.6g,%.6g,%.6g,%.6g,%.6g,%d,%d,%.3g,%.3g,%.6g,%.6g,%.6g,%.6g,%s,%.6g,%.6g",
                   P(ce::kXHull, ce::kYHull),
                   P(ce::kXHull, ce::kYawHull),
                   P(ce::kYHull, ce::kYawHull),
                   speed_per_rpm * encoder.left_rpm,
                   speed_per_rpm * encoder.right_rpm,
                   slip.leftSlipping(),
                   slip.rightSlipping(),
                   slip.left_probability,
                   slip.right_probability,
                   slip.left_velocity_mean,
                   slip.right_velocity_mean,
                   slip.left_velocity_variance,
                   slip.right_velocity_variance,
                   ce::toString(slip.source),
                   detector ? detector->status().yaw_residual : nan,
                   detector ? detector->status().accel_sigma : nan);
      // Slip filter: mode probabilities and measurements.
      if (const ce::SlipFilter* filter = pipeline.slipFilter()) {
        const auto& f = filter->status();
        std::fprintf(out,
                     ",%.4g,%.4g,%.4g,%.4g,%.6g,%.6g",
                     f.mode_probability[0],
                     f.mode_probability[1],
                     f.mode_probability[2],
                     f.mode_probability[3],
                     f.differential_measurement,
                     f.common_change_measurement);
      } else {
        std::fprintf(out, ",nan,nan,nan,nan,nan,nan");
      }
      // Time offsets.
      const Eigen::VectorXd offsets = pipeline.timeOffsets();
      const Eigen::VectorXd offset_std = pipeline.timeOffsetStd();
      for (Eigen::Index i = 0; i < offsets.size(); ++i)
        std::fprintf(out, ",%.6g", offsets[i]);
      for (Eigen::Index i = 0; i < offset_std.size(); ++i)
        std::fprintf(out, ",%.6g", offset_std[i]);
      // Contact context.
      if (setup.context.enabled) {
        const ce::ContextEstimator& context = pipeline.context();
        std::fprintf(out,
                     ",%.6g,%.6g,%.4g,%d,%.6g,%.6g",
                     context.turnRatio(),
                     context.turningCurrent(),
                     context.turningTime(),
                     context.outOfRange(),
                     pipeline.turnSlide().along,
                     pipeline.turnSlide().across);
      }
      std::fprintf(out, "\n");
    }
    std::fclose(out);

    const auto& s = manager.statistics();
    const auto with_arrival = std::count_if(
        events.begin(), events.end(), [](const Event& e) { return std::isfinite(e.arrival); });
    std::cerr << "replayed " << events.size() << (gateway_raw ? " raw gateway" : " scn_msgs")
              << " samples (" << with_arrival << " with arrival time)"
              << "; held motor updates " << s.synthetic_holds << ", skipped " << pipeline.skipped()
              << ", gated specific force " << pipeline.gatedSpecificForce() << " (IMU "
              << pipeline.gatedImuSpecificForce() << " of " << s.released[4] << ")"
              << ", invalid "
              << s.invalid[0] + s.invalid[1] + s.invalid[2] + s.invalid[3] + s.invalid[4]
              << ", hold paused by current " << s.hold_current_pauses << " (settled "
              << s.hold_current_settles << ")"
              << "; slip "
              << (no_slip_estimator                       ? "off"
                  : !(oracle.empty() || oracle == "none") ? "oracle " + oracle
                  : pipeline.slipDetector()               ? "detector"
                  : pipeline.slipFilter()                 ? "filter"
                                                          : "none")
              << ": encoder updates with left slip " << pipeline.slipLeft() << ", right slip "
              << pipeline.slipRight() << ", dropped " << pipeline.droppedForSlip();
    if (const ce::SlipFilter* filter = pipeline.slipFilter()) {
      std::cerr << " (filter: " << filter->status().late_samples << " late samples, "
                << filter->status().missing_oracle << " without oracle time)";
    }
    if (timing) {
      std::cerr << (sample_ids ? "; sample ids: " : "; timing oracle: ") << timing->found()
                << " samples found, " << timing->missing() << " missing";
    }
    std::cerr << "; too old " << pipeline.tooOld() << ", repeated " << pipeline.repeated()
              << "; delay probability beyond the lag " << pipeline.backend().probabilityBeyondLag();
    if (const ce::DelayDistributionProvider* provider = pipeline.delayProvider()) {
      const ce::TimingStatistics& t = provider->statistics();
      std::cerr << "; delay model: " << t.predictions << " predictions, " << t.lattice
                << " on the lattice, " << t.encoder_clock << " on the encoder clock, "
                << (t.predictions ? static_cast<double>(t.hypotheses) / t.predictions : 0.0)
                << " hypotheses";
    }
    std::cerr << "; update time mean " << 1e6 * (updates ? update_time / updates : 0.0)
              << " us, max " << 1e6 * update_time_max << " us" << std::endl;
  } catch (const std::exception& error) {
    std::cerr << "crawler_estimator_replay: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
