// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Offline, faster-than-real-time crawler simulation. Writes truth and observable CSV files.
//
//   crawler_sim_cli -c default.yaml -c scenarios/wall_slide.yaml --seed 7 --out out/run1

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "crawler_sim_core/engine/simulation.hpp"
#include "crawler_sim_core/io/csv_sink.hpp"

using namespace crawler_sim;

namespace
{

class CountingSink : public SimulationSink
{
public:
  explicit CountingSink(SimulationSink& next) : next_(next) {}
  void onState(const StateTruth& s) override
  {
    ++states;
    slipping += s.labels.track_slip[0] || s.labels.track_slip[1] || s.labels.sliding;
    next_.onState(s);
  }
  void onImu(const ObsVector3& o) override { ++imu; next_.onImu(o); }
  void onInclination(const ObsInclination& o) override { ++incl; next_.onInclination(o); }
  void onInclinometerAccel(const ObsInclinometerAccel& o) override { ++incl_acc; next_.onInclinometerAccel(o); }
  void onMotorStatus(const ObsMotorStatus& o) override { ++motor; next_.onMotorStatus(o); }
  void onTiming(const TimingTruth& t) override
  {
    if (t.fresh) {
      stale += t.payload_stale;
      const double d = t.stamp - t.measurement->t_s;
      delay_sum += d;
      delay_max = std::max(delay_max, d);
      ++timed;
    }
    next_.onTiming(t);
  }

  uint64_t states{0}, slipping{0}, imu{0}, incl{0}, incl_acc{0}, motor{0}, timed{0}, stale{0};
  double delay_sum{0.0}, delay_max{0.0};

private:
  SimulationSink& next_;
};

void usage()
{
  std::printf(
      "usage: crawler_sim_cli [-c config.yaml]... [--seed N] [--duration T] [--out DIR]\n"
      "  -c FILE       configuration file; may be repeated, later files override earlier ones\n"
      "                (default: " CRAWLER_SIM_DEFAULT_CONFIG ")\n"
      "  --seed N      random seed (overrides simulation.seed)\n"
      "  --duration T  simulated time [s] (overrides simulation.duration)\n"
      "  --out DIR     output directory (default: ./sim_out)\n");
}

}  // namespace

int main(int argc, char** argv)
{
  std::vector<std::string> files;
  std::string out = "sim_out";
  long long seed = -1;
  double duration = -1.0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        usage();
        std::exit(2);
      }
      return argv[++i];
    };
    try {
      if (a == "-c" || a == "--config") files.push_back(next());
      else if (a == "--seed") seed = std::stoll(next());
      else if (a == "--duration") duration = std::stod(next());
      else if (a == "--out") out = next();
      else if (a == "-h" || a == "--help") { usage(); return 0; }
      else { usage(); return 2; }
    } catch (const std::logic_error&) {  // std::stoll / std::stod: not a number
      std::fprintf(stderr, "%s: invalid number '%s'\n", a.c_str(), argv[i]);
      return 2;
    }
  }
  if (files.empty()) {
    files.push_back(CRAWLER_SIM_DEFAULT_CONFIG);
  }

  SimConfig cfg;
  std::unique_ptr<CsvSink> csv;
  try {
    cfg = loadConfig(files);
    if (seed >= 0) cfg.seed = static_cast<uint64_t>(seed);
    if (duration > 0.0) cfg.duration = duration;
    csv = std::make_unique<CsvSink>(out);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }

  CountingSink sink(*csv);
  Simulation sim(cfg);
  sim.setSink(&sink);

  const auto w0 = std::chrono::steady_clock::now();
  sim.runUntil(cfg.duration);
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();

  const TruthSnapshot s = sim.snapshot();
  std::printf("simulated %.2f s in %.2f s wall (x%.1f real time), seed %llu\n", cfg.duration, wall,
              cfg.duration / wall, static_cast<unsigned long long>(cfg.seed));
  std::printf("final hull pose: x=%.3f y=%.3f yaw=%.1f deg\n", s.x, s.y, wrapAngle(s.psi) * kRadToDeg);
  std::printf("observable: %llu imu, %llu inclinometer angle, %llu inclinometer accel, %llu motor status messages\n",
              static_cast<unsigned long long>(sink.imu), static_cast<unsigned long long>(sink.incl),
              static_cast<unsigned long long>(sink.incl_acc), static_cast<unsigned long long>(sink.motor));
  if (sink.timed > 0) {
    std::printf("stamp - t_s: mean %.3f ms, max %.3f ms; stale content (gateway race) in %.1f %% of messages\n",
                1e3 * sink.delay_sum / sink.timed, 1e3 * sink.delay_max, 100.0 * sink.stale / sink.timed);
  }
  if (sim.bus()) {
    std::printf("CAN bus load: %.1f %%\n", 100.0 * sim.bus()->busLoad(cfg.duration));
  }
  std::printf("slip/slide in %.1f %% of truth samples\n",
              sink.states ? 100.0 * sink.slipping / sink.states : 0.0);
  std::printf("output written to %s/\n", out.c_str());
  return 0;
}
