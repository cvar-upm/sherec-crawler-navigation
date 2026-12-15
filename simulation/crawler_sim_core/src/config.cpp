// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/engine/config.hpp"

#include <cmath>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace crawler_sim
{

namespace
{

// Positions (in the file being applied) of every value the loader read. Whatever is left
// afterwards is a key the loader does not know, usually a typo.
std::set<int>* g_read = nullptr;
// Problems found while applying one file; reported together.
std::vector<std::string>* g_errors = nullptr;

/// n[key] if present, and remember it as read.
YAML::Node child(const YAML::Node& n, const char* key)
{
  if (!n || !n.IsMap()) return YAML::Node();
  const YAML::Node v = n[key];
  if (v && g_read) g_read->insert(v.Mark().pos);
  return v;
}

template <typename T>
void get(const YAML::Node& n, const char* key, T& out)
{
  if (const auto v = child(n, key)) {
    out = v.as<T>();
  }
}

/// String option; anything outside `allowed` is an error.
void getChoice(const YAML::Node& n, const char* key, std::string& out, std::initializer_list<const char*> allowed)
{
  const auto v = child(n, key);
  if (!v) return;
  out = v.as<std::string>();
  std::string list;
  for (const char* a : allowed) {
    if (out == a) return;
    list += list.empty() ? a : std::string(" | ") + a;
  }
  const std::string msg = std::string(key) + " (line " + std::to_string(v.Mark().line + 1) + "): '" + out +
                          "', expected " + list;
  if (!g_errors) throw std::runtime_error(msg);
  g_errors->push_back(msg);
}

void getVec3(const YAML::Node& n, const char* key, Vec3& out)
{
  if (const auto node = child(n, key)) {
    const auto v = node.as<std::vector<double>>();
    if (v.size() != 3) throw std::runtime_error(std::string(key) + ": expected 3 values");
    out = Vec3(v[0], v[1], v[2]);
  }
}

void getVec2(const YAML::Node& n, const char* key, Vec2& out)
{
  if (const auto node = child(n, key)) {
    const auto v = node.as<std::vector<double>>();
    if (v.size() != 2) throw std::runtime_error(std::string(key) + ": expected 2 values");
    out = Vec2(v[0], v[1]);
  }
}

void getMounting(const YAML::Node& n, Mounting& m)
{
  if (!n) return;
  getVec3(n, "position", m.position);
  Vec3 rpy(kNaN, 0.0, 0.0);
  getVec3(n, "rpy_deg", rpy);
  if (!std::isnan(rpy.x())) {
    rpy *= kDegToRad;
    m.R_BS = (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
              Eigen::AngleAxisd(rpy.x(), Vec3::UnitX())).toRotationMatrix();
  }
}

/// A key that no longer exists because its meaning changed: an error instead of being ignored.
void rejectKey(const YAML::Node& n, const char* key, const std::string& why)
{
  const auto v = child(n, key);
  if (!v) return;
  const std::string msg = std::string(key) + " (line " + std::to_string(v.Mark().line + 1) + "): " + why;
  if (!g_errors) throw std::runtime_error(msg);
  g_errors->push_back(msg);
}

void getNoise(const YAML::Node& n, NoiseParams& p)
{
  if (!n) return;
  get(n, "noise_std", p.noise_std);
  get(n, "bias_std", p.bias_std);
  get(n, "bias_walk", p.bias_walk);
  get(n, "resolution", p.resolution);
  get(n, "range", p.range);
}

void getClock(const YAML::Node& n, ClockParams& c)
{
  if (!n) return;
  get(n, "offset", c.offset);
  get(n, "drift_ppm", c.drift_ppm);
  get(n, "jitter_std", c.jitter_std);
}

void getReadout(const YAML::Node& n, ReadoutParams& r)
{
  if (!n) return;
  get(n, "latency", r.latency);
  get(n, "jitter", r.jitter);
  get(n, "poll_period", r.poll_period);
}

void getCan(const YAML::Node& n, CanTxParams& c)
{
  if (!n) return;
  get(n, "id", c.id);
  get(n, "dlc", c.dlc);
}

void getStream(const YAML::Node& n, ImuConfig::Stream& s)
{
  if (!n) return;
  get(n, "enabled", s.enabled);
  get(n, "rate", s.rate);
  get(n, "phase", s.phase);
  getClock(n["clock"], s.clock);
  getCan(n["can"], s.can);
  getNoise(n["noise"], s.noise);
}

void getPdo(const YAML::Node& n, MotorPdoConfig& p)
{
  if (!n) return;
  get(n, "enabled", p.enabled);
  getCan(n["can"], p.can);
  get(n, "check_rate", p.check_rate);
  get(n, "on_change", p.on_change);
  get(n, "event_timer", p.event_timer);
  get(n, "inhibit_time", p.inhibit_time);
  get(n, "phase", p.phase);
}

/// A number of ticks, or a list of probabilities for 0, 1, 2, ... ticks.
void getTickProbs(const YAML::Node& n, const char* key, std::vector<double>& probs)
{
  const auto f = child(n, key);
  if (!f) return;
  if (f.IsSequence()) {
    probs = f.as<std::vector<double>>();
  } else {
    probs.assign(f.as<int>() + 1, 0.0);
    probs.back() = 1.0;
  }
}

void getRace(const YAML::Node& r, GatewayParams::Race& race)
{
  if (!r) return;
  std::string mode;
  getChoice(r, "mode", mode, {"none", "random", "od_cycle"});
  if (mode == "none") race.mode = GatewayParams::RaceMode::kNone;
  if (mode == "random") race.mode = GatewayParams::RaceMode::kRandom;
  if (mode == "od_cycle") race.mode = GatewayParams::RaceMode::kOdCycle;
  get(r, "probability", race.probability);
  get(r, "od_update_period", race.od_update_period);
  get(r, "stream_delay_min", race.stream_delay_min);
  get(r, "stream_delay_max", race.stream_delay_max);
}

void getMotorDriver(const YAML::Node& n, MotorDriverConfig& m)
{
  if (!n) return;
  get(n, "enabled", m.enabled);
  getClock(n["clock"], m.clock);
  get(n, "sample_rate", m.sample_rate);
  get(n, "phase", m.phase);
  get(n, "random_phase", m.random_phase);
  get(n, "tx_latency", m.tx_latency);
  get(n, "tx_jitter", m.tx_jitter);
  get(n, "can_tick_period", m.can_tick_period);
  getNoise(n["current_noise"], m.current_noise);
  get(n, "current_filter_tau", m.current_filter_tau);
  getNoise(n["voltage_noise"], m.voltage_noise);
  getNoise(n["logic_voltage_noise"], m.logic_voltage_noise);
  get(n, "logic_voltage", m.logic_voltage);
  get(n, "supply_resistance", m.supply_resistance);
  if (const auto p = n["pdo"]) {
    getPdo(p["encoder"], m.pdo[kPdoEncoder]);
    getPdo(p["current"], m.pdo[kPdoCurrent]);
    getPdo(p["voltage"], m.pdo[kPdoVoltage]);
  }
  if (const auto e = n["encoder"]) {
    get(e, "counts_per_rev", m.encoder.counts_per_rev);
    get(e, "velocity_window", m.encoder.velocity_window);
    get(e, "velocity_period", m.encoder.velocity_period);
    get(e, "velocity_phase", m.encoder.velocity_phase);
    get(e, "velocity_drift_ppm", m.encoder.velocity_drift_ppm);
    get(e, "rpm_resolution", m.encoder.rpm_resolution);
    get(e, "temperature", m.encoder.temperature);
    get(e, "temperature_noise", m.encoder.temperature_noise);
    get(e, "temperature_resolution", m.encoder.temperature_resolution);
    get(e, "invert", m.encoder.invert);
  }
}

void getContactProps(const YAML::Node& n, ContactProperties& p)
{
  if (!n) return;
  get(n, "mu_static", p.mu_static);
  get(n, "mu_kinetic", p.mu_kinetic);
  get(n, "adhesion_scale", p.adhesion_scale);
}

/// Appends "path" of every value under n that the loader did not read.
void collectUnread(const YAML::Node& n, const std::string& path, const std::set<int>& read,
                   std::vector<std::string>& out)
{
  if (n.IsMap()) {
    for (const auto& kv : n) {
      const std::string p = (path.empty() ? "" : path + ".") + kv.first.as<std::string>();
      const YAML::Node& v = kv.second;
      if (v.IsMap() || (v.IsSequence() && v.size() > 0 && v[0].IsMap())) {
        collectUnread(v, p, read, out);  // blocks: check what is inside
      } else if (!read.count(v.Mark().pos)) {
        out.push_back(p + " (line " + std::to_string(v.Mark().line + 1) + ")");
      }
    }
  } else if (n.IsSequence()) {
    for (std::size_t i = 0; i < n.size(); ++i) {
      collectUnread(n[i], path + "[" + std::to_string(i) + "]", read, out);
    }
  }
}

void apply(const YAML::Node& root, SimConfig& c)
{
  if (const auto n = root["simulation"]) {
    get(n, "seed", c.seed);
    get(n, "duration", c.duration);
    get(n, "max_step", c.max_step);
    get(n, "truth_rate", c.truth_rate);
  }

  if (const auto n = root["surface"]) {
    get(n, "inclination_deg", c.inclination_deg);
    get(n, "heading_deg", c.heading_deg);
    getVec3(n, "origin", c.surface_origin);
    getVec2(n, "size", c.surface_size);
    getContactProps(n["contact"], c.contact_base);
    get(n, "patch_edge", c.patch_edge);
    if (const auto patches = child(n, "patches")) {
      c.patches.clear();
      for (const auto& pn : patches) {
        ContactPatch p;
        p.props = c.contact_base;
        get(pn, "name", p.name);
        std::string shape = "rect";
        getChoice(pn, "shape", shape, {"rect", "circle"});
        p.shape = (shape == "circle") ? ContactPatch::Shape::kCircle : ContactPatch::Shape::kRect;
        getVec2(pn, "center", p.center);
        if (p.shape == ContactPatch::Shape::kCircle) {
          double radius = 1.0;
          get(pn, "radius", radius);
          p.size = Vec2(radius, radius);
        } else {
          getVec2(pn, "size", p.size);
        }
        p.edge = c.patch_edge;
        get(pn, "edge", p.edge);
        getContactProps(pn, p.props);
        c.patches.push_back(p);
      }
    }
  }

  get(root, "gravity", c.crawler.gravity);

  if (const auto n = root["vibration"]) {
    VibrationSource::Params& v = c.vibration;
    get(n, "enabled", v.enabled);
    get(n, "gain", v.gain);
    get(n, "exponent", v.exponent);
    getVec3(n, "axis_scale", v.axis_scale);
    get(n, "tau", v.tau);
  }

  if (const auto n = root["robot"]) {
    BodyParams& b = c.crawler.body;
    get(n, "mass", b.mass);
    get(n, "inertia_zz", b.inertia_zz);
    get(n, "com_height", b.com_height);
    get(n, "track_separation", b.track_separation);
    get(n, "track_contact_length", b.track_contact_length);
    get(n, "contact_segments", b.contact_segments);
    getVec3(n, "body_size", c.body_size);
    getVec3(n, "track_size", c.track_size);
    if (const auto p = n["initial_pose"]) {
      get(p, "x", c.initial_x);
      get(p, "y", c.initial_y);
      double yaw_deg = kNaN;
      get(p, "yaw_deg", yaw_deg);
      if (!std::isnan(yaw_deg)) c.initial_yaw = yaw_deg * kDegToRad;
    }
  }

  if (const auto n = root["motor"]) {
    MotorParams& m = c.crawler.motor;
    get(n, "gear_ratio", m.gear_ratio);
    get(n, "sprocket_radius", m.sprocket_radius);
    get(n, "rotor_inertia", m.rotor_inertia);
    get(n, "viscous_friction", m.viscous_friction);
    get(n, "coulomb_friction", m.coulomb_friction);
    get(n, "coulomb_velocity", m.coulomb_velocity);
    get(n, "torque_constant", m.torque_constant);
    get(n, "back_emf_constant", m.back_emf_constant);
    get(n, "winding_resistance", m.winding_resistance);
    get(n, "bus_voltage", m.bus_voltage);
    get(n, "current_limit", m.current_limit);
    get(n, "speed_kp", m.speed_kp);
    get(n, "speed_ki", m.speed_ki);
    get(n, "gear_efficiency", m.gear_efficiency);
  }

  if (const auto n = root["contact"]) {
    ContactParams& k = c.crawler.contact;
    get(n, "stribeck_velocity", k.stribeck_velocity);
    get(n, "sigma0", k.sigma0);
    get(n, "lateral_friction_ratio", k.lateral_friction_ratio);
    get(n, "sigma1", k.sigma1);
    get(n, "sigma2", k.sigma2);
    get(n, "adhesion_force", k.adhesion_force);
  }

  if (const auto n = root["drive"]) {
    get(n, "command_rate", c.drive.command_rate);
    get(n, "max_track_speed", c.drive.max_track_speed);
    get(n, "max_track_accel", c.drive.max_track_accel);
    get(n, "command_timeout", c.drive.command_timeout);
  }

  if (const auto n = root["slip_labels"]) {
    get(n, "track_slip_velocity", c.labels.track_slip_velocity);
    get(n, "lateral_slip_velocity", c.labels.lateral_slip_velocity);
    get(n, "slide_velocity", c.labels.slide_velocity);
  }

  if (const auto sensors = root["sensors"]) {
    if (const auto n = sensors["imu"]) {
      get(n, "enabled", c.imu.enabled);
      getMounting(n["mounting"], c.imu.mounting);
      getClock(n["clock"], c.imu.clock);
      get(n, "loop_rate", c.imu.loop_rate);
      get(n, "loop_phase", c.imu.loop_phase);
      get(n, "spi_read_time", c.imu.spi_read_time);
      std::string order;
      getChoice(n, "read_order", order, {"accel_first", "gyro_first"});
      if (!order.empty()) c.imu.accel_first = order == "accel_first";
      get(n, "can_tick_period", c.imu.can_tick_period);
      getTickProbs(n, "first_frame_delay_ticks", c.imu.first_frame_delay_probs);
      getTickProbs(n, "frame_spacing_ticks", c.imu.frame_spacing_probs);
      getStream(n["gyro"], c.imu.gyro);
      getStream(n["accel"], c.imu.accel);
    }
    if (const auto n = sensors["inclinometer"]) {
      InclinometerConfig& i = c.inclinometer;
      get(n, "enabled", i.enabled);
      getMounting(n["mounting"], i.model.mounting);
      getClock(n["clock"], i.clock);
      get(n, "internal_rate", i.internal_rate);
      get(n, "output_decimation", i.output_decimation);
      get(n, "phase", i.phase);
      get(n, "filter_tau", i.model.filter_tau);
      get(n, "include_linear_accel", i.model.include_linear_accel);
      rejectKey(n, "noise", "removed; the noise is now on the acceleration, use accel_noise [m/s^2]");
      getNoise(n["accel_noise"], i.model.accel_noise);
      get(n, "scale", i.model.scale);
      get(n, "angle_resolution", i.model.angle_resolution);
      get(n, "accel_resolution", i.model.accel_resolution);
      getReadout(n["readout"], i.readout);
      get(n, "alternate_delay", i.alternate_delay);
      get(n, "can_tick_period", i.can_tick_period);
      getCan(n["can"], i.can);
      if (const auto a = n["accel_frame"]) {
        get(a, "enabled", i.accel.enabled);
        getCan(a["can"], i.accel.can);
        get(a, "delay_min", i.accel.delay_min);
        get(a, "delay_max", i.accel.delay_max);
        rejectKey(a, "noise", "removed; both frames share sensors.inclinometer.accel_noise");
        get(a, "temperature", i.accel.temperature);
      }
    }
    if (const auto n = sensors["motors"]) {
      // `common` applies to both drivers; `left` / `right` override per side.
      for (auto& m : c.motors) getMotorDriver(n["common"], m);
      getMotorDriver(n["left"], c.motors[kLeft]);
      getMotorDriver(n["right"], c.motors[kRight]);
    }
  }

  if (const auto n = root["communication"]) {
    std::string mode;
    getChoice(n, "mode", mode, {"ideal", "can"});
    if (mode == "ideal") c.comm.mode = CommunicationConfig::Mode::kIdeal;
    if (mode == "can") c.comm.mode = CommunicationConfig::Mode::kCan;
    if (const auto b = n["can_bus"]) {
      get(b, "bitrate", c.comm.bus.bitrate);
      get(b, "error_probability", c.comm.bus.error_probability);
      std::string stuffing;
      getChoice(b, "stuffing", stuffing, {"none", "worst", "random"});
      if (stuffing == "none") c.comm.bus.stuffing = CanBusParams::Stuffing::kNone;
      if (stuffing == "worst") c.comm.bus.stuffing = CanBusParams::Stuffing::kWorst;
      if (stuffing == "random") c.comm.bus.stuffing = CanBusParams::Stuffing::kRandom;
      if (const auto bg = child(b, "background")) {
        c.comm.bus.background.clear();
        for (const auto& f : bg) {
          CanBusParams::Background x;
          get(f, "name", x.name);
          get(f, "id", x.id);
          get(f, "dlc", x.dlc);
          get(f, "period", x.period);
          get(f, "phase", x.phase);
          c.comm.bus.background.push_back(x);
        }
      }
    }
    if (const auto g = n["gateway"]) {
      GatewayParams& gp = c.comm.gateway;
      get(g, "processing_latency", gp.processing_latency);
      get(g, "processing_jitter", gp.processing_jitter);
      get(g, "timestamp_resolution", gp.timestamp_resolution);
      get(g, "timestamp_unit", gp.timestamp_unit);
      get(g, "report_fresh_flags", gp.report_fresh_flags);
      getClock(g["clock"], gp.clock);
      std::string mode_s;
      getChoice(g, "stamp_mode", mode_s, {"arrival", "batch"});
      if (mode_s == "arrival") gp.stamp_mode = GatewayParams::StampMode::kArrival;
      if (mode_s == "batch") gp.stamp_mode = GatewayParams::StampMode::kBatch;
      get(g, "batch_period", gp.batch_period);
      if (const auto r = g["race"]) {
        // Top-level keys apply to every source; imu / inclinometer / motor override them.
        for (auto& race : gp.race) getRace(r, race);
        getRace(r["imu"], gp.race[GatewayParams::kRaceImu]);
        getRace(r["inclinometer"], gp.race[GatewayParams::kRaceInclinometer]);
        getRace(r["motor"], gp.race[GatewayParams::kRaceMotor]);
      }
    }
  }

  if (const auto n = root["command"]) {
    get(n, "loop", c.command_loop);
    if (const auto segs = child(n, "segments")) {
      c.command.clear();
      for (const auto& s : segs) {
        CommandSegment seg;
        if (const auto f = child(s, "forward")) {
          seg.type = CommandSegment::Type::kForward;
          seg.distance = f.as<double>();
          seg.v = 0.2;
        } else if (const auto t = child(s, "turn")) {
          seg.type = CommandSegment::Type::kTurn;
          seg.angle = t.as<double>() * kDegToRad;
          seg.w = 0.4;
        } else if (const auto p = child(s, "pause")) {
          seg.duration = p.as<double>();
        }
        get(s, "duration", seg.duration);
        get(s, "v", seg.v);
        get(s, "w", seg.w);
        get(s, "timeout", seg.timeout);
        c.command.push_back(seg);
      }
    }
  }

  if (const auto evs = child(root, "events")) {
    c.events.clear();
    for (const auto& e : evs) {
      ScenarioEvent ev;
      get(e, "t", ev.t);
      if (const auto v = child(e, "adhesion_scale")) ev.adhesion_scale = v.as<double>();
      if (const auto v = child(e, "mu_scale")) ev.mu_scale = v.as<double>();
      if (const auto v = child(e, "inclination_deg")) ev.inclination_deg = v.as<double>();
      if (const auto v = child(e, "heading_deg")) ev.heading_deg = v.as<double>();
      c.events.push_back(ev);
    }
  }
}

}  // namespace

void applyConfig(const YAML::Node& root, SimConfig& c)
{
  std::set<int> read;
  std::vector<std::string> errors;
  g_read = &read;
  g_errors = &errors;
  try {
    apply(root, c);
  } catch (...) {
    g_read = nullptr;
    g_errors = nullptr;
    throw;
  }
  g_read = nullptr;
  g_errors = nullptr;

  std::vector<std::string> unread;
  collectUnread(root, "", read, unread);
  for (const auto& u : unread) errors.push_back("unknown key (typo?): " + u);
  if (!errors.empty()) {
    std::string msg = "configuration errors:";
    for (const auto& e : errors) msg += "\n  " + e;
    throw std::runtime_error(msg);
  }
}

namespace
{

/// Collects "key: reason" messages.
class Checker
{
public:
  explicit Checker(std::vector<std::string>& out) : out_(out) {}

  void fail(const std::string& key, const std::string& why) { out_.push_back(key + ": " + why); }

  void positive(const std::string& key, double v)
  {
    if (!(v > 0.0) || !std::isfinite(v)) fail(key, "must be > 0 (is " + num(v) + ")");
  }
  void nonNegative(const std::string& key, double v)
  {
    if (!(v >= 0.0) || !std::isfinite(v)) fail(key, "must be >= 0 (is " + num(v) + ")");
  }
  void range(const std::string& key, double v, double lo, double hi)
  {
    if (!(v >= lo && v <= hi)) fail(key, "must be in [" + num(lo) + ", " + num(hi) + "] (is " + num(v) + ")");
  }
  void minMax(const std::string& key_min, double lo, const std::string& key_max, double hi)
  {
    nonNegative(key_min, lo);
    if (hi < lo) fail(key_max, "must be >= " + key_min + " (" + num(hi) + " < " + num(lo) + ")");
  }

  void clock(const std::string& key, const ClockParams& c)
  {
    range(key + ".drift_ppm", c.drift_ppm, -1e4, 1e4);
    nonNegative(key + ".jitter_std", c.jitter_std);
  }
  void noise(const std::string& key, const NoiseParams& n)
  {
    nonNegative(key + ".noise_std", n.noise_std);
    nonNegative(key + ".bias_std", n.bias_std);
    nonNegative(key + ".bias_walk", n.bias_walk);
    nonNegative(key + ".resolution", n.resolution);
    nonNegative(key + ".range", n.range);
  }
  void tickProbs(const std::string& key, const std::vector<double>& p)
  {
    double sum = 0.0;
    bool negative = false;
    for (double x : p) {
      negative |= !(x >= 0.0);
      sum += x;
    }
    if (p.empty() || negative || std::abs(sum - 1.0) > 1e-3) {
      fail(key, "must be a number of ticks or probabilities >= 0 that sum to 1 (sum " + num(sum) + ")");
    }
  }

  /// CAN frame of a device; IDs must be 11-bit and unique on the bus.
  void can(const std::string& key, bool enabled, const CanTxParams& c)
  {
    if (!enabled) return;
    if (c.id > 0x7FF) fail(key + ".id", "must be an 11-bit CAN ID (<= 0x7FF)");
    if (c.dlc < 0 || c.dlc > 8) fail(key + ".dlc", "must be in [0, 8]");
    const auto [it, inserted] = ids_.emplace(c.id, key);
    if (!inserted) fail(key + ".id", "CAN ID " + hex(c.id) + " is already used by " + it->second);
  }

private:
  static std::string num(double v)
  {
    std::ostringstream s;
    s << v;
    return s.str();
  }
  static std::string hex(uint32_t v)
  {
    std::ostringstream s;
    s << "0x" << std::hex << std::uppercase << v;
    return s.str();
  }

  std::vector<std::string>& out_;
  std::map<uint32_t, std::string> ids_;
};

}  // namespace

std::vector<std::string> configErrors(const SimConfig& c)
{
  std::vector<std::string> errors;
  Checker k(errors);

  k.positive("simulation.duration", c.duration);
  k.positive("simulation.max_step", c.max_step);
  k.nonNegative("simulation.truth_rate", c.truth_rate);  // 0 = no ground-truth logging

  k.positive("surface.size[0]", c.surface_size.x());
  k.positive("surface.size[1]", c.surface_size.y());
  auto contact = [&](const std::string& key, const ContactProperties& p) {
    k.nonNegative(key + ".mu_static", p.mu_static);
    k.nonNegative(key + ".mu_kinetic", p.mu_kinetic);
    if (p.mu_kinetic > p.mu_static) k.fail(key + ".mu_kinetic", "must be <= mu_static");
    k.nonNegative(key + ".adhesion_scale", p.adhesion_scale);
  };
  contact("surface.contact", c.contact_base);
  for (std::size_t i = 0; i < c.patches.size(); ++i) {
    const std::string key = "surface.patches[" + std::to_string(i) + "]";
    k.positive(key + (c.patches[i].shape == ContactPatch::Shape::kCircle ? ".radius" : ".size[0]"),
               c.patches[i].size.x());
    k.positive(key + ".size[1]", c.patches[i].size.y());
    k.nonNegative(key + ".edge", c.patches[i].edge);
    contact(key, c.patches[i].props);
  }

  k.positive("gravity", c.crawler.gravity);
  if (c.vibration.enabled) {
    k.nonNegative("vibration.gain", c.vibration.gain);
    k.nonNegative("vibration.exponent", c.vibration.exponent);
    for (int i = 0; i < 3; ++i) {
      k.nonNegative("vibration.axis_scale[" + std::to_string(i) + "]", c.vibration.axis_scale[i]);
    }
    k.positive("vibration.tau", c.vibration.tau);
  }
  const BodyParams& b = c.crawler.body;
  k.positive("robot.mass", b.mass);
  k.positive("robot.inertia_zz", b.inertia_zz);
  k.nonNegative("robot.com_height", b.com_height);
  k.positive("robot.track_separation", b.track_separation);
  k.positive("robot.track_contact_length", b.track_contact_length);
  if (b.contact_segments < 1) k.fail("robot.contact_segments", "must be >= 1");

  const MotorParams& m = c.crawler.motor;
  k.positive("motor.gear_ratio", m.gear_ratio);
  k.positive("motor.sprocket_radius", m.sprocket_radius);
  k.positive("motor.rotor_inertia", m.rotor_inertia);
  k.nonNegative("motor.viscous_friction", m.viscous_friction);
  k.nonNegative("motor.coulomb_friction", m.coulomb_friction);
  k.positive("motor.coulomb_velocity", m.coulomb_velocity);
  k.positive("motor.torque_constant", m.torque_constant);
  k.nonNegative("motor.back_emf_constant", m.back_emf_constant);
  k.positive("motor.winding_resistance", m.winding_resistance);
  k.positive("motor.bus_voltage", m.bus_voltage);
  k.positive("motor.current_limit", m.current_limit);
  k.nonNegative("motor.speed_kp", m.speed_kp);
  k.nonNegative("motor.speed_ki", m.speed_ki);
  if (!(m.gear_efficiency > 0.0 && m.gear_efficiency <= 1.0)) k.fail("motor.gear_efficiency", "must be in (0, 1]");

  const ContactParams& ct = c.crawler.contact;
  k.positive("contact.stribeck_velocity", ct.stribeck_velocity);
  k.positive("contact.sigma0", ct.sigma0);
  k.positive("contact.lateral_friction_ratio", ct.lateral_friction_ratio);
  k.nonNegative("contact.sigma1", ct.sigma1);
  k.nonNegative("contact.sigma2", ct.sigma2);
  k.nonNegative("contact.adhesion_force", ct.adhesion_force);

  k.positive("drive.command_rate", c.drive.command_rate);
  k.positive("drive.max_track_speed", c.drive.max_track_speed);
  k.positive("drive.max_track_accel", c.drive.max_track_accel);
  k.positive("drive.command_timeout", c.drive.command_timeout);

  k.nonNegative("slip_labels.track_slip_velocity", c.labels.track_slip_velocity);
  k.nonNegative("slip_labels.lateral_slip_velocity", c.labels.lateral_slip_velocity);
  k.nonNegative("slip_labels.slide_velocity", c.labels.slide_velocity);

  const bool can = c.comm.mode == CommunicationConfig::Mode::kCan;
  if (c.imu.enabled) {
    const std::string key = "sensors.imu";
    k.clock(key + ".clock", c.imu.clock);
    k.positive(key + ".loop_rate", c.imu.loop_rate);
    k.nonNegative(key + ".loop_phase", c.imu.loop_phase);
    k.nonNegative(key + ".spi_read_time", c.imu.spi_read_time);
    k.nonNegative(key + ".can_tick_period", c.imu.can_tick_period);
    k.tickProbs(key + ".first_frame_delay_ticks", c.imu.first_frame_delay_probs);
    k.tickProbs(key + ".frame_spacing_ticks", c.imu.frame_spacing_probs);
    for (const auto& [name, s] : {std::pair<const char*, const ImuConfig::Stream&>{"gyro", c.imu.gyro},
                                  std::pair<const char*, const ImuConfig::Stream&>{"accel", c.imu.accel}}) {
      if (!s.enabled) continue;
      const std::string sk = key + "." + name;
      k.positive(sk + ".rate", s.rate);
      k.nonNegative(sk + ".phase", s.phase);
      k.clock(sk + ".clock", s.clock);
      k.noise(sk + ".noise", s.noise);
      if (can) k.can(sk + ".can", true, s.can);
    }
  }

  if (c.inclinometer.enabled) {
    const InclinometerConfig& i = c.inclinometer;
    const std::string key = "sensors.inclinometer";
    k.clock(key + ".clock", i.clock);
    k.positive(key + ".internal_rate", i.internal_rate);
    if (i.output_decimation < 1) k.fail(key + ".output_decimation", "must be >= 1");
    k.nonNegative(key + ".phase", i.phase);
    k.nonNegative(key + ".filter_tau", i.model.filter_tau);
    k.noise(key + ".accel_noise", i.model.accel_noise);
    k.positive(key + ".scale", i.model.scale);
    k.nonNegative(key + ".angle_resolution", i.model.angle_resolution);
    k.nonNegative(key + ".accel_resolution", i.model.accel_resolution);
    k.nonNegative(key + ".readout.latency", i.readout.latency);
    k.nonNegative(key + ".readout.jitter", i.readout.jitter);
    k.nonNegative(key + ".readout.poll_period", i.readout.poll_period);
    k.nonNegative(key + ".alternate_delay", i.alternate_delay);
    k.nonNegative(key + ".can_tick_period", i.can_tick_period);
    if (can) k.can(key + ".can", true, i.can);
    if (i.accel.enabled) {
      k.minMax(key + ".accel_frame.delay_min", i.accel.delay_min, key + ".accel_frame.delay_max", i.accel.delay_max);
      if (can) k.can(key + ".accel_frame.can", true, i.accel.can);
    }
  }

  static const char* kSide[2] = {"left", "right"};
  static const char* kPdoName[3] = {"encoder", "current", "voltage"};
  for (int side = 0; side < 2; ++side) {
    const MotorDriverConfig& d = c.motors[side];
    if (!d.enabled) continue;
    const std::string key = std::string("sensors.motors.") + kSide[side];
    k.clock(key + ".clock", d.clock);
    k.nonNegative(key + ".phase", d.phase);
    k.nonNegative(key + ".random_phase", d.random_phase);
    k.positive(key + ".sample_rate", d.sample_rate);
    k.positive(key + ".encoder.counts_per_rev", d.encoder.counts_per_rev);
    if (d.encoder.velocity_window < 1) k.fail(key + ".encoder.velocity_window", "must be >= 1");
    k.nonNegative(key + ".encoder.velocity_period", d.encoder.velocity_period);
    k.nonNegative(key + ".encoder.rpm_resolution", d.encoder.rpm_resolution);
    k.nonNegative(key + ".encoder.temperature_noise", d.encoder.temperature_noise);
    k.nonNegative(key + ".encoder.temperature_resolution", d.encoder.temperature_resolution);
    k.noise(key + ".current_noise", d.current_noise);
    k.nonNegative(key + ".current_filter_tau", d.current_filter_tau);
    k.noise(key + ".voltage_noise", d.voltage_noise);
    k.noise(key + ".logic_voltage_noise", d.logic_voltage_noise);
    k.nonNegative(key + ".supply_resistance", d.supply_resistance);
    k.nonNegative(key + ".tx_latency", d.tx_latency);
    k.nonNegative(key + ".tx_jitter", d.tx_jitter);
    k.nonNegative(key + ".can_tick_period", d.can_tick_period);
    for (int pdo = 0; pdo < 3; ++pdo) {
      const MotorPdoConfig& p = d.pdo[pdo];
      if (!p.enabled) continue;
      const std::string pk = key + ".pdo." + kPdoName[pdo];
      k.nonNegative(pk + ".check_rate", p.check_rate);
      k.nonNegative(pk + ".event_timer", p.event_timer);
      k.nonNegative(pk + ".inhibit_time", p.inhibit_time);
      k.nonNegative(pk + ".phase", p.phase);
      if (!p.on_change && !(p.event_timer > 0.0)) {
        k.fail(pk, "is never sent: on_change is false and event_timer is 0 (disable it with enabled: false)");
      }
      if (can) k.can(pk + ".can", true, p.can);
    }
  }

  if (can) {
    const CanBusParams& bus = c.comm.bus;
    k.positive("communication.can_bus.bitrate", bus.bitrate);
    if (!(bus.error_probability >= 0.0 && bus.error_probability < 1.0)) {
      k.fail("communication.can_bus.error_probability", "must be in [0, 1)");
    }
    for (std::size_t i = 0; i < bus.background.size(); ++i) {
      const auto& f = bus.background[i];
      const std::string key = "communication.can_bus.background[" + std::to_string(i) + "]";
      k.positive(key + ".period", f.period);
      k.nonNegative(key + ".phase", f.phase);
      k.can(key, true, CanTxParams{f.id, f.dlc});
    }

    const GatewayParams& g = c.comm.gateway;
    const std::string key = "communication.gateway";
    k.nonNegative(key + ".processing_latency", g.processing_latency);
    k.nonNegative(key + ".processing_jitter", g.processing_jitter);
    k.nonNegative(key + ".timestamp_resolution", g.timestamp_resolution);
    k.positive(key + ".timestamp_unit", g.timestamp_unit);
    k.clock(key + ".clock", g.clock);
    if (g.stamp_mode == GatewayParams::StampMode::kBatch) k.positive(key + ".batch_period", g.batch_period);
    static const char* kRaceName[3] = {"imu", "inclinometer", "motor"};
    for (int r = 0; r < 3; ++r) {
      const GatewayParams::Race& race = g.race[r];
      const std::string rk = key + ".race." + kRaceName[r];
      if (race.mode == GatewayParams::RaceMode::kRandom) k.range(rk + ".probability", race.probability, 0.0, 1.0);
      if (race.mode == GatewayParams::RaceMode::kOdCycle) {
        k.positive(rk + ".od_update_period", race.od_update_period);
        k.minMax(rk + ".stream_delay_min", race.stream_delay_min, rk + ".stream_delay_max", race.stream_delay_max);
      }
    }
  }

  for (std::size_t i = 0; i < c.command.size(); ++i) {
    const CommandSegment& s = c.command[i];
    const std::string key = "command.segments[" + std::to_string(i) + "]";
    if (s.type == CommandSegment::Type::kTimed) k.nonNegative(key + ".duration", s.duration);
    if (s.type == CommandSegment::Type::kForward && !(std::abs(s.v) > 0.0)) k.fail(key + ".v", "must not be 0");
    if (s.type == CommandSegment::Type::kTurn && !(std::abs(s.w) > 0.0)) k.fail(key + ".w", "must not be 0");
    if (s.type != CommandSegment::Type::kTimed) k.positive(key + ".timeout", s.timeout);
  }
  for (std::size_t i = 0; i < c.events.size(); ++i) {
    const ScenarioEvent& e = c.events[i];
    const std::string key = "events[" + std::to_string(i) + "]";
    k.nonNegative(key + ".t", e.t);
    if (e.adhesion_scale) k.nonNegative(key + ".adhesion_scale", *e.adhesion_scale);
    if (e.mu_scale) k.nonNegative(key + ".mu_scale", *e.mu_scale);
  }
  return errors;
}

void validateConfig(const SimConfig& c)
{
  const auto errors = configErrors(c);
  if (errors.empty()) return;
  std::string msg = "invalid configuration:";
  for (const auto& e : errors) msg += "\n  " + e;
  throw std::runtime_error(msg);
}

SimConfig loadConfig(const std::vector<std::string>& files)
{
  SimConfig cfg;
  for (const auto& f : files) {
    try {
      applyConfig(YAML::LoadFile(f), cfg);
    } catch (const std::exception& e) {
      throw std::runtime_error(f + ": " + e.what());
    }
  }
  validateConfig(cfg);
  return cfg;
}

}  // namespace crawler_sim
