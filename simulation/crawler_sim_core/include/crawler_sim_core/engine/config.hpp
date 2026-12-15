// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "crawler_sim_core/dynamics/contact_map.hpp"
#include "crawler_sim_core/dynamics/params.hpp"
#include "crawler_sim_core/sensors/sensor_models.hpp"
#include "crawler_sim_core/sensors/vibration.hpp"
#include "crawler_sim_core/timing/can_bus.hpp"
#include "crawler_sim_core/timing/device_clock.hpp"
#include "crawler_sim_core/timing/gateway.hpp"

namespace YAML
{
class Node;
}

namespace crawler_sim
{

/// How a device controller picks up a fresh sample.
struct ReadoutParams
{
  double latency{100e-6};  ///< data-ready -> read [s]
  double jitter{50e-6};    ///< extra uniform delay in [0, jitter] [s]
  double poll_period{0.0}; ///< > 0: the MCU polls on its own clock instead of reacting to data-ready
};

/// CAN transmission of a periodic sensor.
struct CanTxParams
{
  uint32_t id{0x180};
  int dlc{6};
};

/// IMU board: a BMI088 (separate accelerometer and gyroscope dies) read by the board MCU.
///  - Each die converts at its own output data rate on its own oscillator and holds the latest
///    result in its data register. The conversion instant is the sample time t_s.
///  - The MCU loop reads both registers back to back over SPI (t_r), so a pair of readings
///    has different ages: up to one ODR period (accel 2.5 ms, gyro 1 ms at the defaults).
///  - Both readings are then sent as two consecutive CAN frames.
struct ImuConfig
{
  bool enabled{true};
  Mounting mounting;
  ClockParams clock;             ///< board MCU oscillator (read-out loop, CANopen tick)
  double loop_rate{50.0};        ///< MCU read-out loop [Hz]
  double loop_phase{0.0};        ///< [s] in MCU local time
  double spi_read_time{50e-6};   ///< reading one sensor over SPI [s]
  bool accel_first{true};        ///< read order inside the loop
  double can_tick_period{1e-3};  ///< MCU CANopen scheduling tick [s]; 0 = send immediately
  /// Probability that the first frame is queued 0, 1, 2, ... CANopen ticks later than the
  /// first tick after the read-out (the whole pair is late).
  std::vector<double> first_frame_delay_probs{1.0};
  /// Probability that the second frame is queued 0, 1, 2, ... CANopen ticks after the first.
  std::vector<double> frame_spacing_probs{1.0};

  struct Stream
  {
    bool enabled{true};
    double rate{1000.0};  ///< die output data rate [Hz]
    double phase{0.0};    ///< [s] in die local time
    ClockParams clock;    ///< die oscillator
    CanTxParams can;
    NoiseParams noise;
  };
  Stream gyro;
  Stream accel;
};

struct InclinometerConfig
{
  bool enabled{true};
  InclinometerModel::Params model;
  ClockParams clock;
  double internal_rate{200.0};  ///< filter update rate [Hz]
  int output_decimation{4};     ///< every Nth internal sample is read out
  double phase{0.0};
  ReadoutParams readout;
  double alternate_delay{0.0};  ///< every second output is read out this much later [s]
  double can_tick_period{1e-3};
  CanTxParams can;  ///< first frame: angles
  /// Second frame (acceleration, temperature), read out a uniform [delay_min, delay_max] after
  /// the first. Its acceleration comes from the same sample as the angles (see InclinometerModel).
  struct AccelFrame
  {
    bool enabled{true};
    CanTxParams can{0x2A0, 8};
    double delay_min{2e-3};  ///< [s]
    double delay_max{4e-3};  ///< [s]
    double temperature{40.0};
  } accel;
};

/// One CANopen TPDO of a motor driver.
struct MotorPdoConfig
{
  bool enabled{true};
  CanTxParams can;
  double check_rate{0.0};    ///< how often the driver evaluates this TPDO [Hz]; 0 = every internal sample
  bool on_change{true};      ///< send only when the mapped values changed
  double event_timer{0.0};   ///< > 0: also send after this long without a transmission [s]
  double inhibit_time{0.1};  ///< minimum time between two transmissions [s]
  double phase{0.0};         ///< not evaluated before this time (driver local) [s]: slot in the cycle
};

/// CANopen motor driver. It samples its encoder, current and voltages internally at
/// `sample_rate` and sends three TPDOs: encoder (ticks, rpm, temperature), currents (actual,
/// filtered) and voltages (power, logic).
struct MotorDriverConfig
{
  bool enabled{true};
  ClockParams clock;
  double phase{0.0};            ///< shifts every schedule of this driver [s, local time]
  double random_phase{0.0};     ///< > 0: add a uniform random phase in [0, random_phase) per run (power-up)
  double sample_rate{1000.0};   ///< internal sampling [Hz]
  EncoderModel::Params encoder;
  NoiseParams current_noise;
  double current_filter_tau{0.05};  ///< driver's "filtered current" low pass [s]
  NoiseParams voltage_noise;        ///< power voltage
  NoiseParams logic_voltage_noise;
  double bus_voltage{48.0};         ///< set by Simulation from motor.bus_voltage [V]
  double logic_voltage{24.0};       ///< [V]
  double supply_resistance{0.05};   ///< power voltage = bus voltage - R * |current| [Ohm]
  double tx_latency{0.0};       ///< decision to send -> frame handed to the CAN controller [s]
  double tx_jitter{0.0};        ///< extra uniform delay in [0, jitter] [s]
  double can_tick_period{0.0};  ///< CANopen scheduling tick of the driver [s]; 0 = none
  std::array<MotorPdoConfig, 3> pdo;  ///< indexed by MotorPdo
};

struct CommunicationConfig
{
  enum class Mode { kIdeal, kCan };
  Mode mode{Mode::kCan};
  CanBusParams bus;
  GatewayParams gateway;
};

/// One step of the offline / default command profile. Three kinds:
///  - timed:   {duration, v, w}         open loop for `duration` seconds
///  - forward: {forward: d, v}          drive d metres (negative d: reverse), holding the heading
///  - turn:    {turn: angle_deg, w}     turn in place until the heading changed by `angle`
/// Forward and turn segments close the loop on the simulator's ground truth. They are a scripted
/// motion generator, like a perfect on-board motion primitive, not an estimator.
struct CommandSegment
{
  enum class Type { kTimed, kForward, kTurn };

  double duration{1.0};  ///< timed: length [s]
  double v{0.0};         ///< timed: [m/s]; forward: speed magnitude [m/s]
  double w{0.0};         ///< timed: [rad/s]; turn: rate magnitude [rad/s]
  Type type{Type::kTimed};
  double distance{0.0};  ///< forward: [m]
  double angle{0.0};     ///< turn: relative heading change [rad], > 0 = left
  double timeout{30.0};  ///< forward / turn: give up after this long [s]
};

/// Timed change of the environment, applied by the scenario.
struct ScenarioEvent
{
  double t{0.0};
  std::optional<double> adhesion_scale;
  std::optional<double> mu_scale;
  std::optional<double> inclination_deg;
  std::optional<double> heading_deg;
};

struct SimConfig
{
  uint64_t seed{42};
  double duration{30.0};
  double max_step{1e-4};
  double truth_rate{200.0};

  // Hull plate.
  double inclination_deg{90.0};
  double heading_deg{0.0};
  Vec3 surface_origin{Vec3::Zero()};
  Vec2 surface_size{Vec2(10.0, 6.0)};  ///< visualisation only
  ContactProperties contact_base;
  std::vector<ContactPatch> patches;
  double patch_edge{0.0};  ///< [m] default edge of the patches

  // Robot.
  CrawlerParams crawler;
  DriveParams drive;
  SlipLabelParams labels;
  double initial_x{0.0}, initial_y{0.0}, initial_yaw{kPi / 2.0};
  Vec3 body_size{Vec3(0.5, 0.3, 0.1)};    ///< visualisation only
  Vec3 track_size{Vec3(0.6, 0.075, 0.05)};

  // Sensors and communication.
  ImuConfig imu;
  InclinometerConfig inclinometer;
  std::array<MotorDriverConfig, 2> motors;
  VibrationSource::Params vibration;  ///< seen by the accelerometers (IMU, inclinometer)
  CommunicationConfig comm;

  // Offline scenario.
  std::vector<CommandSegment> command;
  bool command_loop{false};
  std::vector<ScenarioEvent> events;
};

/// Load a configuration. Files are applied in order, so later files override only the
/// keys they contain (e.g. default.yaml followed by a scenario file). The result is checked
/// with validateConfig(). Throws std::runtime_error naming the file and the offending keys.
SimConfig loadConfig(const std::vector<std::string>& files);

/// Apply one yaml document. Throws on keys the loader does not know (typos) and on option
/// strings outside their allowed set; values are not range-checked here.
void applyConfig(const YAML::Node& root, SimConfig& cfg);

/// Every problem found in a complete configuration (out-of-range values, CAN IDs used twice,
/// a TPDO that can never be sent, ...), as "yaml.key: reason". Empty = valid.
std::vector<std::string> configErrors(const SimConfig& cfg);

/// Throws std::runtime_error listing configErrors() if there are any.
void validateConfig(const SimConfig& cfg);

}  // namespace crawler_sim
