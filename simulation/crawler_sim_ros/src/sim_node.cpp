// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// ROS 2 wrapper around the crawler_sim_core simulation.
//
// It advances the event-driven simulation in step with the wall clock (times a real-time factor),
// is the /clock source, and publishes three strictly separated layers:
//   crawler/*  observable gateway messages in the scn_msgs standard, converted exactly like
//              crawler_tcp_interface's receiver does on the real robot (gateway time in
//              gateway_timestamp_ms, header.stamp = host arrival, motors split (optionally change-filtered))
//   truth/*    simulator-only ground truth (pose, slip, per-measurement timing)
//   markers    visualisation
// It accepts cmd_vel / track_velocities and offers sim/* services to pause, step, reset,
// teleport and change the hull plate and contact conditions at run time.
// With start_after_topic set, the command profile stands still until the first Odometry message
// on that topic (e.g. the estimator), so both start from the same point ("none" = no wait).
// cmd_vel goes the real robot's way by default (cmd_vel_interface gateway): CrawlerSenderBlock's twist -> motor rpm
// conversion (its track width, rpm clamp and integer rpm), sent every sender_period and held until the next twist,
// as the sender does (no timeout); "ideal" applies the twist at once with the simulator's track separation.

#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "scn_msgs/msg/crawler_acceleration.hpp"
#include "scn_msgs/msg/crawler_angular_velocity.hpp"
#include "scn_msgs/msg/crawler_inclination.hpp"
#include "scn_msgs/msg/crawler_motor.hpp"
#include "scn_msgs/msg/crawler_status.hpp"
#include "crawler_sim_core/engine/simulation.hpp"
#include "crawler_sim_msgs/msg/measurement_timing.hpp"
#include "crawler_sim_msgs/msg/sim_status.hpp"
#include "crawler_sim_msgs/msg/slip_state.hpp"
#include "crawler_sim_msgs/srv/set_contact.hpp"
#include "crawler_sim_msgs/srv/set_surface.hpp"
#include "crawler_sim_msgs/srv/step.hpp"
#include "crawler_sim_msgs/srv/teleport.hpp"
#include "crawler_sim_ros/gateway_command.hpp"

namespace cs  = crawler_sim;
namespace msg = crawler_sim_msgs::msg;
namespace obs = scn_msgs::msg;
namespace srv = crawler_sim_msgs::srv;
using visualization_msgs::msg::Marker;

namespace
{

builtin_interfaces::msg::Time toStamp(double t)
{
  return rclcpp::Time(static_cast<int64_t>(std::max(0.0, t) * 1e9), RCL_ROS_TIME);
}

// Conversions of crawler_tcp_interface/src/crawler_receiver_block.cpp.
constexpr double kPi             = 3.14159265358979323846;
constexpr double kTicksToRadians = 2.0 * kPi / 16384.0;
constexpr double kRpmToRadS      = 2.0 * kPi / 60.0;

// The gateway sends its timestamp in 0.1 ms units; the receiver keeps whole milliseconds.
uint64_t gatewayMs(int64_t stamp_raw)
{
  return static_cast<uint64_t>(std::max<int64_t>(0, stamp_raw)) / 10;
}

int32_t milli(double v) { return static_cast<int32_t>(std::lround(v * 1000.0)); }

geometry_msgs::msg::Quaternion toMsg(const cs::Quat & q)
{
  geometry_msgs::msg::Quaternion m;
  m.w = q.w();
  m.x = q.x();
  m.y = q.y();
  m.z = q.z();
  return m;
}

geometry_msgs::msg::Point point(double x, double y, double z)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

std_msgs::msg::ColorRGBA color(float r, float g, float b, float a = 1.0f)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

}  // namespace

class CrawlerSimNode : public rclcpp::Node, public cs::SimulationSink
{
public:
  CrawlerSimNode()
  : Node("crawler_sim")
  {
    config_dir_ = declare_parameter<std::string>("config_dir", CRAWLER_SIM_CORE_CONFIG_DIR);
    config_files_ =
      declare_parameter<std::vector<std::string>>("config_files", std::vector<std::string>{});
    scenario_                     = declare_parameter<std::string>("scenario", "");
    seed_                         = declare_parameter<int64_t>("seed", -1);
    rtf_                          = declare_parameter<double>("real_time_factor", 1.0);
    const double update_rate      = declare_parameter<double>("update_rate", 200.0);
    marker_rate_                  = declare_parameter<double>("marker_rate", 20.0);
    publish_timing_               = declare_parameter<bool>("publish_timing_truth", true);
    trail_length_                 = declare_parameter<int64_t>("trail_length", 4000);
    paused_                       = declare_parameter<bool>("start_paused", false);
    const std::string start_after = declare_parameter<std::string>("start_after_topic", "");
    meters_per_encoder_rev_ = declare_parameter<double>("meters_per_encoder_revolution", 0.00625);
    meters_per_rpm_rev_     = declare_parameter<double>("meters_per_rpm_revolution", 0.00625);
    // Gateway motor 1 is the right track (CrawlerSenderBlock: rpm1 = +v_right, rpm2 = -v_left).
    const std::string motor1_side = declare_parameter<std::string>("motor1_side", "right");
    if (motor1_side != "right" && motor1_side != "left") {
      throw std::runtime_error("motor1_side must be 'right' or 'left'");
    }
    motor1_index_ = motor1_side == "left" ? 0 : 1;
    // always: publish every valid gateway motor observation, even if values are unchanged.
    // encoder: only on ticks/rpm changes (previous default, can stall estimators at standstill).
    // any: also on current/voltage changes.
    const std::string report_on = declare_parameter<std::string>("motor_report_on", "always");
    if (report_on != "always" && report_on != "encoder" && report_on != "any") {
      throw std::runtime_error("motor_report_on must be 'always', 'encoder' or 'any'");
    }
    report_always_ = report_on == "always";
    report_on_any_ = report_on == "any";
    // cmd_vel: gateway = through CrawlerSenderBlock's conversion (its config: track_width_m, max_rpm, period),
    // ideal = the twist straight to the simulator.
    const std::string cmd_interface =
      declare_parameter<std::string>("cmd_vel_interface", "gateway");
    if (cmd_interface != "gateway" && cmd_interface != "ideal") {
      throw std::runtime_error("cmd_vel_interface must be 'gateway' or 'ideal'");
    }
    gateway_cmd_vel_ = cmd_interface == "gateway";
    crawler_sim_ros::GatewayCommand::Params sender;
    sender.track_width_m = declare_parameter<double>("sender_track_width_m", sender.track_width_m);
    sender.meters_per_rpm_revolution = meters_per_rpm_rev_;
    sender.max_rpm =
      static_cast<std::uint32_t>(declare_parameter<int64_t>("sender_max_rpm", sender.max_rpm));
    sender.motor1_right = motor1_index_ == 1;
    sender_period_      = declare_parameter<double>("sender_period", 0.1);
    if (
      !(sender.track_width_m > 0.0) || !(sender.meters_per_rpm_revolution > 0.0) ||
      sender.max_rpm == 0 || !(sender_period_ > 0.0)) {
      throw std::runtime_error(
        "sender_track_width_m, meters_per_rpm_revolution, sender_max_rpm and sender_period "
        "must be positive");
    }
    gateway_ = crawler_sim_ros::GatewayCommand(sender);

    auto qos_sensor = rclcpp::QoS(rclcpp::KeepLast(200));
    clock_pub_      = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    gyro_pub_  = create_publisher<obs::CrawlerAngularVelocity>("crawler/imu/gyro_raw", qos_sensor);
    accel_pub_ = create_publisher<obs::CrawlerAcceleration>("crawler/imu/accel_raw", qos_sensor);
    incl_pub_ =
      create_publisher<obs::CrawlerInclination>("crawler/inclinometer/angles_raw", qos_sensor);
    incl_acc_pub_ =
      create_publisher<obs::CrawlerAcceleration>("crawler/inclinometer/accel_raw", qos_sensor);
    motor_pub_[0]       = create_publisher<obs::CrawlerMotor>("crawler/motor1/raw", qos_sensor);
    motor_pub_[1]       = create_publisher<obs::CrawlerMotor>("crawler/motor2/raw", qos_sensor);
    crawler_status_pub_ = create_publisher<obs::CrawlerStatus>("crawler/status", 10);
    odom_pub_           = create_publisher<nav_msgs::msg::Odometry>("truth/odom", 50);
    slip_pub_           = create_publisher<msg::SlipState>("truth/slip", 50);
    timing_pub_ =
      create_publisher<msg::MeasurementTiming>("truth/timing", rclcpp::QoS(rclcpp::KeepLast(500)));
    status_pub_ = create_publisher<msg::SimStatus>("sim/status", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("markers", 10);
    tf_         = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & m) { onTwist(m); });
    track_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "track_velocities", 10, [this](const std_msgs::msg::Float64MultiArray & m) {
        if (m.data.size() < 2) return;
        sender_active_ = false;  // track speeds replace the twist
        sim_->setTrackCommand(m.data[0], m.data[1]);
      });

    srv_pause_ = create_service<std_srvs::srv::SetBool>(
      "sim/pause", [this](
                     const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                     std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        paused_ = req->data;
        reanchor();
        res->success = true;
        res->message = paused_ ? "paused" : "running";
      });
    srv_reset_ = create_service<std_srvs::srv::Trigger>(
      "sim/reset", [this](
                     const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        try {
          createSimulation();
        } catch (const std::exception & e) {
          // A broken yaml edit keeps the running simulation.
          RCLCPP_ERROR(get_logger(), "reset failed, keeping the current simulation: %s", e.what());
          res->success = false;
          res->message = e.what();
          return;
        }
        res->success = true;
        res->message = "simulation reset";
      });
    srv_step_ = create_service<srv::Step>(
      "sim/step",
      [this](
        const std::shared_ptr<srv::Step::Request> req, std::shared_ptr<srv::Step::Response> res) {
        if (req->duration > 0.0) {
          advance(sim_->time() + req->duration);
          publishClock();
          reanchor();
        }
        res->success  = true;
        res->sim_time = sim_->time();
      });
    srv_teleport_ = create_service<srv::Teleport>(
      "sim/teleport", [this](
                        const std::shared_ptr<srv::Teleport::Request> req,
                        std::shared_ptr<srv::Teleport::Response> res) {
        sim_->teleport(req->x, req->y, req->yaw_deg * cs::kDegToRad);
        trail_.clear();
        res->success = true;
        res->message = "teleported";
      });
    srv_surface_ = create_service<srv::SetSurface>(
      "sim/set_surface", [this](
                           const std::shared_ptr<srv::SetSurface::Request> req,
                           std::shared_ptr<srv::SetSurface::Response> res) {
        sim_->setSurface(req->inclination_deg * cs::kDegToRad, req->heading_deg * cs::kDegToRad);
        res->success = true;
        res->message = "surface updated";
      });
    srv_contact_ = create_service<srv::SetContact>(
      "sim/set_contact", [this](
                           const std::shared_ptr<srv::SetContact::Request> req,
                           std::shared_ptr<srv::SetContact::Response> res) {
        if (req->mu_scale < 0.0 || req->adhesion_scale < 0.0) {
          res->success = false;
          res->message = "scales must be >= 0";
          return;
        }
        sim_->setMuScale(req->mu_scale);
        sim_->setAdhesionScale(req->adhesion_scale);
        res->success = true;
        res->message = "contact updated";
      });

    if (!start_after.empty() && start_after != "none") {
      // Only the first simulation waits: after sim/reset the estimator is already running.
      start_after_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        start_after, 10, [this, start_after](const nav_msgs::msg::Odometry &) {
          sim_->holdProfile(false);
          RCLCPP_INFO(
            get_logger(), "first message on %s at t = %.3f s: command profile starts",
            start_after.c_str(), sim_->time());
          start_after_sub_.reset();
        });
    }

    createSimulation();
    if (start_after_sub_) {
      sim_->holdProfile(true);
      RCLCPP_INFO(
        get_logger(), "command profile holds until the first message on %s", start_after.c_str());
    }

    timer_ =
      create_wall_timer(std::chrono::duration<double>(1.0 / update_rate), [this]() { onTimer(); });
    marker_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / marker_rate_), [this]() { publishMarkers(); });
    status_timer_ =
      create_wall_timer(std::chrono::milliseconds(200), [this]() { publishStatus(); });
  }

private:
  // ------------------------------------------------------------------ simulation lifecycle

  std::string resolve(const std::string & f, bool scenario) const
  {
    // Path resolution in YAML file
    namespace fs = std::filesystem;
    if (f.empty() || fs::path(f).is_absolute() || fs::exists(f)) return f;
    fs::path p = fs::path(config_dir_) / (scenario ? "scenarios" : "") / f;
    if (p.extension().empty()) p += ".yaml";
    return p.string();
  }

  // cmd_vel_interface gateway: the latest twist becomes the sender's command, sent from the next sender tick on.
  void onTwist(const geometry_msgs::msg::Twist & m)
  {
    if (!gateway_cmd_vel_) {
      sim_->setTwistCommand(m.linear.x, m.angular.z);
      return;
    }
    sender_twist_ = m;
    if (
      !sender_active_) {  // the first twist (also after track_velocities or a reset) starts the sender
      sender_active_ = true;
      next_send_     = sim_->time();
    }
  }

  // Runs the simulation to t; with the sender active, its commands go out every sender_period on the way.
  void advance(double t)
  {
    while (sender_active_ && next_send_ <= t) {
      sim_->runUntil(next_send_);
      sendGatewayCommand();
      next_send_ += sender_period_;
    }
    sim_->runUntil(t);
  }

  // CrawlerSenderBlock::execute(): twist -> [motor1_rpm, motor2_rpm]; the drivers turn them into track speeds.
  // The command is sent again every period, so the simulator's command timeout never stops it (as on the robot).
  void sendGatewayCommand()
  {
    const auto rpm    = gateway_.twistToRpm(sender_twist_.linear.x, sender_twist_.angular.z);
    const auto tracks = gateway_.rpmToTracks(rpm);
    sim_->setTrackCommand(tracks[0], tracks[1]);
  }

  void createSimulation()
  {
    sender_active_ = false;
    std::vector<std::string> files;
    if (config_files_.empty()) {
      files.push_back(resolve("default.yaml", false));
    } else {
      for (const auto & f : config_files_) files.push_back(resolve(f, false));
    }
    if (!scenario_.empty() && scenario_ != "none") files.push_back(resolve(scenario_, true));
    cs::SimConfig cfg = cs::loadConfig(files);
    if (seed_ >= 0) cfg.seed = static_cast<uint64_t>(seed_);

    sim_.reset();
    sim_ = std::make_unique<cs::Simulation>(cfg);
    sim_->setSink(this);
    trail_.clear();
    have_motor_   = {false, false};
    have_state_   = false;
    detached_     = false;
    last_trail_t_ = -1.0;
    RCLCPP_INFO(
      get_logger(), "simulation created from %zu config file(s), seed %lu, plate %.0f deg",
      files.size(), static_cast<unsigned long>(cfg.seed), cfg.inclination_deg);
    // Publish the initial state immediately so TF exists before the first step.
    cs::StateTruth st;
    st.snap   = sim_->snapshot();
    st.labels = sim_->labels(st.snap);
    onState(st);
    publishClock();
    reanchor();
  }

  void reanchor()
  {
    wall_anchor_ = std::chrono::steady_clock::now();
    sim_anchor_  = sim_->time();
  }

  void onTimer()
  {
    // Time Publisher
    if (paused_) {
      publishClock();
      return;
    }
    const auto now             = std::chrono::steady_clock::now();
    const double wall          = std::chrono::duration<double>(now - wall_anchor_).count();
    double target              = sim_anchor_ + wall * rtf_;
    constexpr double kMaxChunk = 0.1;  // [s] never block the executor for long
    if (target > sim_->time() + kMaxChunk) {
      target = sim_->time() + kMaxChunk;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "simulation cannot keep up with rtf %.2f", rtf_);
      wall_anchor_ = now;
      sim_anchor_  = target;
    }
    if (target <= sim_->time()) return;

    const double t0 = sim_->time();
    advance(target);
    publishClock();

    const double dw = std::chrono::duration<double>(now - last_wall_).count();
    if (dw > 0.0 && dw < 1.0) {
      measured_rtf_ = 0.95 * measured_rtf_ + 0.05 * ((sim_->time() - t0) / dw);
    }
    last_wall_ = now;
  }

  void publishClock()
  {
    rosgraph_msgs::msg::Clock c;
    c.clock = toStamp(sim_->time());
    clock_pub_->publish(c);
  }

  // ------------------------------------------------------------------ SimulationSink

  void onState(const cs::StateTruth & st) override
  {
    // Ground truth state update (sim time).
    const cs::TruthSnapshot & s = st.snap;
    last_state_                 = st;
    have_state_                 = true;
    const auto stamp            = toStamp(s.t);

    // TF: world -> hull (the plate can be re-oriented at run time), hull -> base_link.
    const cs::InclinedPlane & plane = sim_->plane();
    geometry_msgs::msg::TransformStamped wh;
    wh.header.stamp            = stamp;
    wh.header.frame_id         = "world";
    wh.child_frame_id          = "hull";
    wh.transform.translation.x = plane.origin().x();
    wh.transform.translation.y = plane.origin().y();
    wh.transform.translation.z = plane.origin().z();
    wh.transform.rotation      = toMsg(cs::Quat(plane.rotation()));
    geometry_msgs::msg::TransformStamped hb;
    hb.header.stamp            = stamp;
    hb.header.frame_id         = "hull";
    hb.child_frame_id          = "base_link";
    hb.transform.translation.x = s.x;
    hb.transform.translation.y = s.y;
    const cs::Quat q_hb(Eigen::AngleAxisd(s.psi, cs::Vec3::UnitZ()));
    hb.transform.rotation = toMsg(q_hb);
    tf_->sendTransform({wh, hb});

    nav_msgs::msg::Odometry odom;
    odom.header.stamp          = stamp;
    odom.header.frame_id       = "hull";
    odom.child_frame_id        = "base_link";
    odom.pose.pose.position    = point(s.x, s.y, 0.0);
    odom.pose.pose.orientation = toMsg(q_hb);
    odom.twist.twist.linear.x  = s.u;
    odom.twist.twist.linear.y  = s.v;
    odom.twist.twist.angular.z = s.r;
    odom_pub_->publish(odom);

    msg::SlipState slip;
    slip.header.stamp    = stamp;
    slip.header.frame_id = "base_link";
    for (int i = 0; i < 2; ++i) {
      const auto & d           = s.diag.side[i];
      slip.track_speed[i]      = d.track_speed;
      slip.ground_speed[i]     = d.ground_speed;
      slip.slip_velocity[i]    = d.slip_velocity;
      slip.slip_ratio[i]       = d.slip_ratio;
      slip.normal_load[i]      = d.normal_load;
      slip.motor_current[i]    = d.motor_current;
      slip.friction_force_x[i] = d.force.x();
      slip.friction_force_y[i] = d.force.y();
      slip.track_slip[i]       = st.labels.track_slip[i];
    }
    slip.normal_total = s.diag.normal_total;
    slip.lateral_slip = st.labels.lateral_slip;
    slip.sliding      = st.labels.sliding;
    slip.detached     = st.labels.detached;
    slip_pub_->publish(slip);

    if (st.labels.detached != detached_) {
      detached_ = st.labels.detached;
      if (detached_) {
        RCLCPP_WARN(
          get_logger(),
          "t = %.2f s: robot DETACHED from the hull (net normal force %.1f N), it falls; "
          "use sim/reset or sim/teleport to bring it back",
          s.t, s.diag.normal_total);
      } else {
        RCLCPP_INFO(get_logger(), "t = %.2f s: robot back on the hull", s.t);
      }
    }

    // Trail at 10 Hz (sim time), coloured by slip state.
    if (s.t - last_trail_t_ >= 0.1 || last_trail_t_ < 0.0) {
      last_trail_t_       = s.t;
      const bool slipping = st.labels.track_slip[0] || st.labels.track_slip[1] ||
                            st.labels.sliding || st.labels.lateral_slip;
      if (
        trail_.empty() || std::hypot(trail_.back().x - s.x, trail_.back().y - s.y) > 0.003 ||
        trail_.back().slipping != slipping) {
        trail_.push_back({s.x, s.y, slipping});
        while (static_cast<int64_t>(trail_.size()) > trail_length_) trail_.pop_front();
      }
    }
  }

  // The receiver's set_common(): gateway time in whole ms, header.stamp = host arrival.
  template <class T>
  void setCommon(T & m, int64_t stamp_raw, double arrival, const char * frame)
  {
    m.gateway_timestamp_ms = gatewayMs(stamp_raw);
    m.header.stamp         = toStamp(arrival);
    m.header.frame_id      = frame;
    ++received_messages_;
  }

  void onImu(const cs::ObsVector3 & o) override
  {
    if (o.channel == cs::Channel::kGyro) {
      obs::CrawlerAngularVelocity m;
      setCommon(m, o.stamp_raw, o.arrival, "imu_link");
      m.x = o.value.x();
      m.y = o.value.y();
      m.z = o.value.z();
      gyro_pub_->publish(m);
    } else {
      obs::CrawlerAcceleration m;
      setCommon(m, o.stamp_raw, o.arrival, "imu_link");
      m.x = o.value.x();
      m.y = o.value.y();
      m.z = o.value.z();
      accel_pub_->publish(m);
    }
  }

  void onInclination(const cs::ObsInclination & o) override
  {
    obs::CrawlerInclination m;
    setCommon(m, o.stamp_raw, o.arrival, "inclinometer_link");
    m.x = o.angles.x();
    m.y = o.angles.y();
    m.z = o.angles.z();
    incl_pub_->publish(m);
  }

  void onInclinometerAccel(const cs::ObsInclinometerAccel & o) override
  {
    // The temperature is not part of the standard.
    obs::CrawlerAcceleration m;
    setCommon(m, o.stamp_raw, o.arrival, "inclinometer_link");
    m.x = o.accel.x();
    m.y = o.accel.y();
    m.z = o.accel.z();
    incl_acc_pub_->publish(m);
  }

  // One message per motor on every gateway motor observation in "always" mode.
  // "encoder" and "any" preserve the receiver's previous change-filtering behavior.
  // The gateway fields are integers (int32 ticks wrap around, whole rpm, mA, mV).
  void onMotorStatus(const cs::ObsMotorStatus & o) override
  {
    for (std::size_t id = 0; id < 2; ++id) {
      const std::size_t side         = id == 0 ? motor1_index_ : 1 - motor1_index_;
      const cs::ObsMotorChannel & in = o.motor[side];
      if (!in.encoder_valid) continue;  // nothing to report before the first encoder TPDO
      const auto ticks =
        static_cast<int32_t>(static_cast<uint32_t>(static_cast<uint64_t>(in.position_counts)));
      const auto rpm = static_cast<int32_t>(std::lround(in.velocity_rpm));
      const std::array<int32_t, 6> values{
        ticks,
        rpm,
        report_on_any_ ? milli(in.current_filtered) : 0,
        report_on_any_ ? milli(in.current) : 0,
        report_on_any_ ? milli(in.voltage_power) : 0,
        report_on_any_ ? milli(in.voltage_logic) : 0};
      if (!report_always_ && have_motor_[id] && last_values_[id] == values) continue;
      have_motor_[id]  = true;
      last_values_[id] = values;

      obs::CrawlerMotor m;
      setCommon(m, o.stamp_raw, o.arrival, "base_link");
      m.motor_id         = static_cast<uint32_t>(id + 1);
      m.raw_ticks        = ticks;
      m.ticks_to_rads    = ticks * kTicksToRadians;
      m.ticks_to_meters  = m.ticks_to_rads * meters_per_encoder_rev_ / (2.0 * kPi);
      m.angular_velocity = rpm * kRpmToRadS;
      m.linear_velocity  = rpm * meters_per_rpm_rev_ / 60.0;
      m.current_d        = milli(in.current_filtered);
      m.current_q        = milli(in.current);
      m.power_voltage    = milli(in.voltage_power);
      m.logic_voltage    = milli(in.voltage_logic);
      motor_pub_[id]->publish(m);
    }
  }

  void onTiming(const cs::TimingTruth & t) override
  {
    if (!publish_timing_) return;
    const cs::Measurement & mm = *t.measurement;
    msg::MeasurementTiming m;
    m.gateway_seq    = t.gateway_seq;
    m.channel        = cs::channelName(t.channel);
    m.measurement_id = mm.id;
    m.trigger_id     = t.trigger_id;
    m.fresh          = t.fresh;
    m.payload_stale  = t.payload_stale;
    m.t_s            = mm.t_s;
    m.t_r            = mm.t_r;
    m.t_q            = mm.t_q;
    m.t_tx           = mm.t_tx;
    m.t_g            = mm.t_g;
    m.t_stamp        = t.t_stamp;
    m.t_out          = t.t_out;
    m.stamp          = t.stamp;
    m.truth          = mm.truth;
    m.value          = mm.value;
    timing_pub_->publish(m);
  }

  // ------------------------------------------------------------------ status & markers

  void publishStatus()
  {
    msg::SimStatus m;
    m.sim_time         = sim_->time();
    m.real_time_factor = paused_ ? 0.0 : measured_rtf_;
    m.paused           = paused_;
    m.inclination_deg  = sim_->plane().inclination() * cs::kRadToDeg;
    m.heading_deg      = sim_->plane().heading() * cs::kRadToDeg;
    m.mu_scale         = sim_->contacts().muScale();
    m.adhesion_scale   = sim_->contacts().adhesionScale();
    m.command_source   = sim_->commandSourceName();
    m.gateway_outputs  = sim_->gateway().outputs();
    m.can_bus_load     = sim_->bus() ? sim_->bus()->busLoad(sim_->time()) : 0.0;
    status_pub_->publish(m);

    // The simulated gateway is always connected, subscribed and logged in.
    obs::CrawlerStatus c;
    c.stamp               = toStamp(sim_->time());
    c.connected           = true;
    c.receiver_running    = true;
    c.subscriptions_ready = true;
    c.logged_in           = true;
    c.received_messages   = received_messages_;
    crawler_status_pub_->publish(c);
  }

  Marker makeMarker(const std::string & frame, const std::string & ns, int id, int type)
  {
    Marker m;
    m.header.frame_id    = frame;
    m.header.stamp       = toStamp(sim_->time());
    m.ns                 = ns;
    m.id                 = id;
    m.type               = type;
    m.action             = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 1.0;
    m.frame_locked                    = true;
    return m;
  }

  void publishMarkers()
  {
    if (!have_state_) return;
    const cs::SimConfig & cfg   = sim_->config();
    const cs::TruthSnapshot & s = last_state_.snap;
    const cs::SlipLabels & l    = last_state_.labels;
    visualization_msgs::msg::MarkerArray arr;

    // Hull plate.
    Marker plate          = makeMarker("hull", "hull", 0, Marker::CUBE);
    plate.pose.position.z = -0.006;
    plate.scale.x         = cfg.surface_size.x();
    plate.scale.y         = cfg.surface_size.y();
    plate.scale.z         = 0.01;
    plate.color           = color(0.45f, 0.5f, 0.55f, 0.55f);
    arr.markers.push_back(plate);

    // Contact patches: blue = low friction, magenta = weak adhesion.
    int id = 0;
    for (const auto & p : sim_->contacts().patches()) {
      const bool circle = p.shape == cs::ContactPatch::Shape::kCircle;
      Marker m        = makeMarker("hull", "patches", id, circle ? Marker::CYLINDER : Marker::CUBE);
      m.pose.position = point(p.center.x(), p.center.y(), 0.001);
      m.scale.x       = circle ? 2.0 * p.size.x() : p.size.x();
      m.scale.y       = circle ? 2.0 * p.size.x() : p.size.y();
      m.scale.z       = 0.002;
      const bool weak_adhesion = p.props.adhesion_scale < 0.99;
      m.color = weak_adhesion ? color(0.8f, 0.2f, 0.8f, 0.6f) : color(0.2f, 0.5f, 1.0f, 0.6f);
      arr.markers.push_back(m);
      Marker t        = makeMarker("hull", "patch_labels", id, Marker::TEXT_VIEW_FACING);
      t.pose.position = point(p.center.x(), p.center.y(), 0.05);
      t.scale.z       = 0.08;
      t.color         = color(1.0f, 1.0f, 1.0f, 0.9f);
      char buf[128];
      // rviz renders spaces very wide in text markers, so keep the label compact.
      std::snprintf(
        buf, sizeof(buf), "%s|mu_s=%.2f|adh=%.2f", p.name.c_str(), p.props.mu_static,
        p.props.adhesion_scale);
      t.text = buf;
      arr.markers.push_back(t);
      ++id;
    }

    // Gravity direction at the robot (world frame).
    Marker g             = makeMarker("world", "gravity", 0, Marker::ARROW);
    const cs::Vec3 start = s.p_W + s.R_WB * cs::Vec3(0.0, 0.0, 0.35);
    const cs::Vec3 end   = start + cs::Vec3(0.0, 0.0, -0.3);
    g.points  = {point(start.x(), start.y(), start.z()), point(end.x(), end.y(), end.z())};
    g.scale.x = 0.015;
    g.scale.y = 0.04;
    g.scale.z = 0.05;
    g.color   = color(1.0f, 0.85f, 0.1f);
    arr.markers.push_back(g);

    // Friction force from the hull on each track (1 m per 200 N); red while the track slips or the whole
    // body slips (side-slip, sliding, detached), as the trail.
    const double half_b  = 0.5 * cfg.crawler.body.track_separation;
    const bool body_slip = l.lateral_slip || l.sliding || l.detached;
    for (int i = 0; i < 2; ++i) {
      const double y = (i == cs::kLeft) ? half_b : -half_b;
      const auto & d = s.diag.side[i];
      Marker f       = makeMarker("base_link", "track_force", i, Marker::ARROW);
      f.points  = {point(0.0, y, 0.12), point(d.force.x() / 200.0, y + d.force.y() / 200.0, 0.12)};
      f.scale.x = 0.012;
      f.scale.y = 0.03;
      f.scale.z = 0.04;
      f.color = (l.track_slip[i] || body_slip) ? color(1.0f, 0.15f, 0.1f) : color(0.1f, 0.9f, 0.3f);
      arr.markers.push_back(f);
    }

    // Slip status text above the robot.
    Marker txt          = makeMarker("base_link", "slip_text", 0, Marker::TEXT_VIEW_FACING);
    txt.pose.position.z = 0.4;
    txt.scale.z         = 0.08;
    std::string state;
    auto add = [&state](const char * s) { state += state.empty() ? s : std::string("|") + s; };
    if (l.detached) add("DETACHED");
    if (l.sliding) add("SLIDING");
    if (l.track_slip[cs::kLeft]) add("L-SLIP");
    if (l.track_slip[cs::kRight]) add("R-SLIP");
    if (l.lateral_slip) add("SIDE-SLIP");
    const bool ok = state.empty();
    txt.text      = ok ? "grip" : state;
    txt.color     = ok ? color(0.6f, 1.0f, 0.6f, 0.8f) : color(1.0f, 0.2f, 0.2f);
    arr.markers.push_back(txt);

    // Ground-truth trail on the plate, red where slipping.
    Marker trail  = makeMarker("hull", "trail", 0, Marker::LINE_STRIP);
    trail.scale.x = 0.012;
    for (const auto & p : trail_) {
      trail.points.push_back(point(p.x, p.y, 0.004));
      trail.colors.push_back(p.slipping ? color(1.0f, 0.2f, 0.2f) : color(0.1f, 0.8f, 1.0f));
    }
    trail.points.push_back(point(s.x, s.y, 0.004));
    trail.colors.push_back(color(0.1f, 0.8f, 1.0f));
    if (trail.points.size() >= 2) arr.markers.push_back(trail);

    marker_pub_->publish(arr);
  }

  // ------------------------------------------------------------------ members

  struct TrailPoint
  {
    double x, y;
    bool slipping;
  };

  std::string config_dir_;
  std::vector<std::string> config_files_;
  std::string scenario_;
  int64_t seed_;
  double rtf_;
  double marker_rate_;
  bool publish_timing_;
  int64_t trail_length_;
  bool paused_;
  double meters_per_encoder_rev_;
  double meters_per_rpm_rev_;
  std::size_t motor1_index_{1};  // ObsMotorStatus::motor index (0 = left) of gateway motor 1

  // cmd_vel through the real robot's sender (cmd_vel_interface gateway).
  bool gateway_cmd_vel_{true};
  crawler_sim_ros::GatewayCommand gateway_;
  double sender_period_{0.1};
  bool sender_active_{false};
  double next_send_{0.0};
  geometry_msgs::msg::Twist sender_twist_;

  // Receiver state: last published values of gateway motor 1 and 2 (ticks, rpm, currents, voltages).
  bool report_on_any_{false};
  bool report_always_{true};
  std::array<bool, 2> have_motor_{false, false};
  std::array<std::array<int32_t, 6>, 2> last_values_{};
  uint64_t received_messages_{0};

  std::unique_ptr<cs::Simulation> sim_;
  std::chrono::steady_clock::time_point wall_anchor_, last_wall_;
  double sim_anchor_{0.0};
  double measured_rtf_{1.0};
  cs::StateTruth last_state_;
  bool have_state_{false};
  bool detached_{false};
  std::deque<TrailPoint> trail_;
  double last_trail_t_{-1.0};

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<obs::CrawlerAngularVelocity>::SharedPtr gyro_pub_;
  rclcpp::Publisher<obs::CrawlerAcceleration>::SharedPtr accel_pub_, incl_acc_pub_;
  rclcpp::Publisher<obs::CrawlerInclination>::SharedPtr incl_pub_;
  std::array<rclcpp::Publisher<obs::CrawlerMotor>::SharedPtr, 2> motor_pub_;
  rclcpp::Publisher<obs::CrawlerStatus>::SharedPtr crawler_status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<msg::SlipState>::SharedPtr slip_pub_;
  rclcpp::Publisher<msg::MeasurementTiming>::SharedPtr timing_pub_;
  rclcpp::Publisher<msg::SimStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr track_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr start_after_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_pause_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_;
  rclcpp::Service<srv::Step>::SharedPtr srv_step_;
  rclcpp::Service<srv::Teleport>::SharedPtr srv_teleport_;
  rclcpp::Service<srv::SetSurface>::SharedPtr srv_surface_;
  rclcpp::Service<srv::SetContact>::SharedPtr srv_contact_;
  rclcpp::TimerBase::SharedPtr timer_, marker_timer_, status_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<CrawlerSimNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("crawler_sim"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
