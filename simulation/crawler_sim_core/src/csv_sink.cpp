// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/io/csv_sink.hpp"

#include <filesystem>
#include <stdexcept>

namespace crawler_sim
{

namespace
{
std::FILE* openCsv(const std::filesystem::path& p, const char* header)
{
  std::FILE* f = std::fopen(p.c_str(), "w");
  if (!f) {
    throw std::runtime_error("cannot open " + p.string());
  }
  std::fprintf(f, "%s\n", header);
  return f;
}
}  // namespace

CsvSink::CsvSink(const std::string& dir)
{
  std::filesystem::create_directories(dir);
  const std::filesystem::path d(dir);
  state_ = openCsv(d / "truth_state.csv",
                   "t,x,y,psi,u,v,r,ax_body,ay_body,yaw_accel,"
                   "px_world,py_world,pz_world,qw_world,qx_world,qy_world,qz_world,"
                   "motor_speed_ref_l,motor_speed_ref_r,motor_speed_l,motor_speed_r,current_l,current_r,"
                   "track_speed_l,track_speed_r,ground_speed_l,ground_speed_r,slip_velocity_l,slip_velocity_r,"
                   "slip_ratio_l,slip_ratio_r,force_x_l,force_y_l,force_x_r,force_y_r,normal_l,normal_r,"
                   "sliding_points_l,sliding_points_r,normal_total,"
                   "label_slip_l,label_slip_r,label_lateral_slip,label_sliding,label_detached");
  timing_ = openCsv(d / "truth_timing.csv",
                    "gateway_seq,channel,measurement_id,trigger_id,fresh,payload_stale,"
                    "t_s,t_r,t_q,t_tx,t_g,t_stamp,t_out,stamp,"
                    "truth_0,truth_1,truth_2,truth_3,value_0,value_1,value_2,value_3");
  imu_ = openCsv(d / "obs_imu.csv", "seq,stamp,stamp_raw,channel,x,y,z,arrival");
  incl_ = openCsv(d / "obs_inclinometer.csv", "seq,stamp,stamp_raw,angle_x,angle_y,angle_z,arrival");
  incl_acc_ = openCsv(d / "obs_inclinometer_accel.csv", "seq,stamp,stamp_raw,x,y,z,temperature,arrival");
  std::string motor_header = "seq,stamp,stamp_raw";
  for (const char* side : {"l", "r"}) {
    for (const char* col : {"enc_valid", "enc_fresh", "counts", "rpm", "temp", "cur_valid", "cur_fresh", "current",
                            "current_filt", "volt_valid", "volt_fresh", "v_power", "v_logic"}) {
      motor_header += std::string(",") + col + "_" + side;
    }
  }
  motor_header += ",arrival";
  motor_ = openCsv(d / "obs_motor_status.csv", motor_header.c_str());
}

CsvSink::~CsvSink()
{
  for (std::FILE* f : {state_, timing_, imu_, incl_, incl_acc_, motor_}) {
    if (f) std::fclose(f);
  }
}

void CsvSink::onState(const StateTruth& st)
{
  const TruthSnapshot& s = st.snap;
  const auto& d = s.diag;
  const Quat q(s.R_WB);
  std::fprintf(state_,
               "%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
               "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
               "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
               "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
               "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
               "%d,%d,%.6f,"
               "%d,%d,%d,%d,%d\n",
               s.t, s.x, s.y, s.psi, s.u, s.v, s.r, s.accel_body.x(), s.accel_body.y(), s.yaw_accel,
               s.p_W.x(), s.p_W.y(), s.p_W.z(), q.w(), q.x(), q.y(), q.z(),
               s.motor_speed_ref[0], s.motor_speed_ref[1], d.side[0].motor_speed, d.side[1].motor_speed,
               d.side[0].motor_current, d.side[1].motor_current,
               d.side[0].track_speed, d.side[1].track_speed, d.side[0].ground_speed, d.side[1].ground_speed,
               d.side[0].slip_velocity, d.side[1].slip_velocity,
               d.side[0].slip_ratio, d.side[1].slip_ratio, d.side[0].force.x(), d.side[0].force.y(),
               d.side[1].force.x(), d.side[1].force.y(), d.side[0].normal_load, d.side[1].normal_load,
               d.side[0].sliding_points, d.side[1].sliding_points, d.normal_total,
               st.labels.track_slip[0], st.labels.track_slip[1], st.labels.lateral_slip, st.labels.sliding,
               st.labels.detached);
}

void CsvSink::onImu(const ObsVector3& o)
{
  std::fprintf(imu_, "%llu,%.6f,%lld,%s,%.9f,%.9f,%.9f,%.9f\n", static_cast<unsigned long long>(o.seq), o.stamp,
               static_cast<long long>(o.stamp_raw), channelName(o.channel), o.value.x(), o.value.y(), o.value.z(),
               o.arrival);
}

void CsvSink::onInclination(const ObsInclination& o)
{
  std::fprintf(incl_, "%llu,%.6f,%lld,%.9f,%.9f,%.9f,%.9f\n", static_cast<unsigned long long>(o.seq), o.stamp,
               static_cast<long long>(o.stamp_raw), o.angles.x(), o.angles.y(), o.angles.z(), o.arrival);
}

void CsvSink::onInclinometerAccel(const ObsInclinometerAccel& o)
{
  std::fprintf(incl_acc_, "%llu,%.6f,%lld,%.9f,%.9f,%.9f,%.2f,%.9f\n", static_cast<unsigned long long>(o.seq),
               o.stamp, static_cast<long long>(o.stamp_raw), o.accel.x(), o.accel.y(), o.accel.z(), o.temperature,
               o.arrival);
}

void CsvSink::onMotorStatus(const ObsMotorStatus& o)
{
  std::fprintf(motor_, "%llu,%.6f,%lld", static_cast<unsigned long long>(o.seq), o.stamp,
               static_cast<long long>(o.stamp_raw));
  for (const ObsMotorChannel& m : o.motor) {
    std::fprintf(motor_, ",%d,%d,%lld,%.3f,%.3f,%d,%d,%.4f,%.4f,%d,%d,%.3f,%.3f", m.encoder_valid, m.encoder_fresh,
                 static_cast<long long>(m.position_counts), m.velocity_rpm, m.temperature, m.current_valid,
                 m.current_fresh, m.current, m.current_filtered, m.voltage_valid, m.voltage_fresh, m.voltage_power,
                 m.voltage_logic);
  }
  std::fprintf(motor_, ",%.9f\n", o.arrival);
}

void CsvSink::onTiming(const TimingTruth& t)
{
  const Measurement& m = *t.measurement;
  auto at = [](const std::vector<double>& v, std::size_t i) { return i < v.size() ? v[i] : kNaN; };
  std::fprintf(timing_,
               "%llu,%s,%llu,%llu,%d,%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
               static_cast<unsigned long long>(t.gateway_seq), channelName(t.channel),
               static_cast<unsigned long long>(m.id), static_cast<unsigned long long>(t.trigger_id), t.fresh,
               t.payload_stale, m.t_s, m.t_r, m.t_q, m.t_tx, m.t_g, t.t_stamp, t.t_out, t.stamp, at(m.truth, 0),
               at(m.truth, 1), at(m.truth, 2), at(m.truth, 3), at(m.value, 0), at(m.value, 1), at(m.value, 2),
               at(m.value, 3));
}

}  // namespace crawler_sim
