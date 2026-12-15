// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cmath>

#include "crawler_sim_core/types.hpp"

namespace crawler_sim
{

/// Rigid body and track geometry. Defaults follow HullKlinSSim dimensions
/// (0.5 x 0.3 x 0.1 body, 0.3 m track separation).
struct BodyParams
{
  double mass{15.0};                 ///< [kg]
  double inertia_zz{0.43};           ///< yaw inertia about the contact-plane normal [kg m^2]
  double com_height{0.06};           ///< centre of mass height above the contact plane [m]
  double track_separation{0.30};     ///< distance between track centre lines [m]
  double track_contact_length{0.50}; ///< length of track in contact with the hull [m]
  int contact_segments{5};           ///< contact points per track (skid-steer resistance)
};

/// DC motor + gearbox + sprocket, with the driver's PI speed loop.
struct MotorParams
{
  double gear_ratio{50.0};          ///< motor speed / sprocket speed
  double sprocket_radius{0.04};     ///< [m]
  double rotor_inertia{1.0e-5};     ///< rotor + gearbox + belt, reflected to the motor shaft [kg m^2]
  double viscous_friction{1.0e-5};  ///< [N m s/rad] on the motor shaft
  double coulomb_friction{0.005};   ///< [N m] on the motor shaft
  double coulomb_velocity{1.0};     ///< regularisation speed for the Coulomb term [rad/s]
  double torque_constant{0.05};     ///< [N m/A]
  double back_emf_constant{0.05};   ///< [V s/rad]
  double winding_resistance{0.5};   ///< [Ohm]
  double bus_voltage{48.0};         ///< [V]
  double current_limit{10.0};       ///< [A]
  double speed_kp{0.01};            ///< driver PI proportional gain [A/(rad/s)]
  double speed_ki{0.2};             ///< driver PI integral gain [A/rad]
  double gear_efficiency{1.0};      ///< gearbox + belt: load torque / eta when driving it, * eta when back-driven

  double trackSpeed(double motor_speed) const { return motor_speed * sprocket_radius / gear_ratio; }
  double motorSpeed(double track_speed) const { return track_speed * gear_ratio / sprocket_radius; }
  /// Torque of a track force [N] on the motor shaft, through the gearbox losses: a load-proportional
  /// friction, regularised like the Coulomb term (standing: the load itself, no limit cycle of the
  /// speed loop).
  double loadTorque(double track_force, double motor_speed) const
  {
    const double tau = sprocket_radius / gear_ratio * track_force;
    if (gear_efficiency >= 1.0) return tau;
    const double w = std::tanh(motor_speed / coulomb_velocity);
    const bool driving = tau * w > 0.0;
    return tau * (driving ? 1.0 + (1.0 / gear_efficiency - 1.0) * std::abs(w) : 1.0 - (1.0 - gear_efficiency) * std::abs(w));
  }
};

/// Track/hull friction (LuGre bristle model, normalised by normal load) and magnetic adhesion.
/// The friction coefficients depend on the place on the hull: see ContactProperties.
struct ContactParams
{
  double stribeck_velocity{0.01};  ///< [m/s]
  double sigma0{500.0};            ///< bristle stiffness per unit normal load [1/m]
  double sigma1{10.0};             ///< bristle damping per unit normal load [s/m]
  double sigma2{0.0};              ///< viscous friction per unit normal load [s/m]
  double adhesion_force{800.0};    ///< total magnetic adhesion [N]
  double lateral_friction_ratio{1.0};  ///< sideways / along-track friction (track structure); 1 = isotropic
};

/// Command shaping done by the robot's on-board controller before the motor drivers.
struct DriveParams
{
  double command_rate{100.0};     ///< [Hz]
  double max_track_speed{0.4};    ///< [m/s]
  double max_track_accel{2.0};    ///< [m/s^2]
  double command_timeout{0.5};    ///< external commands older than this are zeroed [s]
};

struct CrawlerParams
{
  BodyParams body;
  MotorParams motor;
  ContactParams contact;
  double gravity{9.81};
};

/// Thresholds used to derive ground-truth slip labels from the continuous slip state.
struct SlipLabelParams
{
  double track_slip_velocity{0.01};    ///< |track speed - ground speed| above this -> track slip [m/s]
  double lateral_slip_velocity{0.01};  ///< |lateral body velocity| above this -> side slip [m/s]
  double slide_velocity{0.005};        ///< body moving while tracks (nearly) still -> sliding [m/s]
};

}  // namespace crawler_sim
