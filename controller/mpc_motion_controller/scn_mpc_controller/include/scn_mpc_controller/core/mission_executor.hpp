// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>
#include <vector>
#include <Eigen/Core>

#include "scn_mpc_controller/core/mission.hpp"
#include "scn_mpc_controller/core/mission_supervisor.hpp"


namespace scn_mpc_controller::core
{

enum class MissionExecutionStatus
{
    Idle,
    Running,
    Completed,
    Emergency
};

enum class MissionMotionMode
{
    WaitingForStop,
    Rotating,
    Tracking,
};

struct MissionExecutionParameters
{
    MissionSupervisorParameters supervisor{};
    // Tolerances in avoiding edge cases
    double rotation_completion_tolerance{0.025};
    double stopped_angular_velocity_tolerance{0.02};
    double arrival_tolerance{0.025};
};

struct MissionExecutionState
{
    MissionExecutionStatus status{MissionExecutionStatus::Idle};
    MissionMotionMode motion_mode{MissionMotionMode::Tracking};

    std::vector<MissionSegment> segments;
    std::size_t active_segment_index{0U}; // 0 unsigned int

    double progress{0.0};
    Eigen::VectorXd previous_mpc_decision;
    Input previous_command{};
};

// Create the runtime state for a new mission.
MissionExecutionState startMissionExecution(std::vector<MissionSegment> segments, const State& current_state,
    double measured_linear_velocity, const MissionSupervisorParameters& supervisor_params);

// Update mission progress and discrete execution mode.
void updateMissionExecution(MissionExecutionState& execution, const State& current_state, const double measured_linear_velocity,
    const double measured_angular_velocity, const MissionExecutionParameters& parameters);

// Enter the emergency state and discard the MPC warm start.
void requestMissionEmergency(MissionExecutionState& execution);

// Return the tool-state bitmask associated with the active segment (zero if inactive).
std::uint8_t activeToolState(const MissionExecutionState& execution) noexcept;

// Return the execution state to its empty idle condition.
void resetMissionExecution(MissionExecutionState& state);

} // namespace scn_mpc_controller::core
