// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "crawler_mpc_controller_plugins/controller_configuration.hpp"

namespace crawler_mpc_controller_plugins
{

namespace
{

namespace core = crawler_mpc_controller::core;

YAML::Node requiredGroup(const YAML::Node& parent, const char* key, const std::string& path)
{
    if (!parent || !parent.IsMap())
    {
        throw std::runtime_error(path + " must be a map");
    }

    const YAML::Node value = parent[key];
    if (!value || !value.IsMap())
    {
        throw std::runtime_error(path + "." + key + " must be a map");
    }

    return value;
}

std::string requiredString(const YAML::Node& parent, const char* key, const std::string& path)
{
    const YAML::Node value = parent[key];

    if (!value)
    {
        throw std::runtime_error(path + "." + key + " is required");
    }

    try
    {
        const std::string result = value.as<std::string>();
        if (result.empty())
        {
            throw std::runtime_error(path + "." + key + " must not be empty");
        }
        return result;
    }
    catch (const YAML::Exception&)
    {
        throw std::runtime_error(path + "." + key + " must be a string");
    }
}

double requiredFinite(const YAML::Node& parent, const char* key, const std::string& path)
{
    const YAML::Node value = parent[key];

    if (!value)
    {
        throw std::runtime_error(path + "." + key + " is required");
    }

    double result{};

    try
    {
        result = value.as<double>();
    }
    catch (const YAML::Exception&)
    {
        throw std::runtime_error(path + "." + key + " must be a number");
    }

    if (!std::isfinite(result))
    {
        throw std::runtime_error(path + "." + key + " must be finite");
    }

    return result;
}

double requiredPositive(const YAML::Node& parent, const char* key, const std::string& path)
{
    const double value = requiredFinite(parent, key, path);

    if (value <= 0.0)
    {
        throw std::runtime_error(path + "." + key + " must be greater than zero");
    }

    return value;
}

double requiredNonNegative(const YAML::Node& parent, const char* key, const std::string& path)
{
    const double value = requiredFinite(parent, key, path);

    if (value < 0.0)
    {
        throw std::runtime_error(path + "." + key + " must not be negative");
    }

    return value;
}

std::size_t requiredPositiveSize(const YAML::Node& parent, const char* key, const std::string& path)
{
    const YAML::Node value = parent[key];

    if (!value)
    {
        throw std::runtime_error(path + "." + key + " is required");
    }

    long long result{};

    try
    {
        result = value.as<long long>();
    }
    catch (const YAML::Exception&)
    {
        throw std::runtime_error(path + "." + key + " must be an integer");
    }

    if (result <= 0)
    {
        throw std::runtime_error(path + "." + key + " must be greater than zero");
    }

    return static_cast<std::size_t>(result);
}

std::vector<double> requiredDiagonal(const YAML::Node& parent, const char* key,
    std::size_t expected_size, bool strictly_positive, const std::string& path)
{
    const YAML::Node value = parent[key];

    if (!value || !value.IsSequence() || value.size() != expected_size)
    {
        throw std::runtime_error(path + "." + key + " must contain exactly " + std::to_string(expected_size) + " values");
    }

    std::vector<double> result;
    result.reserve(expected_size);

    for (std::size_t index = 0; index < expected_size; ++index)
    {
        double element{};

        try
        {
            element = value[index].as<double>();
        }
        catch (const YAML::Exception&)
        {
            throw std::runtime_error(path + "." + key + " contains a non-numeric value");
        }

        if (!std::isfinite(element) || (strictly_positive ? element <= 0.0 : element < 0.0))
        {
            throw std::runtime_error(path + "." + key + " contains an invalid weight");
        }

        result.push_back(element);
    }

    return result;
}

core::LqrWeights parseWeights(const YAML::Node& node, const std::string& path)
{
    const auto state = requiredDiagonal(node, "state_cost", 3U, false, path);
    const auto input = requiredDiagonal(node, "input_cost", 2U, true, path);
    const auto terminal = requiredDiagonal(node, "terminal_cost", 3U, false, path);

    core::LqrWeights weights;

    weights.state_cost.setZero();
    weights.state_cost.diagonal() << state[0], state[1], state[2];

    weights.input_cost.setZero();
    weights.input_cost.diagonal() << input[0], input[1];

    weights.terminal_cost.setZero();
    weights.terminal_cost.diagonal() << terminal[0], terminal[1], terminal[2];

    return weights;
}

core::ControlLimits parseLimits(const YAML::Node& node, const std::string& path)
{
    core::ControlLimits limits;

    limits.minimum_linear_velocity = requiredFinite(node, "minimum_linear_velocity", path);
    limits.maximum_linear_velocity = requiredFinite(node, "maximum_linear_velocity", path);
    limits.maximum_absolute_angular_velocity = requiredPositive(node, "maximum_absolute_angular_velocity", path);

    if (limits.minimum_linear_velocity > limits.maximum_linear_velocity)
    {
        throw std::runtime_error(path + ": minimum velocity exceeds maximum velocity");
    }

    if (limits.minimum_linear_velocity > 0.0 || limits.maximum_linear_velocity < 0.0)
    {
        throw std::runtime_error(path + ": zero velocity must be allowed");
    }

    return limits;
}

}  // namespace

MpcControllerConfiguration parseMpcControllerConfiguration(const YAML::Node& config)
{
    if (!config || !config.IsMap())
    {
        throw std::runtime_error("config must be a map");
    }

    MpcControllerConfiguration result;

    result.mission_input = requiredString(config, "blackboard_input", "config");
    result.odometry_input = requiredString(config, "blackboard_odometry_input", "config");
    result.command_output = requiredString(config, "blackboard_output", "config");
    result.cutting_output = requiredString(config, "blackboard_cutting_output", "config");

    const std::set<std::string> blackboard_names{result.mission_input, result.odometry_input, result.command_output, result.cutting_output};
    if (blackboard_names.size() != 4U)
    {
        throw std::runtime_error("Blackboard input and output names must be distinct");
    }

    result.max_odometry_age = requiredPositive(config, "max_odom_age_s", "config");

    auto& control = result.control;

    const YAML::Node timing = requiredGroup(config, "control", "config");
    control.dt = requiredPositive(timing, "dt", "control");
    control.horizon_steps = requiredPositiveSize(timing, "horizon_steps", "control");

    const YAML::Node reference = requiredGroup(config, "reference", "config");

    const YAML::Node tracking_reference = requiredGroup(reference, "tracking", "reference");
    control.tracking_reference.forward_cruise_speed = requiredPositive(tracking_reference, "forward_cruise_speed", "reference.tracking");
    control.tracking_reference.backward_cruise_speed = requiredPositive(tracking_reference, "backward_cruise_speed", "reference.tracking");
    control.tracking_reference.maximum_deceleration = requiredPositive(tracking_reference, "maximum_deceleration", "reference.tracking");

    const YAML::Node rotation_reference = requiredGroup(reference, "rotation", "reference");
    control.rotation_reference.maximum_angular_velocity = requiredPositive(rotation_reference, "maximum_angular_velocity", "reference.rotation");
    control.rotation_reference.maximum_angular_deceleration = requiredPositive(rotation_reference, "maximum_angular_deceleration", "reference.rotation");

    const YAML::Node execution = requiredGroup(config, "execution", "config");

    const YAML::Node supervisor = requiredGroup(execution, "supervisor", "execution");
    control.execution.supervisor.rotate_threshold = requiredNonNegative(supervisor, "rotate_threshold", "execution.supervisor");
    control.execution.supervisor.stopped_linear_velocity_tolerance = requiredNonNegative(supervisor, "stopped_linear_velocity_tolerance", "execution.supervisor");

    control.execution.rotation_completion_tolerance = requiredNonNegative(execution, "rotation_completion_tolerance", "execution");
    control.execution.stopped_angular_velocity_tolerance = requiredNonNegative(execution, "stopped_angular_velocity_tolerance", "execution");
    control.execution.arrival_tolerance = requiredNonNegative(execution, "arrival_tolerance", "execution");

    if (control.execution.rotation_completion_tolerance > control.execution.supervisor.rotate_threshold)
    {
        throw std::runtime_error("rotation_completion_tolerance must not exceed rotate_threshold");
    }

    const YAML::Node weights = requiredGroup(config, "weights", "config");
    control.tracking_weights = parseWeights(requiredGroup(weights, "tracking", "weights"), "weights.tracking");
    control.rotation_weights = parseWeights(requiredGroup(weights, "rotation", "weights"), "weights.rotation");

    const YAML::Node limits = requiredGroup(config, "limits", "config");
    control.tracking_limits = parseLimits(requiredGroup(limits, "tracking", "limits"), "limits.tracking");
    control.rotation_limits = parseLimits(requiredGroup(limits, "rotation", "limits"), "limits.rotation");

    const YAML::Node acceleration = requiredGroup(config, "acceleration_limits", "config");
    control.acceleration_limits.maximum_linear_acceleration = requiredPositive(acceleration, "maximum_linear_acceleration", "acceleration_limits");
    control.acceleration_limits.maximum_angular_acceleration = requiredPositive(acceleration, "maximum_angular_acceleration", "acceleration_limits");

    const YAML::Node solver = requiredGroup(config, "solver", "config");
    control.qp_options.maximum_iterations = requiredPositiveSize(solver, "maximum_iterations", "solver");
    control.qp_options.tolerance = requiredPositive(solver, "tolerance", "solver");

    if (control.tracking_reference.forward_cruise_speed > control.tracking_limits.maximum_linear_velocity)
    {
        throw std::runtime_error("Forward cruise speed exceeds its control limit");
    }

    if (control.tracking_reference.backward_cruise_speed > std::abs(control.tracking_limits.minimum_linear_velocity))
    {
        throw std::runtime_error("Backward cruise speed exceeds its control limit");
    }

    if (control.rotation_reference.maximum_angular_velocity > control.rotation_limits.maximum_absolute_angular_velocity)
    {
        throw std::runtime_error("Rotation reference exceeds its control limit");
    }

    return result;
}

}  // namespace crawler_mpc_controller_plugins
