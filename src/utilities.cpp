/**
 * @file    utilities.cpp
 * @author  Jon Woolfrey
 * @email   jonathan.woolfrey@gmail.com
 * @date    August 2025
 * @version 2.0
 *
 * @brief   Useful functions for use in action servers.
 * 
 * @details This source file elaborates on the functions in include/Utilities.h
 * 
 * @copyright Copyright (c) 2025 Jon Woolfrey
 * 
 * @license GNU General Public License V3
 * 
 * @see https://github.com/Woolfrey/software_robot_library for more information on the SerialLinkBase class.
 * @see https://docs.ros.org/en/humble/index.html for ROS 2 documentation.
 */
 
#include <serial_link_action_server/utilities.hpp>

namespace serial_link_action_server {

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                          Convert a std::vector object to an Eigen::Matrix                      //
////////////////////////////////////////////////////////////////////////////////////////////////////
Eigen::Matrix<double,6,6>
vector_to_matrix(const std::vector<double> vector)
{
    Eigen::Matrix<double,6,6> matrix;  // Value to be returned
    
    if(vector.size() != 36)
    {
        throw std::invalid_argument("Expected a vector with 36 elements, but it had " + std::to_string(vector.size()) + ".");
    }

    // Fill matrix in row-major order
    for (std::size_t i = 0; i < 6; ++i)
    {
        for (std::size_t j = 0; j < 6; ++j)
        {
            matrix(i, j) = vector[i * 6 + j];
        }
    }
    
    return matrix;
}

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                      Get the control parameters from the ROS2 parameter server                 //
////////////////////////////////////////////////////////////////////////////////////////////////////
RobotLibrary::Control::SerialLinkParameters
load_control_parameters(const std::shared_ptr<rclcpp::Node> &node)
{
    RobotLibrary::Control::SerialLinkParameters parameters;
    auto &solver = parameters.solverOptions;

    // RobotLibrary specific:
    parameters.controlFrequency      = node->declare_parameter<double>("frequency", parameters.controlFrequency);
    parameters.minManipulability     = node->declare_parameter<double>("manipulability_threshold", parameters.minManipulability);
    parameters.maxJointAcceleration  = node->declare_parameter<double>("max_joint_acceleration", parameters.maxJointAcceleration);
    parameters.jointPositionGains    = node->declare_parameter<std::vector<double>>("joint_position_gains");
    parameters.jointVelocityGains    = node->declare_parameter<std::vector<double>>("joint_velocity_gains");
    parameters.cartesianPoseGain     = vector_to_matrix(node->declare_parameter<std::vector<double>>("cartesian_pose_gain"));
    parameters.cartesianVelocityGain = vector_to_matrix(node->declare_parameter<std::vector<double>>("cartesian_velocity_gain"));

    if (parameters.controlFrequency <= 0.0)
    {
        throw std::invalid_argument("Control frequency must be positive.");
    }

    // For the QP solver:
    solver.barrierReductionRate = node->declare_parameter<double>("barrier_reduction_rate", solver.barrierReductionRate);
    solver.initialBarrierScalar = node->declare_parameter<double>("initial_barrier_scalar", solver.initialBarrierScalar);
    solver.minimumStepSize      = node->declare_parameter<double>("minimum_step_size", solver.minimumStepSize);

    int maxIterations = node->declare_parameter<int>("maximum_iterations", static_cast<int>(solver.maximumIterations));

    if (maxIterations <= 0)
    {
        throw std::invalid_argument("Maximum iterations must be positive.");
    }

    solver.maximumIterations = static_cast<unsigned int>(maxIterations);

    double timeFraction = node->declare_parameter<double>("solver_time_fraction",
                                                          solver.maximumSolutionTime * parameters.controlFrequency);

    if (timeFraction <= 0.0 or timeFraction > 1.0)
    {
        throw std::invalid_argument("Solver time fraction must be in (0, 1].");
    }

    solver.maximumSolutionTime = 1.0; //timeFraction / parameters.controlFrequency;

    std::string method = node->declare_parameter<std::string>("method", "interior point");

    if (method == "interior point")
    {
        solver.method = QPSolver<double>::Options::Method::interiorPoint;
    }
    else if (method == "active set")
    {
        solver.method = QPSolver<double>::Options::Method::activeSet;
    }
    else
    {
        throw std::invalid_argument("Unknown solver method '" + method + "'. "
                                    "Options are 'interior point' or 'active set'.");
    }

    return parameters;
}

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                     Recursively update statistics for certain result messages                  //
////////////////////////////////////////////////////////////////////////////////////////////////////
void
update_statistics(serial_link_interfaces::msg::Statistics &statistics,
                  const double &newValue,
                  const unsigned int &n)
{
    statistics.min = std::min(statistics.min, newValue);
    statistics.max = std::max(statistics.max, newValue);
    
    if(n > 1)
    {
        statistics.mean = ((n-1) * statistics.mean + newValue) / n;
        
        double delta = newValue - statistics.mean;
        
        statistics.variance = ((n-2) * statistics.variance + (n / (n - 1)) * delta * delta ) / (n - 1);
    }
}

} // namespace
