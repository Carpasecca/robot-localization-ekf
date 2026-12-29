#include "RobotModel.hpp"
#include <cmath>


Eigen::Vector3d RobotModel::predict(const Eigen::Vector3d& robot_state, double v_robot, double omega_robot, double dt)const{
    Eigen::Vector3d predicted_robot_state;
    const double robot_x = robot_state(0);
    const double robot_y = robot_state(1);
    const double robot_theta = robot_state(2);
    predicted_robot_state(0) = robot_x + v_robot*std::cos(robot_theta)*dt;
    predicted_robot_state(1) = robot_y + v_robot*std::sin(robot_theta)*dt;
    predicted_robot_state(2) = robot_theta + omega_robot*dt;
    return predicted_robot_state;
}


