#pragma once
#include <Eigen/Dense>

class RobotModel{
    public:
    Eigen::Vector3d predict(const Eigen::Vector3d& robot_state, double v_robot, double omega_robot, double dt)const;
};