#pragma once
#include <Eigen/Dense>
#include "RobotModel.hpp"

class RobotSimulator{
    public:
    explicit RobotSimulator(const Eigen::Vector3d& initial_state);
    const Eigen::Vector3d& getState() const;
    void step(double v, double omega, double dt);
    private:
    Eigen::Vector3d robot_state_;
    RobotModel model_;

};