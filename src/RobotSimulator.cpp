#include "RobotSimulator.hpp"

void RobotSimulator::step(double v, double omega, double dt){
    robot_state_ = model_.predict(robot_state_, v, omega, dt);
}

const Eigen::Vector3d& RobotSimulator::getState() const{
    return robot_state_;
}

RobotSimulator::RobotSimulator(const Eigen::Vector3d& initial_state)
: robot_state_(initial_state){}