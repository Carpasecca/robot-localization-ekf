#pragma once
#include <Eigen/Dense>
#include "RobotModel.hpp"

class ExtendedKalmanFilter{
    public:
    ExtendedKalmanFilter(const Eigen::Matrix3d& Q, const Eigen::Matrix2d& R);
    void initialize(const Eigen::Vector3d& robot_init_state, 
                    const Eigen::Matrix3d& init_P);
    
    void predict(double v, double omega, double dt);

    void update(const Eigen::Vector2d& gps_measurement);
    
    const Eigen::Vector3d& getRobotState() const;

    const Eigen::Matrix3d& getCovariance() const;
    
    private:
    Eigen::Vector3d robot_state_;
    Eigen::Matrix3d P_;
    Eigen::Matrix3d Q_;
    Eigen::Matrix2d R_;
    bool filter_initialized_;
    RobotModel model_;

};