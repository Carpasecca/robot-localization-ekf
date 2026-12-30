#include "ExtendedKalmanFilter.hpp"
#include <stdexcept>
#include <cmath>
//Constructor
ExtendedKalmanFilter::ExtendedKalmanFilter(const Eigen::Matrix2d& M, const Eigen::Matrix2d& R)
: M_(M), R_(R), filter_initialized_(false){}

//Initialization of the filter
void ExtendedKalmanFilter::initialize(const Eigen::Vector3d& robot_init_state, const Eigen::Matrix3d& init_P){
    robot_state_ = robot_init_state;
    P_ = init_P;
    filter_initialized_ = true;
}

//Prediction step
void ExtendedKalmanFilter::predict(double v, double omega, double dt){
    if(!filter_initialized_){
        throw std::runtime_error("EKF must be initialized before prediction");
    }

    const double theta = robot_state_(2);
    Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
    F(0,2) = -v*std::sin(theta)*dt;
    F(1,2) = v*std::cos(theta)*dt;
    Eigen::Matrix<double, 3, 2> G;
    G << std::cos(theta)*dt, 0,
         std::sin(theta)*dt, 0,
                          0, dt;

    robot_state_ = model_.predict(robot_state_, v, omega, dt);
    P_ = F * P_ * F.transpose() + G*M_*G.transpose();
    
}

const Eigen::Vector3d& ExtendedKalmanFilter::getRobotState() const {
    return robot_state_;
}

const Eigen::Matrix3d& ExtendedKalmanFilter::getCovariance() const {
    return P_;
}

void ExtendedKalmanFilter::update(const Eigen::Vector2d& gps_measurement){
    if(!filter_initialized_){
        throw std::runtime_error("EKF must be initialized before correction");
    }
    Eigen::Matrix<double, 2, 3> H;
    H << 1, 0, 0,
         0, 1, 0;
    const Eigen::Vector2d innovation = gps_measurement - H*robot_state_;
    const Eigen::Matrix2d S = H*P_*H.transpose() + R_;
    const Eigen::Matrix<double, 2, 3> solved =
    S.ldlt().solve((P_ * H.transpose()).transpose());
    const Eigen::Matrix<double, 3, 2> K = solved.transpose();
    robot_state_ += K*innovation;
    const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d A = (I - K*H);
    P_ = A*P_*A.transpose() + K*R_*K.transpose();

    
}