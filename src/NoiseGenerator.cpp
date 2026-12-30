#include "NoiseGenerator.hpp"

NoiseGenerator::NoiseGenerator(const double standard_dev)
: generator_(std::random_device{}()), distribution_(0.0,standard_dev){};

double NoiseGenerator::generate(){
    return distribution_(generator_);
}