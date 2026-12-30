#pragma once
#include <random>

class NoiseGenerator{
    public:
    explicit NoiseGenerator(const double standard_dev);
    double generate();
    private:
    std::mt19937 generator_;
    std::normal_distribution<double> distribution_;
};