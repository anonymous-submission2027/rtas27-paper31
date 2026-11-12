#include "casestudy_tools/node_runtime_params.hpp"

#include <algorithm>

double NodeRuntimeParams::sampleStandardNormal() {
    std::uniform_real_distribution<> uniform(0.0, 1.0);
    double u1 = uniform(generator_);
    double u2 = uniform(generator_);
    // Box-Muller
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
}

double NodeRuntimeParams::customNormal(double loc, double scale) {
    std::normal_distribution<double> normal(loc, scale);
    return normal(generator_);
}

double NodeRuntimeParams::sampleSkewNormal() {
    double u0 = sampleStandardNormal();
    double v = sampleStandardNormal();
    double delta = shape_ / std::sqrt(1.0 + shape_ * shape_);
    double u1 = delta * u0 + std::sqrt(1.0 - delta * delta) * v;
    double z = (u0 >= 0) ? u1 : -u1;
    double result = location_ + scale_ * z;
    // Multiplicative spread + OpenSimplex-driven noise, matching the newer
    // harness's generator exactly.
    double simnoiseval = simplexnoise_.eval(result * noise_scale_, 0);
    result *= customNormal(1.0, 0.1);
    result += simnoiseval * noise_amp_;
    return result;
}

double NodeRuntimeParams::sample() {
    double s = sampleSkewNormal();
    if (s <= 0) {
        return 0;
    }
    if (s >= cutoff_) {
        return cutoff_;
    }
    return s;
}