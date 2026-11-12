#ifndef CASESTUDY_TOOLS_NODE_RUNTIME_PARAMS_HPP
#define CASESTUDY_TOOLS_NODE_RUNTIME_PARAMS_HPP

#include <OpenSimplexNoise/OpenSimplexNoise.h>

#include <cmath>
#include <cstdint>
#include <random>

// Realistic execution-time generator. A skewed-normal draw (location, scale,
// shape) with OpenSimplex-noise shaping and a hard cutoff cap. The cutoff is
// the WCET the sampler will ever return, which makes it a natural C_HI for an
// MC scheduler that uses C_LO as its BLUE budget.
//
// Cherry-picked (verbatim in spirit) from newer_casestudy_harness/casestudy_tools.
class NodeRuntimeParams {
public:
    NodeRuntimeParams(double location, double scale, double shape, double cutoff,
        int64_t simplex_seed, double noise_scale = 0.25, double noise_amp = 0.7)
        : location_(location),
          scale_(scale),
          shape_(shape),
          cutoff_(cutoff),
          simplex_seed_(simplex_seed),
          noise_scale_(noise_scale),
          noise_amp_(noise_amp),
          generator_(rd_()),
          simplexnoise_(simplex_seed) {}

    double get_location() const { return location_; }
    double get_scale() const { return scale_; }
    double get_shape() const { return shape_; }
    double get_cutoff() const { return cutoff_; }
    int64_t get_simplex_seed() const { return simplex_seed_; }
    double get_noise_scale() const { return noise_scale_; }
    double get_noise_amp() const { return noise_amp_; }

    // One execution-time sample, in the same units the constructor was given
    // (milliseconds for our purposes). Clamped to [0, cutoff].
    double sample();

private:
    const double location_;
    const double scale_;
    const double shape_;
    const double cutoff_;

    const int64_t simplex_seed_;
    const double noise_scale_;
    const double noise_amp_;

    std::random_device rd_;
    std::mt19937 generator_;
    OpenSimplexNoise::Noise simplexnoise_;

    double sampleStandardNormal();
    double customNormal(double loc, double scale);
    double sampleSkewNormal();
};

#endif  // CASESTUDY_TOOLS_NODE_RUNTIME_PARAMS_HPP