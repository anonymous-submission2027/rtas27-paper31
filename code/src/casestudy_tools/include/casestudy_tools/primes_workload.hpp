#ifndef CASESTUDY_TOOLS_PRIMES_WORKLOAD_HPP
#define CASESTUDY_TOOLS_PRIMES_WORKLOAD_HPP

#include <sys/time.h>
#include <time.h>

#include <cstdio>

typedef double ktimeunit;

// Calibration is a per-process integer scaling factor so that
// dummy_load(100) takes ~100ms on whatever host we're on. setRunScale then
// derates it (e.g. 0.99) to leave headroom for scheduler work. returns false if
// the executor dropped the job partway through, so the caller skips its output.
bool dummy_load(double load_ms);
void calibrate_dummy_load();

class DummyLoadCalibration {
public:
    static int getCalibration();
    static void setCalibration(int calib);
    static void setRunScale(double scale);

private:
    static int calibration_;
    static double run_scale_;
};

ktimeunit get_thread_time(struct timespec* currTime);

#endif  // CASESTUDY_TOOLS_PRIMES_WORKLOAD_HPP
