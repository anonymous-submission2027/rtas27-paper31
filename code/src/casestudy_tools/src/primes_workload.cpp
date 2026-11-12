#include "casestudy_tools/primes_workload.hpp"

#include <iostream>

#include "preempt_executor/preempt_executor.hpp"

ktimeunit get_thread_time(struct timespec* currTime) {
    clockid_t threadClockId;
    pthread_getcpuclockid(pthread_self(), &threadClockId);
    clock_gettime(threadClockId, currTime);
    return currTime->tv_nsec / 1000000.0 + currTime->tv_sec * 1000.0;
}

#define DUMMY_LOAD_ITER 100000
#define DUMMY_CALIB_BASE 100

// a LO job that overruns C_LO is dropped by the executor's watchdog. a running
// callback can't be killed safely from outside, so the load polls
// current_job_dropped() and stops early instead.
bool dummy_load(double load_ms) {
    int i, j;
    int calib =
        static_cast<int>(DummyLoadCalibration::getCalibration() * load_ms / DUMMY_CALIB_BASE);
    for (j = 0; j < calib; j++) {
        if (current_job_dropped()) {
            return false;
        }
        for (i = 0; i < DUMMY_LOAD_ITER; i++) {
            __asm__ volatile("nop");
        }
    }
    return true;
}

void calibrate_dummy_load() {
    int dummy_load_calib = 1;
    DummyLoadCalibration::setCalibration(dummy_load_calib);
    while (1) {
        timeval ctime, ftime;
        int duration_us;
        gettimeofday(&ctime, nullptr);
        dummy_load(DUMMY_CALIB_BASE);  // 100ms
        gettimeofday(&ftime, nullptr);
        duration_us = (ftime.tv_sec - ctime.tv_sec) * 1000000 + (ftime.tv_usec - ctime.tv_usec);
        std::cout << "dummy_load_calib: " << dummy_load_calib << " (duration_us: " << duration_us
                  << " us)" << std::endl;
        if (abs(duration_us - DUMMY_CALIB_BASE * 1000) < 500) {  // 500us tolerance
            break;
        }
        if (duration_us == 0) {
            dummy_load_calib *= 2;
        } else {
            dummy_load_calib = DUMMY_CALIB_BASE * 1000 * dummy_load_calib / duration_us;
        }
        if (dummy_load_calib <= 0) {
            dummy_load_calib = 1;
        }
        DummyLoadCalibration::setCalibration(dummy_load_calib);
    }
}

int DummyLoadCalibration::calibration_ = 1;
double DummyLoadCalibration::run_scale_ = 1.0;

int DummyLoadCalibration::getCalibration() { return static_cast<int>(calibration_ * run_scale_); }

void DummyLoadCalibration::setCalibration(int calib) { calibration_ = calib; }

void DummyLoadCalibration::setRunScale(double scale) { run_scale_ = scale; }
