// A case study for the Physics-Aware Mixed-Criticality Executor.
//
// Two chains (each a publisher + worker):
//   - Chain 0: HI. Tighter period in close mode, escalated budget under overrun.
//   - Chain 1: LO. Background period outside BLUE; a job that overruns its own
//     C_LO is dropped.
// A wall-clock schedule of physics events toggles the close axis. The HI
// chain's stochastic runtime (skew-normal cap'd at its WCET) periodically
// exceeds C_LO, driving the executor through GREEN/ORANGE/RED.
//
// Edit the #defines to experiment.
//
// Taskset declared in parallel-array form via TaskArrayConfig — mirrors the
// older harness's chain_lengths/node_ids/node_runtimes/node_lomodes flavour.

#include <chrono>
#include <cstdint>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "casestudy_tools/experiment.hpp"
#include "casestudy_tools/node_runtime_params.hpp"

// chain 0 — HI: physics-informed. Has a close period.
#define PUB1_C_LO_MS 40
#define PUB1_C_HI_MS 45
#define PUB1_PERIOD_MS 400
#define PUB1_PERIOD_CL_MS 200

#define WORKER1_C_LO_MS 40
#define WORKER1_C_HI_MS 45

// chain 1 — LO: no close period. Degrades to background.
#define PUB2_C_LO_MS 40
#define PUB2_C_HI_MS 45
#define PUB2_PERIOD_MS 400
#define PUB2_PERIOD_BG_MS 800

#define WORKER2_C_LO_MS 40
#define WORKER2_C_HI_MS 45

#define NUM_PROCESSORS 2
#define SCALING_FACTOR 1.0

#define SPIN_DURATION_US 20000000  // 20 s

// Check analysis notebook for details
#define RT_SCALE_MS 3
#define RT_SHAPE 2
#define RT_LOCATION_MS 35.0

#define MS_TO_US 1000

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    for (int i = 0; i < NUM_PROCESSORS; i++) {
        CPU_SET(i * 2, &cpuset);
    }
    int rc = pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
    if (rc != 0) {
        std::cerr << "Error calling pthread_setaffinity_np: " << rc << std::endl;
    }

    // Per-chain runtime sampler. Both chains use RT_LOCATION_MS (tuned so
    // ~75% of jobs finish <= C_LO); cutoff = C_HI per chain.
    auto hi_runtime = std::make_shared<NodeRuntimeParams>(
        /*location=*/RT_LOCATION_MS, RT_SCALE_MS, RT_SHAPE,
        /*cutoff=*/PUB1_C_HI_MS * 1.0, /*seed=*/1);
    auto lo_runtime = std::make_shared<NodeRuntimeParams>(
        /*location=*/RT_LOCATION_MS, RT_SCALE_MS, RT_SHAPE,
        /*cutoff=*/PUB2_C_HI_MS * 1.0, /*seed=*/2);

    auto ms_us = [](int ms) { return static_cast<uint64_t>(ms) * MS_TO_US; };

    // Parallel-array taskset. node_ids describes topology (first in each chain
    // is a timer/publisher, the rest are workers). Per-callback fields are
    // indexed by node id.
    //
    //   node 0: chain-0 publisher (HI)   node 1: chain-0 worker (HI)
    //   node 2: chain-1 publisher (LO)   node 3: chain-1 worker (LO)
    TaskArrayConfig taskset;
    taskset.node_ids = {{0, 1}, {2, 3}};

    // Period: workers carry the chain's period for annotation; the executor
    // only uses T from the publisher's timer for release timing.
    taskset.node_period_us = {
        ms_us(PUB1_PERIOD_MS),
        ms_us(PUB1_PERIOD_MS),
        ms_us(PUB2_PERIOD_MS),
        ms_us(PUB2_PERIOD_MS),
    };

    taskset.node_c_lo_us = {
        ms_us(PUB1_C_LO_MS),
        ms_us(WORKER1_C_LO_MS),
        ms_us(PUB2_C_LO_MS),
        ms_us(WORKER2_C_LO_MS),
    };

    // 1 = HI, 0 = LO. Chain 0 HI, chain 1 LO.
    taskset.node_task_crit = {1, 1, 0, 0};

    // HI-only close periods.
    taskset.node_period_cl_us = {
        ms_us(PUB1_PERIOD_CL_MS),
        ms_us(PUB1_PERIOD_CL_MS),
        0,
        0,
    };

    // LO-only background periods.
    taskset.node_period_bg_us = {
        0,
        0,
        ms_us(PUB2_PERIOD_BG_MS),
        ms_us(PUB2_PERIOD_BG_MS),
    };

    // Per-callback runtime sampler. nullptr entries fall back to deterministic
    // dummy_load(c_lo). Here every callback uses a sampler.
    taskset.node_runtime_params = {
        hi_runtime,
        hi_runtime,
        lo_runtime,
        lo_runtime,
    };

    // Explicit topic names so the publishers' topics are readable (the default
    // would be "node_0" / "node_2").
    taskset.node_names = {"publisher0", "worker0", "publisher1", "worker1"};

    ExperimentConfig config;
    config.tasks = build_task_decls(taskset);
    config.num_processors = NUM_PROCESSORS;
    config.scaling_factor = SCALING_FACTOR;
    config.spin_duration_us = SPIN_DURATION_US;
    config.run_scale = 1.0;
    config.results_name = "casestudy_mc";
    config.file_name = "mc0";

    // Physics event schedule — alternate the close axis every 3 s, so a 12 s
    // run gives three toggles (on at 3 s, off at 6 s, on at 9 s).
    bool close = true;
    for (uint64_t t = 3 * 1000000ULL; t < SPIN_DURATION_US; t += 3 * 1000000ULL) {
        config.physics_events.push_back({t, close});
        close = !close;
    }

    MCExperiment experiment(std::move(config));
    experiment.run();
    experiment.write_logs_to_file();

    rclcpp::shutdown();
    return 0;
}