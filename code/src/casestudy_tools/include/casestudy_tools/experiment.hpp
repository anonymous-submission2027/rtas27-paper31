#ifndef CASESTUDY_TOOLS_EXPERIMENT_HPP
#define CASESTUDY_TOOLS_EXPERIMENT_HPP

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>
#include <vector>

#include "casestudy_tools/node_runtime_params.hpp"
#include "casestudy_tools/test_nodes.hpp"
#include "preempt_executor/preempt_executor.hpp"
#include "simple_timer/rt-sched.hpp"

// One task in a case-study taskset. Per-task parameters only — the executor
// derives priorities itself (EDF + fpEDF), so there is no priority field and
// no chain-membership-driven scheduling here. chain_id is annotation for the
// logs only.
struct TaskDecl {
    std::string name;
    uint64_t period_us;  // T — the baseline. set_params writes it and is never overwritten.

    uint64_t c_lo_us;  // BLUE budget. Watchdog is armed at this; a job that
                       // exceeds it fires the overrun signal.

    // Optional stochastic-execution-time generator. When nullptr, the callback
    // runs dummy_load(c_lo_us / 1000) deterministically. When set, the callback
    // runs dummy_load(params->sample()), and C_HI for the executor is taken
    // from params->get_cutoff() (the WCET cap by construction).
    std::shared_ptr<NodeRuntimeParams> runtime_params = nullptr;

    // HI or LO. Matches preempt_executor::TaskCriticality values.
    int task_crit = 0;  // 0 = LO, 1 = HI (mirrors enum in preempt_executor.hpp)

    // HI-only: close-mode period (close axis). 0 if unused.
    uint64_t period_cl_us = 0;
    // LO-only: background period (every mode but BLUE). 0 if unused.
    uint64_t period_bg_us = 0;

    // Topology — annotation only, NOT used by the scheduler.
    int chain_id = -1;

    // If true, this is a publisher (timer-driven). If false, it's a worker
    // (subscription-driven) and subscribe_topic must be set.
    bool is_timer = true;
    std::string subscribe_topic;  // worker only
    std::string publish_topic;    // publisher and worker; defaults to name if empty
};

// A scheduled toggle of the physics axis (requested_close). The harness fires
// these off a wall-clock thread that started at the beginning of spin.
struct PhysicsEvent {
    uint64_t at_us;  // wall-clock offset from spin start
    bool close;      // true = raise requested_close, false = lower
};

struct ExperimentConfig {
    std::vector<TaskDecl> tasks;
    std::vector<PhysicsEvent> physics_events;

    // fpEDF m. Set below the container's physical core count (see DESIGN_DOC §11.1).
    int num_processors = 2;

    // x. HI tasks run at x * their period in every mode but RED, banking slack.
    double scaling_factor = 1.0;

    // 0 = run until a callback calls rclcpp::shutdown() (the count_max_ ceiling).
    // Otherwise the harness's control thread calls shutdown at spin_duration_us.
    uint64_t spin_duration_us = 0;

    // Calibration derate. Default matches newer_casestudy_harness.
    double run_scale = 0.99;

    // results/<results_name>/<file>_preempt.json
    std::string results_name = "casestudy_mc";
    std::string file_name = "default";
};

// Parallel-array form of the taskset, mirroring the older harness's
// ExperimentConfig (chain_lengths / node_ids / node_runtimes / node_lomodes /
// node_runtime_params). Per-callback fields are indexed by node_id; topology
// is described once via node_ids, where each chain is a list of node ids and
// the first id in each chain is the timer/publisher. Workers default to
// subscribing to the previous node in their chain and publishing their own
// name.
//
// Use this when the taskset is regular enough to express tabularly; fall
// back to std::vector<TaskDecl> for irregular cases (one-to-many, custom
// topic names, etc.).
struct TaskArrayConfig {
    // topology: chain -> list of node ids. First node of each chain is a timer.
    std::vector<std::vector<uint32_t>> node_ids;

    // Per-callback arrays, indexed by node_id.
    std::vector<uint64_t> node_period_us;
    std::vector<uint64_t> node_c_lo_us;
    std::vector<int> node_task_crit;           // 0 = LO, 1 = HI. Defaults to LO.
    std::vector<uint64_t> node_period_cl_us;   // HI only. 0 if not HI.
    std::vector<uint64_t> node_period_bg_us;   // LO only. 0 if not LO.

    // Optional. nullptr entries (or empty vector) fall back to deterministic
    // dummy_load(c_lo). When set, C_HI = runtime_params->get_cutoff().
    std::vector<std::shared_ptr<NodeRuntimeParams>> node_runtime_params;

    // Optional. Defaults to "node_<id>".
    std::vector<std::string> node_names;
};

// Build std::vector<TaskDecl> from the parallel-array form. Infers
// is_timer / subscribe_topic / publish_topic from chain topology.
std::vector<TaskDecl> build_task_decls(const TaskArrayConfig& src);

class MCExperiment {
public:
    explicit MCExperiment(ExperimentConfig config);

    // Run spin() on the calling thread (the CFS spin thread — must NOT be
    // SCHED_FIFO; see DESIGN_DOC §11.1). Spawns an internal control thread to
    // drive physics_events and (if set) spin_duration_us. Blocks until
    // rclcpp::shutdown() fires.
    void run();

    // Collect every CaseStudyNode::logger + executor->logger + harness _logger
    // and write results/<results_name>/<file>_preempt.json. Same {entry, time}
    // line format as the older harness, so analysis.ipynb continues to parse.
    void write_logs_to_file();

    std::shared_ptr<PreemptExecutor> get_executor() { return executor_; }

private:
    ExperimentConfig config_;
    std::shared_ptr<PreemptExecutor> executor_;
    std::shared_ptr<rclcpp::Node> host_node_;
    std::vector<std::shared_ptr<CaseStudyNode>> callbacks_;
    node_time_logger _logger;

    void build_taskset();
    void spawn_control_thread(std::atomic<bool>& running);
};

#endif  // CASESTUDY_TOOLS_EXPERIMENT_HPP
