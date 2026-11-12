#include "casestudy_tools/experiment.hpp"

#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <thread>

#include "casestudy_tools/primes_workload.hpp"
#include "casestudy_tools/test_nodes.hpp"

MCExperiment::MCExperiment(ExperimentConfig config) : config_(std::move(config)) {
    _logger = create_logger();
    executor_ = std::make_shared<PreemptExecutor>();
    executor_->num_processors = config_.num_processors;
    executor_->scaling_factor = config_.scaling_factor;
}

std::vector<TaskDecl> build_task_decls(const TaskArrayConfig& src) {
    // Determine the largest node_id referenced so we can size parallel arrays.
    uint32_t max_id = 0;
    for (const auto& chain : src.node_ids) {
        for (uint32_t id : chain) {
            if (id > max_id) max_id = id;
        }
    }
    size_t N = static_cast<size_t>(max_id) + 1;

    // Helpers that fall back to defaults when a parallel array is shorter
    // than the node-id space. Mirrors the older harness's doSetRuntimeParams
    // (nullptr-or-out-of-range means "don't set").
    auto get_u64 = [&](const std::vector<uint64_t>& v, size_t i, uint64_t def) {
        return (i < v.size()) ? v[i] : def;
    };
    auto get_int = [&](const std::vector<int>& v, size_t i, int def) {
        return (i < v.size()) ? v[i] : def;
    };
    auto get_str = [&](const std::vector<std::string>& v, size_t i, const std::string& def) {
        return (i < v.size() && !v[i].empty()) ? v[i] : def;
    };
    auto get_rt = [&](const std::vector<std::shared_ptr<NodeRuntimeParams>>& v,
                      size_t i) -> std::shared_ptr<NodeRuntimeParams> {
        return (i < v.size()) ? v[i] : nullptr;
    };

    // chain_index_of[node_id] -> which chain it belongs to (for chain_id
    // annotation). A node may appear in multiple chains; we record the first
    // chain it appears in (matching the older harness's "if it has been
    // created yet, continue" pass).
    std::vector<int> chain_index_of(N, -1);
    // topic_published_by[node_id] -> the topic to subscribe to if you are a
    // worker downstream of that publisher. For the first node in a chain,
    // this is "node_<id>" (or its custom name).
    std::vector<std::string> publish_topic_of(N);
    // For each chain, the previous node's id (so workers can default their
    // subscribe_topic). We track this per chain via a per-chain index.
    // is_timer_of[node_id] -> true if this node is the first in some chain.
    std::vector<bool> is_timer_of(N, false);
    // prev_node_in_chain[chain_id] -> index into node_ids[chain_id] of the
    // previously-processed node, for worker subscribe_topic defaults. Stored
    // as a map because chains may be declared non-contiguously.
    // Simpler: walk each chain in order and remember the publisher of each
    // worker's preceding node directly.
    std::vector<std::string> subscribe_topic_of(N);

    for (size_t chain_id = 0; chain_id < src.node_ids.size(); chain_id++) {
        const auto& chain = src.node_ids[chain_id];
        for (size_t pos = 0; pos < chain.size(); pos++) {
            uint32_t id = chain[pos];
            if (chain_index_of[id] == -1) {
                chain_index_of[id] = static_cast<int>(chain_id);
            }
            std::string name = get_str(src.node_names, id, "node_" + std::to_string(id));
            std::string pub_topic = name;  // default: publish under your own name
            if (pos == 0) {
                is_timer_of[id] = true;
                publish_topic_of[id] = pub_topic;
            } else {
                // worker: subscribe to previous node in chain, publish own name
                uint32_t prev_id = chain[pos - 1];
                subscribe_topic_of[id] = publish_topic_of[prev_id];
                publish_topic_of[id] = pub_topic;
            }
        }
    }

    std::vector<TaskDecl> tasks;
    tasks.reserve(N);
    for (size_t id = 0; id < N; id++) {
        TaskDecl t;
        t.name = get_str(src.node_names, id, "node_" + std::to_string(id));
        t.period_us = get_u64(src.node_period_us, id, 0);
        t.c_lo_us = get_u64(src.node_c_lo_us, id, 0);
        t.runtime_params = get_rt(src.node_runtime_params, id);
        t.task_crit = get_int(src.node_task_crit, id, 0);
        t.period_cl_us = get_u64(src.node_period_cl_us, id, 0);
        t.period_bg_us = get_u64(src.node_period_bg_us, id, 0);
        t.chain_id = chain_index_of[id];
        t.is_timer = is_timer_of[id];
        t.subscribe_topic = subscribe_topic_of[id];
        t.publish_topic = publish_topic_of[id];
        tasks.push_back(std::move(t));
    }
    return tasks;
}

void MCExperiment::build_taskset() {
    host_node_ = std::make_shared<rclcpp::Node>("casestudy_host");
    executor_->add_node(host_node_);

    // (task index, created node) — kept parallel to config_.tasks so the
    // registration pass can match each node back to its TaskDecl.
    std::vector<std::shared_ptr<CaseStudyNode>> nodes_by_task_index(config_.tasks.size());

    // chain_id -> publish_topic. Workers default their subscribe_topic to the
    // publisher in the same chain (the typical chain pattern: timer -> worker).
    std::map<int, std::string> chain_publisher_topic;

    // Pass 1: publishers, so chain_publisher_topic is populated before workers.
    for (size_t i = 0; i < config_.tasks.size(); i++) {
        TaskDecl& decl = config_.tasks[i];
        if (!decl.is_timer) continue;

        std::string topic = decl.publish_topic.empty() ? decl.name : decl.publish_topic;
        auto node = std::make_shared<PublisherNode>(decl.name, topic, decl.c_lo_us / 1000.0,
            static_cast<int>(decl.period_us / 1000), decl.chain_id, host_node_);
        if (decl.runtime_params) {
            node->runtime_params = decl.runtime_params;
        }
        chain_publisher_topic[decl.chain_id] = topic;
        nodes_by_task_index[i] = node;
        callbacks_.push_back(node);
    }

    // Pass 2: workers.
    for (size_t i = 0; i < config_.tasks.size(); i++) {
        TaskDecl& decl = config_.tasks[i];
        if (decl.is_timer) continue;

        std::string sub_topic = decl.subscribe_topic;
        if (sub_topic.empty()) {
            auto it = chain_publisher_topic.find(decl.chain_id);
            if (it == chain_publisher_topic.end()) {
                std::cerr << "Worker '" << decl.name << "' has no subscribe_topic and no "
                          << "publisher in chain " << decl.chain_id << std::endl;
            } else {
                sub_topic = it->second;
            }
        }
        std::string pub_topic = decl.publish_topic.empty() ? decl.name : decl.publish_topic;
        auto node =
            std::make_shared<WorkerNode>(decl.name, sub_topic, pub_topic, decl.c_lo_us / 1000.0,
                static_cast<int>(decl.period_us / 1000), decl.chain_id, host_node_);
        if (decl.runtime_params) {
            node->runtime_params = decl.runtime_params;
        }
        nodes_by_task_index[i] = node;
        callbacks_.push_back(node);
    }

    // Pass 3: register each node with the executor. set_params + set_task_config
    // are the ONLY way the executor learns about a task; from there it derives
    // every reservation in every mode (DESIGN_DOC §2).
    for (size_t i = 0; i < config_.tasks.size(); i++) {
        TaskDecl& decl = config_.tasks[i];
        auto& node = nodes_by_task_index[i];
        if (!node) continue;

        const void* handle = nullptr;
        if (auto p = std::dynamic_pointer_cast<PublisherNode>(node)) {
            handle = p->timer_->get_timer_handle().get();
        } else if (auto w = std::dynamic_pointer_cast<WorkerNode>(node)) {
            handle = w->sub_->get_subscription_handle().get();
        }
        if (handle == nullptr) {
            std::cerr << "could not get handle for task '" << decl.name << "'" << std::endl;
            continue;
        }

        // C_HI = cutoff when the task has a runtime sampler. NOTE: cutoff caps the
        // *sampled* runtime, not measured CPU (= dummy_load(sample) + framework
        // overhead), so a job's measured time can exceed this C_HI -- escalation to
        // GREEN is therefore not a guaranteed safe harbour, and C_HI needs headroom
        // over the measured WCET for the system to de-escalate reliably. Without a
        // sampler this degenerates to C_LO, so escalation grants no additional
        // budget and the watchdog keeps firing whenever the job exceeds C_LO.
        uint64_t c_hi_us;
        if (decl.runtime_params) {
            c_hi_us = static_cast<uint64_t>(decl.runtime_params->get_cutoff() * 1000.0);
        } else {
            c_hi_us = decl.c_lo_us;
        }

        TaskCriticality crit = (decl.task_crit == 1) ? TaskCriticality::HI : TaskCriticality::LO;

        executor_->set_params(handle, decl.period_us, decl.c_lo_us, decl.name);
        executor_->set_task_config(handle, crit, c_hi_us, decl.period_cl_us, decl.period_bg_us);

        std::ostringstream ss;
        ss << "{\"operation\": \"register_task\", \"name\": \"" << decl.name
           << "\", \"period_us\": " << decl.period_us << ", \"c_lo_us\": " << decl.c_lo_us
           << ", \"c_hi_us\": " << c_hi_us
           << ", \"crit\": " << (crit == TaskCriticality::HI ? 1 : 0)
           << ", \"period_cl_us\": " << decl.period_cl_us
           << ", \"period_bg_us\": " << decl.period_bg_us << "}";
        log_entry(_logger, ss.str());
    }
}

// Control loop: drives the physics axis (requested_close) per the schedule
// in config_.physics_events, and (if spin_duration_us > 0) calls
// rclcpp::shutdown() at the configured wall-clock limit. Reports the *event*, not a mode.
void MCExperiment::spawn_control_thread(std::atomic<bool>& running) {
    auto spin_start = std::chrono::steady_clock::now();

    auto events = config_.physics_events;
    std::sort(events.begin(), events.end(),
        [](const PhysicsEvent& a, const PhysicsEvent& b) { return a.at_us < b.at_us; });

    size_t idx = 0;
    while (running.load() && rclcpp::ok()) {
        if (idx < events.size()) {
            auto now = std::chrono::steady_clock::now();
            int64_t elapsed_us =
                std::chrono::duration_cast<std::chrono::microseconds>(now - spin_start).count();
            if (elapsed_us >= static_cast<int64_t>(events[idx].at_us)) {
                bool close = events[idx].close;
                std::ostringstream ss;
                ss << "{\"operation\": \"physics_event\", \"close\": " << (close ? 1 : 0)
                   << ", \"at_us\": " << events[idx].at_us << "}";
                log_entry(_logger, ss.str());

                // a scheduled clear stands in for the paper's lambda_i >=
                // theta_i check (no real theta)
                executor_->requested_close.store(close);
                executor_->requesting_mode_switch.store(true);
                executor_->request_mode_switch_time.store(get_time_us() / 1000);
                executor_->wake();
                idx++;
                continue;
            }
        }
        if (config_.spin_duration_us > 0) {
            auto now = std::chrono::steady_clock::now();
            int64_t elapsed_us =
                std::chrono::duration_cast<std::chrono::microseconds>(now - spin_start).count();
            if (elapsed_us >= static_cast<int64_t>(config_.spin_duration_us)) {
                std::ostringstream ss;
                ss << "{\"operation\": \"spin_duration_expired\", \"elapsed_us\": " << elapsed_us
                   << "}";
                log_entry(_logger, ss.str());
                rclcpp::shutdown();
                return;
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

void MCExperiment::run() {
    // Calibration timing matters — bump ourselves to SCHED_FIFO 99 for the
    // duration so the 100ms dummy_load loop isn't perturbed. The drop back to
    // SCHED_OTHER before spin is cosmetic: the executor's spin() takes ownership
    // of its own scheduler, saving the caller's policy, elevating to SCHED_FIFO
    // MAX_PRIORITY for the dispatch loop, and restoring on return (DESIGN_DOC
    // §11.1). Whatever we leave the calling thread at, the executor overrides
    // for the duration of spin.
    struct sched_param param;
    param.sched_priority = 99;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    if (rc != 0) {
        std::cerr << "calibration: could not set SCHED_FIFO: " << rc << ": " << std::strerror(errno)
                  << std::endl;
    }

    calibrate_dummy_load();
    DummyLoadCalibration::setRunScale(config_.run_scale);

    param.sched_priority = 0;
    rc = pthread_setschedparam(pthread_self(), SCHED_OTHER, &param);
    if (rc != 0) {
        std::cerr << "could not return to SCHED_OTHER for spin: " << rc << ": "
                  << std::strerror(errno) << std::endl;
    }
    if (nice(-20) == -1) {
        // not fatal — the kernel may refuse without CAP_SYS_NICE
        std::perror("nice(-20)");
    }

    build_taskset();

    std::atomic<bool> spin_running(true);
    std::thread ctrl(&MCExperiment::spawn_control_thread, this, std::ref(spin_running));

    log_entry(_logger, "{\"operation\": \"spin_start\"}");
    executor_->spin();
    log_entry(_logger, "{\"operation\": \"spin_end\"}");

    spin_running.store(false);
    ctrl.join();
}

void MCExperiment::write_logs_to_file() {
    std::ostringstream output;
    output << "[" << std::endl;

    // per-callback logs: {operation: start_work|end_work, chain, node, count, ...}
    for (auto& cb : callbacks_) {
        for (auto& entry : *cb->logger.recorded_times) {
            output << "{\"entry\": " << entry.first << ", \"time\":   " << entry.second << "},"
                   << std::endl;
        }
    }
    // executor logs: {type: exec_start|exec_end|starting_mode_switch|watchdog_timeout|apply_mode}
    for (auto& entry : *executor_->logger.recorded_times) {
        output << "{\"entry\": " << entry.first << ", \"time\": " << entry.second << "},"
               << std::endl;
    }
    // harness logs: physics events, register_task, spin_start/end, ...
    for (auto& entry : *_logger.recorded_times) {
        output << "{\"entry\": " << entry.first << ", \"time\": " << entry.second << "},"
               << std::endl;
    }
    // drop the last comma
    output.seekp(-2, std::ios_base::end);
    output << "]" << std::endl;

    std::string command = "mkdir -p results/" + config_.results_name;
    int rc = std::system(command.c_str());
    if (rc != 0) {
        std::cout << "could not create results directory: " << rc << ": " << std::strerror(errno)
                  << std::endl;
    }
    std::string path =
        "results/" + config_.results_name + "/" + config_.file_name + "_preempt.json";
    std::ofstream out(path);
    out << output.str();
    out.close();
    std::cout << "results written to " << path << std::endl;
}