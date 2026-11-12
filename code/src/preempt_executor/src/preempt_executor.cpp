#include "preempt_executor/preempt_executor.hpp"

#include <bits/types/struct_timespec.h>
#include <fcntl.h>
#include <linux/magic.h>
#include <pthread.h>
#include <rcl/timer.h>
#include <sched.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <sys/vfs.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <ratio>
#include <rclcpp/any_executable.hpp>
#include <rclcpp/executor.hpp>
#include <rclcpp/utilities.hpp>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/detail/add_guard_condition_to_rcl_wait_set.hpp"
#include "simple_timer/rt-sched.hpp"
using namespace std;

// glibc only exposes the SIGEV_THREAD_ID field name behind _GNU_SOURCE
#ifndef sigev_notify_thread_id
#define sigev_notify_thread_id _sigev_un._tid
#endif

// the budget timer expired: the job has executed for C. real-time signals are
// queued rather than coalesced, and glibc has already shifted SIGRTMIN past the
// ones NPTL reserves for itself
#define WATCHDOG_OVERRUN_SIGNAL (SIGRTMIN)
// the worker's "job finished" post
#define WATCHDOG_DONE_SIGNAL (SIGRTMIN + 1)

// Max Priority under SCHED_FIFO
#define MAX_PRIORITY 99

// budget_us == 0 disarms. one-shot, so an overrunning job raises the watchdog
// once
static void arm_budget_timer(const shared_ptr<PreemptableCallback>& cb, uint64_t budget_us) {
    struct itimerspec its;
    memset(&its, 0, sizeof(its));
    its.it_value.tv_sec = budget_us / 1000000;
    its.it_value.tv_nsec = (budget_us % 1000000) * 1000;
    if (timer_settime(cb->budget_timer, 0, &its, nullptr) != 0) {
        throw runtime_error(string("timer_settime failed: ") + strerror(errno));
    }
}

ExecutableType getCallbackType(rclcpp::AnyExecutable& any_executable) {
    if (any_executable.subscription) {
        return ExecutableType::SUBSCRIPTION;
    } else if (any_executable.timer) {
        return ExecutableType::TIMER;
    } else if (any_executable.service) {
        return ExecutableType::SERVICE;
    } else if (any_executable.client) {
        return ExecutableType::CLIENT;
    } else if (any_executable.waitable) {
        return ExecutableType::WAITABLE;
    } else {
        return ExecutableType::UNKNOWN;
    }
}

const void* PreemptExecutor::getHandle(rclcpp::AnyExecutable& any_executable) {
    if (any_executable.subscription) {
        return any_executable.subscription->get_subscription_handle().get();
    }
    if (any_executable.timer) {
        return any_executable.timer->get_timer_handle().get();
    }
    if (any_executable.service) {
        return any_executable.service->get_service_handle().get();
    }
    if (any_executable.client) {
        return any_executable.client->get_client_handle().get();
    }
    if (any_executable.waitable) {
        return any_executable.waitable.get();
    }
    throw runtime_error("Unknown executable type");
}

string PreemptExecutor::describe_executable(rclcpp::AnyExecutable& any_exec) {
    shared_ptr<RTParams> params = get_params(getHandle(any_exec));
    if (params != nullptr) {
        return params->name;
    }

    if (any_exec.subscription) {
        return string("sub_") + any_exec.subscription->get_topic_name();
    }
    if (any_exec.timer) {
        int64_t period;
        rcl_ret_t ret = rcl_timer_get_period(any_exec.timer->get_timer_handle().get(), &period);
        if (ret != RCL_RET_OK) {
            return string("timer_unknown");
        }
        period /= 1000000;  // to ms
        return string("timer_") + to_string(period);
    }
    if (any_exec.service) {
        return string("service_") + any_exec.service->get_service_name();
    }
    if (any_exec.client) {
        return string("client_") + any_exec.client->get_service_name();
    }
    if (any_exec.waitable) {
        return string("waitable");
    }
    return string("unknown_executable");
}

// set a thread's SCHED_FIFO priority. touches nothing shared but the given tid,
// so it is safe to call off the spin thread
void PreemptExecutor::apply_sched_attr(pid_t tid, uint32_t priority) {
    if (priority == 0) {
        cerr << "refusing to apply priority 0 to tid " << tid << endl;
        return;
    }

    struct sched_attr attr;
    int ret = sched_getattr(tid, &attr, sizeof(attr), 0);
    if (ret != 0) {
        cerr << "Error calling sched_getattr: " << ret << "with tid " << tid << endl;
        int err_no = errno;
        cerr << "errno: " << err_no << endl;
        cerr << strerror(err_no) << endl;
    }
    attr.sched_policy = SCHED_FIFO;
    attr.sched_priority = priority;
    attr.sched_flags = 0;
    ret = sched_setattr(tid, &attr, 0);
    if (ret != 0) {
        cerr << "Error calling sched_setattr: " << ret << endl;
        int err_no = errno;
        cerr << "errno: " << err_no << endl;
        cerr << strerror(err_no) << endl;
    }
}

// static per-task config. call before spin(): it races exec_in_thread()
void PreemptExecutor::set_task_config(const void* handle, TaskCriticality task_crit,
    uint64_t duration_HI_us, uint64_t period_CL_us, uint64_t period_BG_us) {
    if (thread_params.count(handle) == 0) {
        thread_params[handle] = std::make_shared<RTParams>();
    }
    thread_params[handle]->task_crit = task_crit;
    thread_params[handle]->duration_HI_us = duration_HI_us;
    thread_params[handle]->period_CL_us = period_CL_us;
    thread_params[handle]->period_BG_us = period_BG_us;
}

// ORANGE and RED are the close-mode half of the model: the physics has
// escalated and HI tasks run at their close period. BLUE and GREEN are the open
// half.
bool PreemptExecutor::is_close_mode(GlobalSystemMode mode) {
    return mode == GlobalSystemMode::ORANGE || mode == GlobalSystemMode::RED;
}

// the four modes are the four corners of the (overrun, close) square
GlobalSystemMode PreemptExecutor::mode_from(bool overrun, bool close) {
    if (overrun) {
        return close ? GlobalSystemMode::RED : GlobalSystemMode::GREEN;
    }
    return close ? GlobalSystemMode::ORANGE : GlobalSystemMode::BLUE;
}

// an unconfigured mode parameter falls back to the baseline instead of zero, so
// callbacks that take no part in the mode model keep their nominal rate
static uint64_t or_baseline(uint64_t configured, uint64_t baseline) {
    return configured != 0 ? configured : baseline;
}

// a HI task runs at the close period once the physics escalates (ORANGE, RED),
// scaled by x only in BLUE and ORANGE. a LO task drops to background as soon as
// we leave BLUE.
uint64_t PreemptExecutor::period_for(const shared_ptr<RTParams>& params, GlobalSystemMode mode) {
    if (params->task_crit == TaskCriticality::HI) {
        uint64_t period = params->period_us;
        if (is_close_mode(mode)) {
            period = or_baseline(params->period_CL_us, params->period_us);
        }
        // x runs HI tasks tighter than their declared period. that banks the
        // slack needed to survive a mode switch, and spends it on a higher
        // response rate. a HI-overrun (GREEN, RED) is what the slack was
        // banked for, so there we hand back the full period. LO tasks are never
        // scaled
        if (mode == GlobalSystemMode::BLUE || mode == GlobalSystemMode::ORANGE) {
            period *= scaling_factor;
        }
        return period;
    }
    if (mode == GlobalSystemMode::BLUE) {
        return params->period_us;
    }
    return or_baseline(params->period_BG_us, params->period_us);
}

// HI tasks get the escalated budget once a HI task has overrun (GREEN, RED). LO
// tasks always get C_LO - a LO job that overruns it is dropped.
uint64_t PreemptExecutor::budget_for(const shared_ptr<RTParams>& params, GlobalSystemMode mode) {
    if (params->task_crit == TaskCriticality::HI &&
        (mode == GlobalSystemMode::GREEN || mode == GlobalSystemMode::RED)) {
        return or_baseline(params->duration_HI_us, params->duration_us);
    }
    return params->duration_us;
}

// the dropped flag of the job on this worker thread, set in thread_task()
static thread_local atomic<bool>* this_job_dropped = nullptr;

bool current_job_dropped() {
    return this_job_dropped != nullptr && this_job_dropped->load();
}

// declares the baseline (T, C_LO) that the mode model derives everything else
// from. call before spin(): this is not a way to change a task at runtime, and
// there is no such way - apply_mode() owns every reservation after spin()
// starts
void PreemptExecutor::set_params(
    const void* handle, uint64_t period_us, uint64_t duration_us, string name) {
    if (thread_params.count(handle) == 0) {
        thread_params[handle] = std::make_shared<RTParams>();
        cout << "created new RTParams for " << name << endl;
    } else {
        cout << "updating RTParams for " << name << endl;
    }
    shared_ptr<RTParams> params = thread_params[handle];
    params->period_us = period_us;
    params->duration_us = duration_us;
    params->use_rt = true;
    params->name = name;
}

void PreemptExecutor::set_params(const void* handle, string name) {
    if (thread_params.count(handle) == 0) {
        thread_params[handle] = std::make_shared<RTParams>();
    }
    thread_params[handle]->use_rt = false;
    thread_params[handle]->name = name;
}

shared_ptr<RTParams> PreemptExecutor::get_params(const void* handle) {
    if (thread_params.count(handle) == 0) {
        return nullptr;
    }
    return thread_params[handle];
}

void PreemptExecutor::execute_any_executable(rclcpp::AnyExecutable& any_exec) {
    if (!spinning.load()) {
        return;
    }
    if (any_exec.timer) {
        execute_timer(any_exec.timer);
    }
    if (any_exec.subscription) {
        execute_subscription(any_exec.subscription);
    }
    if (any_exec.service) {
        execute_service(any_exec.service);
    }
    if (any_exec.client) {
        execute_client(any_exec.client);
    }
    if (any_exec.waitable) {
        any_exec.waitable->execute(any_exec.data);
    }
    // Reset the callback_group, regardless of type
    any_exec.callback_group->can_be_taken_from().store(true);
    // Wake the wait, because it may need to be recalculated or work that
    // was previously blocked is now available.
    try {
        interrupt_guard_condition_.trigger();
    } catch (const rclcpp::exceptions::RCLError& ex) {
        throw runtime_error(string("Failed to trigger guard condition from "
                                   "execute_any_executable: ") +
                            ex.what());
    }
}

// heap-passed context for rt_thread_entry: the target function, the executor,
// and the two shared_ptrs the task function takes. owned by the new thread,
// which frees it once unpacked
namespace {
struct RtThreadCtx {
    PreemptExecutor* self;
    bool is_watchdog;
    shared_ptr<PreemptableCallback> cb;
    shared_ptr<RTParams> params;
};
}  // namespace

void* PreemptExecutor::rt_thread_entry(void* arg) {
    // take ownership of the context so it is freed however the task returns
    unique_ptr<RtThreadCtx> ctx(static_cast<RtThreadCtx*>(arg));
    if (ctx->is_watchdog) {
        ctx->self->watchdog_task(ctx->cb, ctx->params);
    } else {
        ctx->self->thread_task(ctx->cb, ctx->params);
    }
    return nullptr;
}

// create a worker/watchdog thread born at the SCHED_FIFO floor. using an
// explicit-sched attr (not std::thread's inherited default) means the thread
// never runs at the creator's MAX_PRIORITY: a half-initialized worker cannot
// outrank a ranked worker or a watchdog before it reaches its own sched_setattr
bool PreemptExecutor::spawn_rt_thread(bool is_watchdog, shared_ptr<PreemptableCallback> cb,
    shared_ptr<RTParams> params, pthread_t* out) {
    pthread_attr_t attr;
    if (pthread_attr_init(&attr) != 0) {
        return false;
    }
    // born-at-floor: SCHED_FIFO at the minimum priority, set explicitly so the
    // spin thread's MAX_PRIORITY is not inherited
    bool explicit_ok = pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) == 0 &&
                       pthread_attr_setschedpolicy(&attr, SCHED_FIFO) == 0;
    if (explicit_ok) {
        struct sched_param sp;
        sp.sched_priority = sched_get_priority_min(SCHED_FIFO);
        if (pthread_attr_setschedparam(&attr, &sp) != 0) {
            explicit_ok = false;
        }
    }
    if (!explicit_ok) {
        // could not build the explicit-sched attr; fall back to inherited
        // scheduling. the thread still lowers itself in thread_task/raises in
        // watchdog_task, so this only reopens the (pre-existing) birth window
        cerr << "spawn_rt_thread: explicit SCHED_FIFO attr unavailable, "
             << "falling back to inherited scheduling" << endl;
    }

    auto* ctx = new RtThreadCtx{this, is_watchdog, std::move(cb), std::move(params)};
    int rc = pthread_create(out, explicit_ok ? &attr : nullptr, &rt_thread_entry, ctx);
    if (rc != 0) {
        // EPERM without CAP_SYS_NICE: retry once with default (inherited) attrs
        cerr << "spawn_rt_thread: pthread_create with explicit sched failed: " << strerror(rc)
             << " - retrying with inherited scheduling" << endl;
        rc = pthread_create(out, nullptr, &rt_thread_entry, ctx);
    }
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        cerr << "spawn_rt_thread: pthread_create failed: " << strerror(rc) << endl;
        delete ctx;  // the thread never started, so it will not free ctx
        return false;
    }
    return true;
}

void PreemptExecutor::thread_task(
    shared_ptr<PreemptableCallback> callback_data, shared_ptr<RTParams> params) {
    string desc = describe_executable(*callback_data->incoming_executable);
    cout << "creating thread for " << desc << endl;
    // no priority is set here: spawn_rt_thread() already created this thread at
    // the SCHED_FIFO floor (born-at-floor), so it never runs at the dispatcher's
    // MAX_PRIORITY before it is ranked. the spin loop raises it to its real
    // EDF/fpEDF priority on the next pass
    cout << "created thread for " << desc << endl;

    // set the thread name using the desc
    string thread_name = desc.substr(0, 15);  // max 16 chars including null
    pthread_setname_np(pthread_self(), thread_name.c_str());

    // get tid of the thread
    callback_data->tid = gettid();
    this_job_dropped = &callback_data->dropped;

    // created here because CLOCK_THREAD_CPUTIME_ID always means the caller, and
    // it is this thread's execution the budget is charged against. it is
    // delivered to the existing watchdog, which already runs above every worker;
    // a SIGEV_THREAD callback would instead spawn a fresh thread per overrun
    if (callback_data->watchdog_enabled) {
        // the timer targets the watchdog thread by tid (SIGEV_THREAD_ID). that
        // tid is published by the watchdog, which is spawned alongside this
        // thread with no ordering between them, so wait for it here - otherwise
        // timer_create sees the initial -1 and fails EINVAL. this thread runs at
        // the SCHED_FIFO floor and the watchdog at MAX-1, so yielding lets the
        // watchdog run and publish promptly
        while (!callback_data->wd_tid_initialized.load()) {
            sched_yield();
        }
        clockid_t clk;
        int rc = pthread_getcpuclockid(pthread_self(), &clk);
        if (rc != 0) {
            throw runtime_error("pthread_getcpuclockid failed for " + desc + ": " + strerror(rc));
        }
        struct sigevent sev;
        memset(&sev, 0, sizeof(sev));
        sev.sigev_notify = SIGEV_THREAD_ID;
        sev.sigev_signo = WATCHDOG_OVERRUN_SIGNAL;
        sev.sigev_notify_thread_id = callback_data->wd_tid;
        if (timer_create(clk, &sev, &callback_data->budget_timer) != 0) {
            throw runtime_error(
                "timer_create on the CPU clock of " + desc + " failed: " + strerror(errno));
        }
    }
    // only now may recompute_priorities() rank us: ranked above the floor while
    // yielding above, we would starve our own watchdog and livelock
    callback_data->tid_initialized.store(true);

    shared_ptr<rclcpp::AnyExecutable> incoming_executable = callback_data->incoming_executable;
    size_t run_count = 0;
    while (rclcpp::ok()) {
        callback_data->sem->wait();
        // spin() notifies the semaphore to wake us for teardown, not to
        // dispatch a job. running a stale executable here would publish on a
        // node the caller is about to destroy (the shutdown-race segfault), so
        // bail before touching incoming_executable
        if (shutting_down_.load() || !rclcpp::ok()) {
            break;
        }
        incoming_executable = callback_data->incoming_executable;

        stringstream ss;
        ss << "{\"type\":\"exec_start\",\"desc\":\"" << desc << "\", \"run_count\":" << run_count
           << "}";
        log_entry(callback_data->log, ss.str());
        u64 start_time = get_time_us();
        const void* handle = getHandle(*incoming_executable);
        if (handle == nullptr) {
            throw runtime_error("handle is nullptr");
        }

        struct timespec threadStartCPUTime;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &threadStartCPUTime);

        // the timer only advances while the job is on a core, so it fires on C
        // of execution rather than C of elapsed time
        if (callback_data->watchdog_enabled) {
            arm_budget_timer(callback_data, budget_for(params, current_mode.load()));
        }
        execute_any_executable(*incoming_executable);
        if (callback_data->watchdog_enabled) {
            // left armed, it would charge this job's leftover budget to the
            // next one
            arm_budget_timer(callback_data, 0);
            // the watchdog is in sigwaitinfo() and has no other way to learn
            // the job ended
            if (callback_data->watchdog_started) {
                pthread_kill(callback_data->watchdog, WATCHDOG_DONE_SIGNAL);
            }
        }
        incoming_executable->callback_group.reset();

        u64 end_time = get_time_us();
        timespec threadEndCPUTime;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &threadEndCPUTime);
        u64 cpuTimeUsed = (threadEndCPUTime.tv_sec - threadStartCPUTime.tv_sec) * 1000000 +
                          (threadEndCPUTime.tv_nsec - threadStartCPUTime.tv_nsec) / 1000;
        {
            uint64_t duration = end_time - start_time;
            ss.str("");
            ss << "{\"type\":\"exec_end\",\"desc\":\"" << desc << "\",\"duration_us\":" << duration
               << ",\"run_count\":" << run_count << ",\"cpu_time_us\":" << cpuTimeUsed << "}";
            log_entry(callback_data->log, ss.str());
        }
        run_count++;
        callback_data->running.store(false);
        // wake spin: this completion may be the idle instant it is waiting on
        interrupt_guard_condition_.trigger();
    }
    return;
}

void PreemptExecutor::exec_in_thread(rclcpp::AnyExecutable& any_executable) {
    const void* handle = getHandle(any_executable);

    // lock the map walk + insert. the watchdog may be calling
    // recompute_priorities() concurrently (it locks the same mutex);
    // this blocks until the watchdog releases, which is microseconds
    lock_guard<mutex> lock(maps_mutex_);

    shared_ptr<PreemptableCallback> existing_thread;
    if (threads.count(handle) != 0) {
        existing_thread = threads[handle];
    }
    if (existing_thread != nullptr) {
        if (existing_thread->running.load()) {
            // a subscription's release is its queued message. it stays queued
            // and is dispatched once this job completes, so holding it here
            // would only run a job with no message
            if (any_executable.subscription) {
                return;
            }
            // hold the release rather than lose it
            existing_thread->pending_executable =
                std::make_shared<rclcpp::AnyExecutable>(any_executable);
            existing_thread->pending_release = chrono::steady_clock::now();
            shared_ptr<RTParams> params = get_params(handle);
            if (params != nullptr) {
                existing_thread->pending_period_us = period_for(params, current_mode.load());
            }
            return;
        }
        // set the new executable
        existing_thread->incoming_executable =
            std::make_shared<rclcpp::AnyExecutable>(any_executable);
        // stamp the release: the absolute deadline is measured from here, and it
        // is a per-job property, so every release re-stamps it
        existing_thread->start_time = chrono::steady_clock::now();
        shared_ptr<RTParams> params = get_params(handle);
        if (params != nullptr) {
            existing_thread->job_period_us = period_for(params, current_mode.load());
        }
        // a new job: the task continues as normal after a dropped or overrun one
        existing_thread->dropped.store(false);
        existing_thread->overrunning.store(false);
        // release the semaphore
        existing_thread->running.store(true);
        existing_thread->sem->notify();
    } else {
        threads[handle] = std::make_shared<PreemptableCallback>();
        threads[handle]->incoming_executable =
            std::make_shared<rclcpp::AnyExecutable>(any_executable);
        threads[handle]->start_time = chrono::steady_clock::now();
        threads[handle]->running.store(true);
        threads[handle]->handle = handle;
        shared_ptr<RTParams> params = get_params(handle);
        if (params != nullptr) {
            threads[handle]->job_period_us = period_for(params, current_mode.load());
        }
        // only a task with a budget can overrun one
        if (params != nullptr && params->use_rt) {
            threads[handle]->watchdog_enabled = true;
            if (spawn_rt_thread(
                    /*is_watchdog=*/true, threads[handle], params, &threads[handle]->watchdog)) {
                threads[handle]->watchdog_started = true;
            } else {
                cerr << "failed to spawn watchdog thread for handle " << handle << endl;
                threads[handle]->watchdog_enabled = false;
            }
        }
        if (spawn_rt_thread(
                /*is_watchdog=*/false, threads[handle], params, &threads[handle]->thread)) {
            threads[handle]->thread_started = true;
        } else {
            cerr << "failed to spawn worker thread for handle " << handle << endl;
        }
        threads[handle]->initialized = true;
        threads[handle]->sem->notify();
    }
}

void PreemptExecutor::spin() {
    cout << "spinning" << endl;
    logger = create_logger();
    if (spinning.exchange(true)) {
        throw runtime_error("spin() called while already spinning");
    }

    // run the dispatch / re-rank loop at SCHED_FIFO MAX_PRIORITY. at MAX_PRIORITY
    // it always preempts every worker (watchdog MAX-1, fpEDF MAX-2, EDF MAX-3
    // down), so dispatch and priority recomputation are prompt whenever spin
    // is runnable. the get_next_executable call below blocks (timeout=-1) when
    // nothing is ready, so spin is *not* runnable between release events -
    // it does not burn the dispatcher core continuously. it wakes on rcl_wait
    // for timer fires, subscription arrivals, and guard conditions.
    //
    // mode switches require apply_mode() on this thread (timers are touched),
    // and a mode-switch request is only observed when a release wakes this
    // loop - so under blocking spin it lands on the next release that wakes
    // us, not instantaneously. the delay is bounded by the shortest period in
    // the taskset. see DESIGN_DOC §8 for the carry-in consequence.
    //
    // m fpEDF workers still need (m+1) cores in the container - m for workers
    // + 1 for spin. the dispatcher core is no longer fully burned, but it
    // must be available for spin to wake onto.
    //
    // save and restore the caller's scheduler so post-spin work in the
    // calling thread (log harvesting, etc.) runs under whatever the caller
    // set up.
    int saved_policy = SCHED_OTHER;
    struct sched_param saved_param;
    memset(&saved_param, 0, sizeof(saved_param));
    if (pthread_getschedparam(pthread_self(), &saved_policy, &saved_param) != 0) {
        saved_policy = SCHED_OTHER;
        saved_param.sched_priority = 0;
    }
    bool elevated = false;
    {
        struct sched_param spin_param;
        spin_param.sched_priority = MAX_PRIORITY;
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &spin_param) == 0) {
            elevated = true;
        } else {
            cerr << "spin: could not set SCHED_FIFO " << MAX_PRIORITY << ": " << strerror(errno)
                 << " - continuing at calling scheduler" << endl;
        }
    }

    while (rclcpp::ok(this->context_) && spinning.load()) {
        rclcpp::AnyExecutable any_executable;
        // block until something is ready to dispatch, freeing the spin core
        // when nothing is releasing
        bool released = get_next_executable(any_executable, chrono::nanoseconds(-1));

        // start any release held behind a job that has since completed
        for (auto& entry : threads) {
            shared_ptr<PreemptableCallback> cb = entry.second;
            if (cb != nullptr && cb->pending_executable != nullptr && !cb->running.load()) {
                rclcpp::AnyExecutable held = *cb->pending_executable;
                cb->pending_executable = nullptr;
                exec_in_thread(held);
                {
                    // deadline = original release + period at release
                    lock_guard<mutex> lock(maps_mutex_);
                    cb->start_time = cb->pending_release;
                    cb->job_period_us = cb->pending_period_us;
                }
                recompute_priorities();
            }
        }

        // overrun in effect and no job in flight? come back down. checked
        // before the new release is dispatched, so it sees a true idle instant
        poll_overrun_deescalation();

        GlobalSystemMode mode = mode_from(requested_overrun.load(), requested_close.load());
        GlobalSystemMode from = current_mode.load();
        // a requested switch is applied immediately - we no longer defer it to an
        // idle instant. a job in flight when its period moves is therefore carried
        // into the new mode (see the carry-in note in the design doc). wake()
        // gets us here as soon as one is requested
        if (requesting_mode_switch.load()) {
            uint64_t now = get_time_us() / 1000;
            stringstream ss;
            ss << "{\"type\":\"starting_mode_switch\",\"mode\":" << mode << ",\"from\":" << from
               << ",\"deferred_ms\":" << (now - request_mode_switch_time.load()) << "}";
            log_entry(logger, ss.str());
            // reparameterize every task from its static config. also stores
            // current_mode and calls recompute_priorities() at its end
            apply_mode(mode);
            // if either axis moved while we were switching, leave the request
            // set so the newest one wins
            if (mode_from(requested_overrun.load(), requested_close.load()) == mode) {
                requesting_mode_switch.store(false);
            }
        }

        if (released) {
            exec_in_thread(any_executable);
            // release point: a new job entered the released set, so the
            // EDF/fpEDF ordering may have changed. re-rank now, on the spin
            // thread
            recompute_priorities();
        }
    }

    if (elevated) {
        if (pthread_setschedparam(pthread_self(), saved_policy, &saved_param) != 0) {
            // not fatal - the process is shutting down anyway
            cerr << "spin: could not restore caller scheduler: " << strerror(errno) << endl;
        }
    }

    // the dispatch loop has exited, but the worker and watchdog threads are
    // still alive - workers parked in sem->wait(), watchdogs in sigwaitinfo().
    // join them here so none is still running a callback when the caller
    // destroys the nodes/publishers they serve (the shutdown-race segfault)
    stop_worker_threads();
}

// wake every worker and watchdog and join them. after this returns, no
// executor-owned thread is running, so the callbacks' nodes and publishers can
// be safely destroyed
void PreemptExecutor::stop_worker_threads() {
    shutting_down_.store(true);

    // wake the parked threads. one sem->notify() is enough: a woken worker sees
    // shutting_down_ and breaks without waiting again. the watchdog wakes on the
    // same DONE signal a completion uses, then sees shutting_down_ and breaks.
    // scope the lock so we don't hold maps_mutex_ across the joins below (a
    // watchdog mid-recompute_priorities() takes the same lock)
    {
        lock_guard<mutex> lock(maps_mutex_);
        for (auto& entry : threads) {
            auto& cb = entry.second;
            if (cb == nullptr) {
                continue;
            }
            cb->sem->notify();
            if (cb->watchdog_started) {
                pthread_kill(cb->watchdog, WATCHDOG_DONE_SIGNAL);
            }
        }
    }

    for (auto& entry : threads) {
        auto& cb = entry.second;
        if (cb == nullptr) {
            continue;
        }
        if (cb->thread_started) {
            pthread_join(cb->thread, nullptr);
            cb->thread_started = false;
        }
        if (cb->watchdog_started) {
            pthread_join(cb->watchdog, nullptr);
            cb->watchdog_started = false;
        }
    }

    // every worker and watchdog is now joined, so their per-thread loggers have
    // no writers. merge them into the spin-thread `logger` (single-threaded
    // here) so write_logs_to_file still sees one combined log.
    for (auto& entry : threads) {
        auto& cb = entry.second;
        if (cb == nullptr) {
            continue;
        }
        if (cb->log.recorded_times) {
            logger.recorded_times->insert(logger.recorded_times->end(),
                cb->log.recorded_times->begin(), cb->log.recorded_times->end());
        }
        if (cb->wd_log.recorded_times) {
            logger.recorded_times->insert(logger.recorded_times->end(),
                cb->wd_log.recorded_times->begin(), cb->wd_log.recorded_times->end());
        }
    }
}

// one watchdog per callback thread: callbacks run concurrently, so a single
// watchdog could not tell which callback a given signal belonged to
void PreemptExecutor::watchdog_task(
    shared_ptr<PreemptableCallback> cb, shared_ptr<RTParams> params) {
    string name = ("wd_" + params->name).substr(0, 15);
    pthread_setname_np(pthread_self(), name.c_str());

    // Block the watchdog signals FIRST, before publishing wd_tid below. Order
    // is load-bearing: the worker arms its budget timer at wd_tid the moment it
    // sees wd_tid_initialized, and that timer delivers WATCHDOG_OVERRUN_SIGNAL
    // to THIS thread. If the signal were still unblocked when it arrived - e.g.
    // this thread (born at the floor) is starved between publishing the tid and
    // masking - its default action terminates the whole process. With the mask
    // set first, any such signal is instead queued for sigwaitinfo() below.
    // sigwaitinfo dequeues synchronously, so we can call sched_setattr / log on
    // receipt - neither is safe in an async signal handler.
    sigset_t sigs;
    sigemptyset(&sigs);
    sigaddset(&sigs, WATCHDOG_OVERRUN_SIGNAL);
    sigaddset(&sigs, WATCHDOG_DONE_SIGNAL);
    if (pthread_sigmask(SIG_BLOCK, &sigs, nullptr) != 0) {
        cerr << "watchdog pthread_sigmask failed for " << params->name << ": " << strerror(errno)
             << endl;
    }

    // Only now, with our signals safely blocked, publish the tid the worker
    // aims its budget timer at. The worker waits on wd_tid_initialized before
    // timer_create, so by the time it can fire a signal at us we are masked and
    // will take it via sigwaitinfo() rather than die. (This also keeps the
    // SIGEV_THREAD_ID target from ever being the initial -1.)
    cb->wd_tid = gettid();
    cb->wd_tid_initialized.store(true);

    // run one band below the spin thread (MAX) and above every worker (fp MAX-2,
    // others MAX-3 down), so it can always preempt the task it watches to
    // relieve an overrun but never the dispatcher
    struct sched_attr attr;
    int ret = sched_getattr(0, &attr, sizeof(attr), 0);
    if (ret != 0) {
        cerr << "watchdog sched_getattr failed: " << strerror(errno) << endl;
    }
    attr.sched_policy = SCHED_FIFO;
    attr.sched_priority = MAX_PRIORITY - 1;
    attr.sched_flags = 0;
    ret = sched_setattr(0, &attr, 0);
    if (ret != 0) {
        cerr << "watchdog sched_setattr failed for " << params->name << ": " << strerror(errno)
             << ", falling back to SCHED_FIFO" << endl;
        struct sched_param fifo_param;
        // same MAX-1 as the primary path, not sched_get_priority_max
        // (which is MAX and would collide with the spin thread)
        fifo_param.sched_priority = MAX_PRIORITY - 1;
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &fifo_param) != 0) {
            cerr << "watchdog SCHED_FIFO fallback failed too: " << strerror(errno) << endl;
        }
    }

    // an overrun and the completion that follows it belong to the same job, and
    // that job must not then be read as one that came in under budget
    bool job_overran = false;

    while (rclcpp::ok()) {
        siginfo_t si;
        int sig = sigwaitinfo(&sigs, &si);
        if (sig < 0) {
            if (errno == EINTR) {
                continue;
            }
            cerr << "watchdog sigwaitinfo failed for " << params->name << ": " << strerror(errno)
                 << endl;
            break;
        }
        if (shutting_down_.load() || !rclcpp::ok()) {
            break;
        }

        if (sig == WATCHDOG_OVERRUN_SIGNAL) {
            // the kernel charged C of execution to this thread. the offending
            // job is still running
            job_overran = true;
            uint64_t budget_us = budget_for(params, current_mode.load());
            stringstream ss;
            ss << "{\"type\":\"watchdog_timeout\",\"desc\":\"" << params->name
               << "\",\"budget_us\":" << budget_us << "}";
            log_entry(cb->wd_log, ss.str());
            cout << "watchdog timeout for " << params->name << endl;
            if (params->task_crit == TaskCriticality::LO) {
                // a LO job is dropped: the workload sees current_job_dropped()
                // and stops, and the task continues from its next release
                cb->dropped.store(true);
            } else if (!cb->overrunning.exchange(true)) {
                // only the transition into overrun is worth acting on: the mode
                // has already moved
                on_overrun();
            }
        } else if (job_overran) {
            // this completion belongs to the job that overran
            job_overran = false;
        } else if (cb->overrunning.load()) {
            // a HI job came in under budget. its reservation follows the mode,
            // not this flag, so clear it right away - that lets the task
            // re-trigger on_overrun() the next time it blows a budget
            cb->overrunning.store(false);
        }
    }
}

// runs on a HI task's watchdog thread. only the spin thread may re-arm a timer,
// so the actual reparameterization is left to apply_mode()
void PreemptExecutor::on_overrun() {
    last_overrun_us.store(get_time_us());
    requested_overrun.store(true);
    requesting_mode_switch.store(true);
    wake();
}

// escalation is urgent, so on_overrun() raises the mode immediately. it comes
// back down here, on the spin thread, at the first idle instant after that. the
// physics axis is never held off: it is the application's to drive
void PreemptExecutor::poll_overrun_deescalation() {
    if (!requested_overrun.load()) {
        return;
    }
    // not before the minimum time in overrun. an idle system has spin blocked,
    // so the clear lands at the next release, whose instant before is idle
    if (get_time_us() - last_overrun_us.load() < overrun_min_us) {
        return;
    }
    // only at an idle instant: no job in flight or held. a dropped job doesn't
    // count
    for (auto& entry : threads) {
        if (entry.second != nullptr &&
            ((entry.second->running.load() && !entry.second->dropped.load()) ||
                entry.second->pending_executable != nullptr)) {
            return;
        }
    }

    // lower the overrun axis and nothing else. the close axis belongs to the
    // application, so GREEN goes home to BLUE and RED only as far as ORANGE -
    // and a physics event raised while we were waiting cannot be lost, because
    // it lives on the other bit
    requested_overrun.store(false);
    request_mode_switch_time.store(get_time_us() / 1000);
    requesting_mode_switch.store(true);
}

// rebuild the whole priority assignment from the currently-released set. EDF
// + fpEDF, emulated through SCHED_FIFO priorities (§3). the two call points
// are the only points where the ordering can change: a release (the released
// set changes) and apply_mode() (a task's parameters change). see the header
// comment for why completions and overrun flag flips don't need their own
// call
void PreemptExecutor::recompute_priorities() {
    // safe to call from spin or watchdog: the mutex protects the map walk,
    // and apply_sched_attr is safe from any thread (it touches only the
    // given tid, no shared container)
    lock_guard<mutex> lock(maps_mutex_);
    // sort every task, released or not, in nonincreasing utilization: fpEDF
    // fixes its promoted set over the whole task system in the current mode
    set<ReleasedTask, UtilCompare> utilSortedTasks;
    for (auto& entry : threads) {
        shared_ptr<PreemptableCallback> cb = entry.second;
        shared_ptr<RTParams> params = get_params(entry.first);

        // a task we manage: it has a tid and a budget
        if (!cb->tid_initialized.load() || params == nullptr || !params->use_rt) {
            continue;
        }

        GlobalSystemMode mode = current_mode.load();
        uint64_t period_us = period_for(params, mode);
        uint64_t duration_us = budget_for(params, mode);
        // a lengthened period extends the job in flight now; a shortened one
        // waits for the next release, so the job keeps the deadline it has
        if (period_us > cb->job_period_us) {
            cb->job_period_us = period_us;
        }
        utilSortedTasks.insert(ReleasedTask(cb, period_us, duration_us));
    }

    // fpEDF: the heaviest m-1 tasks over half a processor are promoted. carry
    // the flag into a deadline-ordered set of the released ones (running ==
    // true is exactly "released")
    int maxFP = num_processors - 1;
    set<ReleasedTask> tasks;
    for (const ReleasedTask& task : utilSortedTasks) {
        ReleasedTask copyTask = task;
        if (maxFP > 0 && task.util > 0.5) {
            maxFP--;
            copyTask.fp = true;
        } else {
            copyTask.fp = false;
        }
        if (task.callback_data->running.load()) {
            tasks.insert(copyTask);
        }
    }

    // walk in EDF order and hand out descending priorities. the band layout is
    // (highest first): spin MAX, watchdog MAX-1, fpEDF-promoted MAX-2, EDF
    // workers MAX-3 down. everyone below spin gets preempted by the
    // dispatcher, so the recompute lands promptly whenever it is called.
    // overflowed tasks floor at min_priority rather than breaking out, so
    // they keep a valid (lowest) priority instead of retaining a stale one
    // from a previous recompute
    int min_priority = sched_get_priority_min(SCHED_FIFO);
    int currPriority = MAX_PRIORITY - 3;
    for (const ReleasedTask& task : tasks) {
        pid_t tid = task.callback_data->tid;
        if (task.fp) {
            apply_sched_attr(tid, MAX_PRIORITY - 2);
        } else if (currPriority > min_priority) {
            apply_sched_attr(tid, currPriority);
            currPriority--;
        } else {
            apply_sched_attr(tid, min_priority);
        }
    }
}

// reparameterize every task for the given mode. spin thread only, so it is free
// to walk the maps and re-arm timers
void PreemptExecutor::apply_mode(GlobalSystemMode mode) {
    struct Reservation {
        shared_ptr<RTParams> params;
        shared_ptr<PreemptableCallback> cb;
        uint64_t period_us;
        uint64_t duration_us;
    };

    // lock only the map walk. the timer re-arming and logging below don't
    // touch the maps, and recompute_priorities() locks internally — a
    // non-recursive mutex can't be held across that call
    vector<Reservation> tasks;
    {
        lock_guard<mutex> lock(maps_mutex_);
        for (auto& entry : thread_params) {
            const void* handle = entry.first;
            shared_ptr<RTParams> params = entry.second;
            if (!params->use_rt) {
                continue;
            }
            if (threads.count(handle) == 0) {
                // never released yet - it will pick the mode up in thread_task()
                continue;
            }
            shared_ptr<PreemptableCallback> cb = threads[handle];

            uint64_t period_us = period_for(params, mode);
            uint64_t duration_us = budget_for(params, mode);
            tasks.push_back({params, cb, period_us, duration_us});
        }
    }

    // fpEDF promotion is not computed here: the spin loop recomputes and
    // reapplies priorities every iteration over the currently-released tasks, so
    // it is the single authority. apply_mode's job is only to re-derive each
    // task's (period, budget) for the new mode and re-arm the ROS timers whose
    // release rate changed
    for (size_t i = 0; i < tasks.size(); i++) {
        Reservation& task = tasks[i];
        shared_ptr<RTParams> params = task.params;
        shared_ptr<PreemptableCallback> cb = task.cb;
        uint64_t period_us = task.period_us;
        uint64_t duration_us = task.duration_us;

        // the reservation is half the story: a timer must also fire at the new
        // rate. subscriptions have none - they are released by whatever
        // publishes to them.
        //
        // Decisions 1 and 3: lengthening or shortening, the next release moves
        // to one new period after the most recent release, or to now if that
        // has passed. rcl has no setter for the next call time, but reset()
        // puts it one period from now: so reset with that delay as the period,
        // then install the real one
        if (cb->incoming_executable != nullptr && cb->incoming_executable->timer != nullptr) {
            rclcpp::TimerBase::SharedPtr timer = cb->incoming_executable->timer;
            const rcl_timer_t* handle = timer->get_timer_handle().get();
            int64_t new_period = (int64_t)period_us * 1000;
            int64_t old_period, until_next, unused;
            if (rcl_timer_get_period(handle, &old_period) != RCL_RET_OK ||
                rcl_timer_get_time_until_next_call(handle, &until_next) != RCL_RET_OK) {
                cerr << "could not read the timer for " << params->name << endl;
            } else if (new_period != old_period) {
                int64_t delay = max<int64_t>(0, until_next - old_period + new_period);
                rcl_timer_exchange_period(handle, delay, &unused);
                timer->reset();
                rcl_timer_exchange_period(handle, new_period, &unused);
            }
        }

        stringstream ss;
        ss << "{\"type\":\"apply_mode\",\"desc\":\"" << params->name << "\",\"mode\":" << mode
           << ",\"period_us\":" << period_us << ",\"budget_us\":" << duration_us << "}";
        log_entry(logger, ss.str());
    }
    current_mode.store(mode);

    // a mode switch is a parameter change, which is one of the two points
    // where the EDF/fpEDF ordering can change (released set + per-task
    // (T, C) both move). re-rank here, on the spin thread, so the new
    // priorities take effect before any new release is dispatched
    recompute_priorities();
}

bool UtilCompare::operator()(ReleasedTask task1, ReleasedTask task2) const {
    // descending utilization. the handle breaks ties so two equally-loaded but
    // distinct tasks are not equivalent keys - std::set would drop one of them
    if (task1.util != task2.util) {
        return task1.util > task2.util;
    }
    return task1.callback_data->handle < task2.callback_data->handle;
}

ReleasedTask::ReleasedTask(
    shared_ptr<PreemptableCallback> callback, uint64_t period_us, uint64_t duration_us) {
    callback_data = callback;
    util = static_cast<double>(duration_us) / period_us;
    deadline = callback_data->start_time + chrono::microseconds(callback_data->job_period_us);
    fp = false;
}

bool ReleasedTask::operator<(const ReleasedTask& other) const {
    // fp tasks top the ordering, in both directions - anything else is not a
    // strict weak ordering and corrupts the tree
    if (fp != other.fp) {
        return fp;
    }
    // ascending deadline, with the handle as a tiebreak so two distinct tasks
    // that share a deadline stay distinct keys rather than one being dropped
    if (deadline != other.deadline) {
        return deadline < other.deadline;
    }
    return callback_data->handle < other.callback_data->handle;
}
