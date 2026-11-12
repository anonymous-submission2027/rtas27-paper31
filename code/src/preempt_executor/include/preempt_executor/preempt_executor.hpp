#ifndef RTIS_PREEMPT_EXECUTOR_HPP
#define RTIS_PREEMPT_EXECUTOR_HPP

#include <pthread.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <ctime>
#include <map>
#include <memory>
#include <rclcpp/any_executable.hpp>
#include <rclcpp/executor.hpp>
#include <rclcpp/timer.hpp>
#include <set>
#include <string>
#include <thread>

#include "simple_timer/rt-sched.hpp"

enum class ExecutableType { SUBSCRIPTION, SERVICE, CLIENT, TIMER, WAITABLE, UNKNOWN };
enum TaskCriticality { LO, HI };
enum GlobalSystemMode { BLUE, GREEN, ORANGE, RED };

#include <condition_variable>
#include <mutex>

// https://stackoverflow.com/questions/4792449/c0x-has-no-semaphores-how-to-synchronize-threads
class Semaphore {
public:
    Semaphore(int count_ = 0) : count(count_) {}

    inline void notify() {
        std::unique_lock<std::mutex> lock(mtx);
        count++;
        cv.notify_one();
    }

    inline void wait() {
        std::unique_lock<std::mutex> lock(mtx);

        while (count == 0) {
            cv.wait(lock);
        }
        count--;
    }

private:
    std::mutex mtx;
    std::condition_variable cv;
    int count;
};

struct PreemptableCallback {
    bool initialized = false;
    std::atomic<bool> tid_initialized{false};
    pid_t tid = -1;
    // created with pthread_create + explicit SCHED_FIFO-floor attributes rather
    // than std::thread, so the thread is born at the priority floor instead of
    // inheriting the spin thread's MAX_PRIORITY. thread_started guards join/kill,
    // since a raw pthread_t has no joinable() query
    pthread_t thread{};
    bool thread_started = false;
    // a job is in flight: exec_in_thread won't dispatch another, and the spin
    // loop reads this as "released" when it ranks priorities
    std::atomic<bool> running;
    // released by executor to start the thread
    std::shared_ptr<Semaphore> sem = std::make_shared<Semaphore>(0);
    // set by executor before releasing the semaphore. the thread will delete it
    // once it's done
    std::shared_ptr<rclcpp::AnyExecutable> incoming_executable = nullptr;

    // one watchdog per callback: they run concurrently, so there is no single
    // "current executable" to time. also pthread_create'd at the SCHED_FIFO
    // floor (it raises itself to MAX-1 once running); watchdog_started guards
    // join/kill the way thread_started does for the worker
    pthread_t watchdog{};
    bool watchdog_started = false;
    bool watchdog_enabled = false;

    // armed on the worker's own CLOCK_THREAD_CPUTIME, so it expires once the
    // thread has *executed* for C - the execution requirement U = C/T is built
    // on. a job that was merely preempted no longer looks like one that overran
    timer_t budget_timer{};
    // the timer's delivery target (SIGEV_THREAD_ID), published by the watchdog
    pid_t wd_tid = -1;
    // released once the watchdog has published wd_tid. the worker must not
    // create its budget timer (SIGEV_THREAD_ID -> wd_tid) until then, or
    // timer_create sees the initial tid -1 and fails EINVAL
    std::atomic<bool> wd_tid_initialized{false};
    // set by the watchdog when the job in flight blows its budget. cleared at
    // release, so the next job can raise on_overrun() again
    std::atomic<bool> overrunning{false};
    // set by the watchdog when a LO job overruns C_LO: the job is dropped, and
    // the workload stops early via current_job_dropped(). cleared at release
    std::atomic<bool> dropped{false};
    // which executable this thread serves; the spin loop and watchdog look up
    // its params by this handle
    const void* handle = nullptr;

    // when the current job was released. a per-job property, re-stamped every
    // release in exec_in_thread, so an absolute deadline can be derived from it
    std::chrono::steady_clock::time_point start_time = std::chrono::steady_clock::time_point::min();
    // the relative deadline of the job in flight, so its absolute deadline is
    // start_time + job_period_us. stamped at release with the period then in
    // force, and only ever raised while the job runs: a lengthening extends it
    // at the switch, a shortening leaves it alone (the shortened period starts
    // at the next release). guarded by maps_mutex_
    uint64_t job_period_us = 0;
    // a release that arrived while the job above was still running. spin
    // starts it once that job completes. spin thread only
    std::shared_ptr<rclcpp::AnyExecutable> pending_executable = nullptr;
    // when that release arrived and its period then, so it keeps the deadline
    // it was released with rather than one measured from when it starts
    std::chrono::steady_clock::time_point pending_release;
    uint64_t pending_period_us = 0;

    // Per-thread loggers, each with exactly one writer so no lock is needed:
    // `log` is written only by this callback's worker thread (exec_start/end),
    // `wd_log` only by its watchdog thread (watchdog_timeout). Both are merged
    // into the executor's spin-thread `logger` at shutdown, once every worker
    // and watchdog has been joined (see stop_worker_threads).
    node_time_logger log = create_logger();
    node_time_logger wd_log = create_logger();
};

struct RTParams {
    bool use_rt = false;
    // T and C_LO. the baseline, never overwritten - every other reservation is
    // derived from it by period_for()/budget_for(), so BLUE stays recoverable
    uint64_t period_us;
    uint64_t duration_us;
    std::string name;

    // static per-task config, set once by set_task_config()
    TaskCriticality task_crit = LO;
    // the escalated budget. every task has one, LO and HI alike
    uint64_t duration_HI_us = 0;
    // close mode. HI tasks only
    uint64_t period_CL_us = 0;
    // background. LO tasks only
    uint64_t period_BG_us = 0;
};

// true if the job running on the calling worker thread has been dropped. a
// workload polls this to stop early; false on any other thread
bool current_job_dropped();

// one released job, as the spin loop ranks it: the callback it belongs to, its
// utilization (for fpEDF promotion) and its absolute deadline (for EDF ordering)
struct ReleasedTask {
    // the callback this entry ranks - holds the tid, the release time, the flags
    std::shared_ptr<PreemptableCallback> callback_data;

    // C / T for the current mode; fpEDF promotes the heaviest tasks by this
    double util;

    // release time + the job's own relative deadline (job_period_us), not the
    // current mode's T. the EDF sort key
    std::chrono::steady_clock::time_point deadline;

    // true once fpEDF has promoted this task to the top worker priority band
    bool fp;

    // period_us / duration_us are the task's current (T, C), computed by the
    // caller via period_for()/budget_for() - those read executor state, so they
    // cannot live in this free struct. they set util only; the deadline comes
    // from the callback's job_period_us
    ReleasedTask(
        std::shared_ptr<PreemptableCallback> callback, uint64_t period_us, uint64_t duration_us);

    // orders promoted tasks first, then by earliest deadline
    bool operator<(const ReleasedTask& other) const;
};

// orders by descending utilization, so the fpEDF promotion prefix is the front
struct UtilCompare {
    bool operator()(ReleasedTask task1, ReleasedTask task2) const;
};

class PreemptExecutor : public rclcpp::Executor {
private:
    std::map<const void*, std::shared_ptr<PreemptableCallback>> threads;
    std::map<const void*, std::shared_ptr<RTParams>> thread_params;
    // protects threads and thread_params when the watchdog calls
    // recompute_priorities() from its own thread. safe under our priority
    // layout: the watchdog (MAX-1) holds it only for microseconds, and no
    // thread below the watchdog can preempt it to cause priority inversion
    std::mutex maps_mutex_;
    // raised by spin() once its dispatch loop exits, to tear the worker and
    // watchdog threads down before the caller destroys the nodes they serve. a
    // worker woken during shutdown must NOT run its (stale) executable, and a
    // watchdog woken by WATCHDOG_DONE_SIGNAL must exit rather than process a
    // completion - both check this after their blocking wait
    std::atomic<bool> shutting_down_{false};
    // join every worker and watchdog thread. called at the end of spin() so no
    // callback is still touching an rclcpp publisher/node when spin() returns
    void stop_worker_threads();
    void exec_in_thread(rclcpp::AnyExecutable& any_executable);
    void thread_task(std::shared_ptr<PreemptableCallback> cb, std::shared_ptr<RTParams> params);
    void watchdog_task(std::shared_ptr<PreemptableCallback> cb, std::shared_ptr<RTParams> params);
    // create a worker or watchdog thread born at the SCHED_FIFO floor (explicit
    // sched, not inherited), so a half-initialized thread never runs at the
    // dispatcher's MAX_PRIORITY before it configures its own band. returns true
    // and fills *out on success. is_watchdog selects which task function runs
    bool spawn_rt_thread(bool is_watchdog, std::shared_ptr<PreemptableCallback> cb,
        std::shared_ptr<RTParams> params, pthread_t* out);
    // C entry point for spawn_rt_thread; unpacks the heap context and dispatches
    // to thread_task/watchdog_task
    static void* rt_thread_entry(void* arg);
    std::string describe_executable(rclcpp::AnyExecutable& any_executable);
    // push a priority to the kernel. safe to call from any thread: it touches
    // no shared container, only the given tid
    void apply_sched_attr(pid_t tid, uint32_t priority);
    // BLUE/GREEN differ from ORANGE/RED only along the physics axis; a switch
    // that crosses this line moves HI periods
    static bool is_close_mode(GlobalSystemMode mode);

    // the MC model, in one place. pure functions of static config + mode, so
    // every caller derives the same (T, C) for a task
    uint64_t period_for(const std::shared_ptr<RTParams>& params, GlobalSystemMode mode);
    static uint64_t budget_for(const std::shared_ptr<RTParams>& params, GlobalSystemMode mode);

    // reparameterize every task for the given mode. spin thread only - it walks
    // the thread maps
    void apply_mode(GlobalSystemMode mode);

    // rebuild the whole priority assignment from the currently-released set.
    // called from two points: a release (the released set changes) and
    // apply_mode() (a task's parameters change). completions don't
    // re-rank: the completed thread blocks on its semaphore, so its stale
    // priority is unused meanwhile, and the released set's relative ordering
    // is unchanged. safe to call from spin or watchdog: maps_mutex_ protects
    // the map walk, and apply_sched_attr is safe from any thread
    void recompute_priorities();

    // called on a HI task's watchdog thread the moment it exceeds its budget,
    // while the offending job is still running
    void on_overrun();

    // spin thread. lowers the mode back down the overrun axis (GREEN -> BLUE,
    // RED -> ORANGE) at an idle instant
    void poll_overrun_deescalation();

public:
    RCLCPP_SHARED_PTR_DEFINITIONS(PreemptExecutor)
    void spin() override;

    // not virtual in parent class
    void execute_any_executable(rclcpp::AnyExecutable& any_exec);

    void set_params(const void* handle, uint64_t period_us, uint64_t duration_us, std::string name);
    void set_params(const void* handle, std::string name);
    // static config that never changes with the mode. call once, before spin().
    // period_CL_us is for HI tasks, period_BG_us for LO tasks
    void set_task_config(const void* handle, TaskCriticality task_crit, uint64_t duration_HI_us,
        uint64_t period_CL_us = 0, uint64_t period_BG_us = 0);

    std::shared_ptr<RTParams> get_params(const void* handle);
    static const void* getHandle(rclcpp::AnyExecutable& any_executable);

    // the mode is a point on two independent axes, and each axis has exactly
    // one producer. requesting them separately means neither can clobber the
    // other: requests *combine* rather than replace, so a HI-overrun raised
    // while the application is asking for close mode gives RED, whichever lands
    // first
    //
    // the overrun axis (GREEN/RED) is ours: on_overrun() raises it, and only
    // poll_overrun_deescalation() lowers it - and only at an idle instant, so
    // an escalation can never be lost to a race
    std::atomic<bool> requested_overrun{false};
    // when the most recent HI-overrun was raised. the overrun axis stays up at
    // least overrun_min_us past it, then clears at the next idle instant
    std::atomic<uint64_t> last_overrun_us{0};
    uint64_t overrun_min_us = 500000;
    // the close axis (ORANGE/RED) is the application's: it reports the physics
    // event, and never has to work out which of the four modes that implies
    std::atomic<bool> requested_close{false};
    // wake spin so a requested mode switch lands now, not at the next release.
    // call after setting requested_close
    void wake() { interrupt_guard_condition_.trigger(); }

    // the mode currently in force, stored by apply_mode() once a switch lands
    std::atomic<GlobalSystemMode> current_mode{GlobalSystemMode::BLUE};
    // set by a requester to ask the spin thread for a mode switch; cleared once
    // applied. request_mode_switch_time is when it was raised, for logging defer
    std::atomic<bool> requesting_mode_switch{false};
    std::atomic<uint64_t> request_mode_switch_time{0};

    // the two axes, combined back into a mode
    static GlobalSystemMode mode_from(bool overrun, bool close);

    // m, the processors fpEDF gets to schedule on. set before spin()
    int num_processors = 1;

    // x, the scaling factor. HI tasks run at x * their period in BLUE and
    // ORANGE, which banks slack for a HI-overrun and spends it on a faster
    // response. set before spin(). x = 1 is plain EDF
    double scaling_factor = 1.0;

    // written only by the spin thread (starting_mode_switch, apply_mode); the
    // per-callback worker/watchdog loggers are merged in at shutdown. No lock.
    node_time_logger logger;
};
#endif  // RTIS_PREEMPT_EXECUTOR_HPP
