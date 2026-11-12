from dataclasses import dataclass

import numpy as np

import uunifast
from workload import TaskType, Workload

# lo fraction per task: wcet_low = wcet * lo_fraction;
# runtime optimism = C_HI/C_LO = 1/lo_fraction
LO_FRACTION_RANGE = (0.2, 0.8)          # runtime optimism = C_HI/C_LO in [1.1, 5.0]
# LO degraded period multiplier: period_degraded = period * k_deg, k_deg > 1
DEGRADATION_PERIOD_MULT_RANGE = (1.5, 4.0)
# HI physics close/baseline period ratio: period_close = period * k_cl, 0 < k_cl < 1.
# The close period is floored at the task's WCET so C_HI/Tcl <= 1.
CLOSE_PERIOD_PHYS_MULT_RANGE = (0.05, 0.5)
# baseline period range (all tasks); this is the x-axis workload
PERIOD_BASE_RANGE: tuple[float, float] = (10.0, 1_000.0)
# max attempts before declaring the parameters infeasible (no valid taskset exists)
MAX_ATTEMPTS = 10000


@dataclass(frozen=True)
class GenerationParams:
    """Ranges controlling random taskset generation.

    Pinning a range to a single value (e.g. ``(0.4, 0.4)``) fixes that knob,
    which is useful when sweeping at a constant operating point.

    ``period_base_range`` is the baseline period range: the application's
    desired period ``T``, and the load the x-axis is normalized to. Physics-
    informed HI tasks derive a shorter close period by multiplying ``T`` by a
    factor in ``close_period_phys_mult_range`` (floored at their WCET).
    """
    lo_fraction_range: tuple[float, float] = LO_FRACTION_RANGE
    degradation_period_mult_range: tuple[float, float] = DEGRADATION_PERIOD_MULT_RANGE
    close_period_phys_mult_range: tuple[float, float] = CLOSE_PERIOD_PHYS_MULT_RANGE
    period_base_range: tuple[float, float] = PERIOD_BASE_RANGE  # baseline T
    max_attempts: int = MAX_ATTEMPTS


DEFAULT_GENERATION_PARAMS = GenerationParams()

# fixed count, inclusive (min, max) tuple, or a range of counts
TaskCount = int | tuple[int, int] | range


class _AssumptionViolation(Exception):
    """raised internally when a generated taskset breaks a model assumption"""


class InfeasibleGeneration(ValueError):
    """raised when no taskset satisfies the model within ``max_attempts``"""


def build_testcase(
    m: int,
    unorm: float,
    num_tasks: TaskCount,
    proportion_hi: float,
    proportion_phys: float,
    seed: int | None = None,
    *,
    params: GenerationParams = DEFAULT_GENERATION_PARAMS,
) -> Workload:
    """
    Build a test case for schedulability analysis.

    Always returns a taskset that satisfies the system-model assumptions:
    period orderings (Tcl <= T <= Tdeg) and C_HI/Tcl <= 1 are enforced by
    construction (Tcl is floored at the WCET); U_LO^LO <= Umax and
    C_LO/T <= 1 (LO) are enforced by rejection sampling (regenerate until
    params.max_attempts).

    Periods are drawn as baseline periods, and costs are derived from them, so
    the nominal single-mode taskset (pessimistic WCET at baseline periods) has
    the requested utilization; that is baseline A and the x-axis. Physics-
    informed HI tasks keep their cost and derive a shorter close period
    ``max(k_cl * T, wcet)``; LO tasks lengthen their degraded period. Every
    task's LO-mode execution time is ``lo_fraction * wcet``.

    All randomness is driven by ``seed``, so the same arguments (including
    ``params``) produce the same taskset.  Per-task baseline parameters
    (periods, costs, LO fractions, close/degraded multipliers) are drawn
    before the proportion-dependent type assignment, so changing
    ``proportion_hi`` or ``proportion_phys`` reuses the same baseline
    taskset; only the task types change.

    :param m: Number of processors
    :param unorm: normalized utilization of baseline A;
        sum(wcet/period) over all tasks equals unorm * m. Because costs are
        derived from the baseline periods, this total (and therefore the
        x-axis) does not depend on the criticality/physics split.
    :param num_tasks: Number of tasks to generate. If a tuple or range is
        provided, a random number of tasks is drawn from it.
    :param proportion_hi: Proportion of high-priority tasks
    :param proportion_phys: Proportion of HI tasks that are physics-informed
    :param seed: Optional RNG seed for reproducibility
    :param params: Generation ranges and retry limit (defaults to module constants)
    :return: Workload object containing the generated tasks
    """

    rng = np.random.default_rng(seed)

    # Determine the number of tasks to generate
    num_tasks = resolve_num_tasks(num_tasks, rng)

    for _ in range(params.max_attempts):
        try:
            return _generate_one(
                rng, m, unorm, num_tasks, proportion_hi, proportion_phys, params
            )
        except _AssumptionViolation:
            continue

    raise InfeasibleGeneration(
        f"unable to generate a valid taskset after {params.max_attempts} attempts; "
        f"parameters likely infeasible (m={m}, unorm={unorm}, num_tasks={num_tasks}, "
        f"proportion_hi={proportion_hi}, proportion_phys={proportion_phys})"
    )


def num_tasks_bounds(num_tasks: TaskCount) -> tuple[int, int]:
    """Inclusive (min, max) task count that ``num_tasks`` can produce."""
    if isinstance(num_tasks, range):
        if len(num_tasks) == 0:
            raise ValueError(f"task-count range must not be empty; got {num_tasks!r}")
        lo, hi = min(num_tasks), max(num_tasks)
    elif isinstance(num_tasks, tuple):
        lo, hi = num_tasks
    else:
        lo = hi = int(num_tasks)
    if lo < 1:
        raise ValueError(f"task count must be positive; got {num_tasks!r}")
    if lo > hi:
        raise ValueError(
            f"task-count bounds must be (min, max) with min <= max; got {num_tasks!r}"
        )
    return lo, hi


def resolve_num_tasks(num_tasks: TaskCount, rng: np.random.Generator) -> int:
    """Draw one concrete task count from a fixed value, tuple, or range."""
    if isinstance(num_tasks, range):
        num_tasks_bounds(num_tasks)  # validate before indexing
        return int(num_tasks[int(rng.integers(len(num_tasks)))])
    lo, hi = num_tasks_bounds(num_tasks)
    return int(rng.integers(lo, hi + 1))


def _generate_one(
    rng: np.random.Generator,
    m: int,
    unorm: float,
    num_tasks: int,
    proportion_hi: float,
    proportion_phys: float,
    params: GenerationParams,
) -> Workload:
    """single generation attempt; raises _AssumptionViolation on bound violation"""

    # Validate period ratios once per attempt so a bad range fails loudly.
    k_close_lo, k_close_hi = params.close_period_phys_mult_range
    if not (0.0 < k_close_lo <= k_close_hi < 1.0):
        raise ValueError(
            "close_period_phys_mult_range must satisfy 0 < min <= max < 1; "
            f"got {params.close_period_phys_mult_range}"
        )
    lo_lo, lo_hi = params.lo_fraction_range
    if not (0.0 < lo_lo <= lo_hi <= 1.0):
        raise ValueError(
            "lo_fraction_range must satisfy 0 < min <= max <= 1 "
            f"(runtime optimism >= 1); got {params.lo_fraction_range}"
        )
    deg_lo, deg_hi = params.degradation_period_mult_range
    if not (1.0 < deg_lo <= deg_hi):
        raise ValueError(
            "degradation_period_mult_range must satisfy 1 < min <= max "
            f"(Tdeg > T); got {params.degradation_period_mult_range}"
        )

    # Draw every per-task parameter that defines the baseline taskset *before*
    # any proportion-dependent choice.  Otherwise changing prop_hi/prop_phys
    # shifts the RNG stream and silently changes the baseline periods/costs,
    # so a sweep would compare different tasksets instead of the same ones
    # with different criticality/physics assignments.
    #
    # Baseline utilizations using UUniFast: sum(wcet/period) = unorm * m.
    utilizations: np.ndarray = uunifast.gen_uunifastdiscard(
        1, unorm * m, num_tasks, rng=rng
    )[0]

    # Baseline periods (the application's desired rate); these define the
    # x-axis workload, and wcet = util * period.
    periods = rng.uniform(*params.period_base_range, num_tasks)
    wcets = utilizations * periods

    # wcet_low = wcet * lo_fraction (optimistic estimate used in LO mode).
    lo_fraction = rng.uniform(*params.lo_fraction_range, num_tasks)
    wcets_low = wcets * lo_fraction

    # Per-task multipliers for close/degraded periods.  Draw them for every
    # task (not only the tasks that end up physics/LO) so the multipliers stay
    # attached to their task when the proportions change.
    close_mult = rng.uniform(*params.close_period_phys_mult_range, num_tasks)
    deg_mult = rng.uniform(*params.degradation_period_mult_range, num_tasks)

    # Determine the number of high-priority tasks
    num_hi_tasks = int(proportion_hi * num_tasks)
    # at least one high-priority task is required
    if num_hi_tasks == 0:
        num_hi_tasks = 1

    # Determine the number of physical tasks (proportion of HI tasks)
    num_phys_tasks = int(proportion_phys * num_hi_tasks)

    # Assign HI criticality, then pick which HIs are physics-informed
    is_hi = [True] * num_hi_tasks + [False] * (num_tasks - num_hi_tasks)
    hi_slots = [i for i, hi in enumerate(is_hi) if hi]
    phys_slots = (
        set(rng.choice(hi_slots, size=num_phys_tasks, replace=False).tolist())
        if num_phys_tasks > 0
        else set()
    )

    # task type: HIGH_PHYS for physics HIs, HIGH for other HIs, LOW otherwise
    task_types = [
        TaskType.HIGH_PHYS
        if i in phys_slots
        else (TaskType.HIGH if is_hi[i] else TaskType.LOW)
        for i in range(num_tasks)
    ]
    # shuffle so HI/LO and physics aren't clustered
    perm = rng.permutation(num_tasks)
    task_types = [task_types[i] for i in perm]

    # Derive close/degraded periods from the stable per-task multipliers.
    # ordering: period_degraded >= period >= period_close.
    periods_close = np.copy(periods)
    periods_degraded = np.copy(periods)

    for i in range(num_tasks):
        if task_types[i] == TaskType.HIGH_PHYS:
            # A task cannot run faster than its WCET; this also enforces
            # the model assumption C_HI/Tcl <= 1.
            periods_close[i] = max(periods[i] * close_mult[i], wcets[i])
        elif task_types[i].criticality == TaskType.LOW:
            # for LO tasks, period_close = period
            # period_degraded = period * k_deg, k_deg > 1
            periods_degraded[i] = periods[i] * deg_mult[i]
        # HIGH (non-physics): period_close = period_degraded = period

    workload = Workload(
        wcet=wcets.tolist(),
        wcet_low=wcets_low.tolist(),
        period=periods.tolist(),
        period_degraded=periods_degraded.tolist(),
        task_type=task_types,
        period_close=periods_close.tolist(),
    )

    _check_assumptions(workload, m)

    return workload


def _check_assumptions(wl: Workload, m: int) -> None:
    """
    Check the system-model utilization assumptions:
        U_LO^LO = sum over LO tasks of wcet_low / period <= u_max = (m+1)/2
        C_HI / Tcl <= 1 for every HI task
        C_LO / T   <= 1 for every LO task
    (U_HI^LO <= U_LO^LO since Tdeg > T, so it needs no separate check.)
    """
    u_max = Workload.u_max(m)
    if not (wl.u_lo_lo() <= u_max):
        raise _AssumptionViolation(f"u_lo_lo = {wl.u_lo_lo():.4f} > u_max = {u_max:.4f}")
    for i, t in enumerate(wl.task_type):
        if t.criticality == TaskType.HIGH:
            if wl.wcet[i] / wl.period_close[i] > 1:
                raise _AssumptionViolation(f"task {i}: C_HI/Tcl > 1")
        elif wl.wcet_low[i] / wl.period[i] > 1:
            raise _AssumptionViolation(f"task {i}: C_LO/T > 1")


def main():
    # Example usage
    m = 2  # Number of processors
    unorm = 0.80  # Normalized utilization
    num_tasks = (10, 20)  # Range for number of tasks
    proportion_hi = 0.5  # Proportion of high-priority tasks
    proportion_phys = 1.0  # Proportion of physical tasks

    workload = build_testcase(
        m, unorm, num_tasks, proportion_hi, proportion_phys, seed=0
    )
    print(workload)

    sched, x = workload.is_schedulable(m)
    print(f"Single sample schedulable on {m} processors: {sched} (x={x})")

    # generate multiple workloads and check schedulability
    num_workloads = 1000
    num_schedulable_no_x = 0
    num_schedulable_with_x = 0
    for i in range(num_workloads):
        workload = build_testcase(
            m, unorm, num_tasks, proportion_hi, proportion_phys, seed=i
        )
        sched, x = workload.is_schedulable(m)
        if sched:
            if x:
                num_schedulable_with_x += 1
            else:
                num_schedulable_no_x += 1

    print(
        f"Schedulable workloads (No X): {num_schedulable_no_x}/{num_workloads} ({num_schedulable_no_x / num_workloads * 100:.2f}%)"
    )
    print(
        f"Schedulable workloads (With X): {num_schedulable_with_x}/{num_workloads} ({num_schedulable_with_x / num_workloads * 100:.2f}%)"
    )
    print(
        f"Schedulable workloads: {num_schedulable_no_x+num_schedulable_with_x}/{num_workloads} ({(num_schedulable_no_x + num_schedulable_with_x) / num_workloads * 100:.2f}%)"
    )

    # example sweep across task count
    print("\nSweep across task count:")
    for nt in range(5, 21):
        num_schedulable_no_x = 0
        num_schedulable_with_x = 0
        for i in range(num_workloads):
            workload = build_testcase(
                m, unorm, nt, proportion_hi, proportion_phys, seed=i
            )
            sched, x = workload.is_schedulable(m)
            if sched:
                if x:
                    num_schedulable_with_x += 1
                else:
                    num_schedulable_no_x += 1
        print(
            f"Num tasks: {nt}, Schedulable: {num_schedulable_with_x}/{num_workloads} ({num_schedulable_with_x / num_workloads * 100:.2f}%)"
        )

    # sweep unorm
    print("\nSweep across normalized utilization:")
    for u in np.arange(0.1, 2.1, 0.1):
        num_schedulable_no_x = 0
        num_schedulable_with_x = 0
        for i in range(num_workloads):
            workload = build_testcase(
                m, u, num_tasks, proportion_hi, proportion_phys, seed=i
            )
            sched, x = workload.is_schedulable(m)
            if sched:
                if x:
                    num_schedulable_with_x += 1
                else:
                    num_schedulable_no_x += 1
        print(
            f"Normalized utilization: {u:.1f}, Schedulable: {num_schedulable_with_x}/{num_workloads} ({num_schedulable_with_x / num_workloads * 100:.2f}%)"
        )

    # Whole Sweep
    # num_workloads = 100
    print("\nSweep across all parameters:")
    num_workloads = 1000
    total_needed_x = 0
    total = 0
    for m in range(2, 3):
        for u in np.linspace(0.5, 1.0, 6):
            for nt in range(5, 21):
                for p_hi in np.linspace(0.1, 1.0, 10):
                    num_schedulable_no_x = 0
                    num_schedulable_with_x = 0
                    for i in range(num_workloads):
                        workload = build_testcase(
                            m, u, num_tasks, p_hi, proportion_phys, seed=i
                        )
                        sched, x = workload.is_schedulable(m)
                        if sched:
                            if x:
                                num_schedulable_with_x += 1
                            else:
                                num_schedulable_no_x += 1
                    total_needed_x += num_schedulable_with_x
                    total += num_schedulable_no_x + num_schedulable_with_x
                    print(
                        f"Normalized utilization: {u:.1f}, Schedulable: {num_schedulable_with_x+num_schedulable_no_x}/{num_workloads} ({(num_schedulable_with_x+num_schedulable_no_x) / num_workloads * 100:.2f}%), No X: {num_schedulable_no_x}/{num_workloads} ({num_schedulable_no_x / num_workloads * 100:.2f}%), With X: {num_schedulable_with_x}/{num_workloads} ({num_schedulable_with_x / num_workloads * 100:.2f}%)"
                        )
    print(f"Needed X: {total_needed_x}/{total}")


if __name__ == "__main__":
    main()
