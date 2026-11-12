"""Global-EDF schedulability tests for the single-mode baselines.

The baselines are ordinary implicit-deadline sporadic task systems scheduled
by global EDF on ``m`` identical processors.  Several *sufficient* tests are
available; because each one only ever under-approximates feasibility, their
disjunction is also sound and is the strongest certificate we can get for
free.

    density  Goossens et al.'s utilization/density test
                 U <= m - (m - 1) * U_max
             Cheap but pessimistic: it only looks at the largest task.

    rta      Bertogna & Cirinei (2007), "Response-Time Analysis for Globally
             Scheduled Symmetric Multiprocessor Platforms".  Response-time
             fixpoint with iteratively improved per-task slack.  Usually the
             strongest test at low/normal load, but not uniformly stronger
             than density, so ``best`` takes the union.

    best     density OR rta (default).

BCL (Bertogna, Cirinei & Lipari 2005) is deliberately *not* included: the
BCL-RTA test above dominates it (a known result, and it held on every task set
we checked), and BCL contributed no additional certified sets on these
workloads.  See notes.md for the ablation.

None of these enumerate a hyperperiod: RTA is polynomial in the task count (a
few nested loops), so 32-task sets are inexpensive.  Only an exact schedule
simulation or a processor-demand test needs the hyperperiod -- and the
generated periods are non-integral, so their LCM is not even defined.
"""

import math

# Relative tolerance for the utilization/interference sums.  Costs are
# generated as ``util * period``, so re-summing them can land an ulp above the
# intended bound.
TOL = 1e-12

BASELINE_TESTS = ("density", "rta", "best")
DEFAULT_BASELINE_TEST = "best"


def density_test(costs, periods, m: int) -> bool:
    """Sufficient global-EDF test: U <= m - (m - 1) * U_max.

    Also the cheap first filter in ``best``.
    """
    utilizations = [c / p for c, p in zip(costs, periods)]
    u_max = max(utilizations, default=0.0)
    return sum(utilizations) <= m - (m - 1) * u_max + TOL * m


def _edf_workload(length, cost, period, slack) -> float:
    """EDF interference bound, Equ. (5)/(9) of Bertogna & Cirinei (2007)."""
    jobs = math.floor(length / period)
    remainder = length - jobs * period
    return jobs * cost + min(cost, max(0.0, remainder - slack))


def _rta_response(k, costs, periods, m: int, slack, max_iter: int = 10_000):
    """Response-time bound for tau_k at the current slack estimates.

    Returns ``None`` when the fixpoint does not converge before ``max_iter``
    (treated as unschedulable by the caller: the bound is then unknown, and
    failing the test is the sound choice).
    """
    c_k, d_k = costs[k], periods[k]
    n = len(costs)
    # The EDF work bound depends only on tau_k's deadline and the other
    # tasks, not on the response-time iterate, so hoist it out of the fixpoint
    # (this is the hot loop: it dominates RTA's runtime).
    others = []
    for i in range(n):
        if i == k:
            continue
        c_i, t_i = costs[i], periods[i]
        edf = _edf_workload(d_k, c_i, t_i, slack[i])
        others.append((c_i, t_i, t_i - c_i - slack[i], edf))

    def estimate(response: float) -> float:
        # During tau_k's response, each other task can contribute at most
        # response - C_k of work.  The paper's "+1" (Equ. 6) is the integral
        # time unit; it also breaks the degenerate fixed point at R = C_k.
        # Keeping it for real-valued periods is conservative (it can only
        # admit more interference, never less).
        delay_limit = response - c_k + 1.0
        total = 0.0
        for c_i, t_i, offset, edf in others:
            interval = response + offset
            if interval <= 0.0:
                continue
            jobs = math.floor(interval / t_i)
            workload = jobs * c_i + min(c_i, interval - jobs * t_i)
            if workload > edf:
                workload = edf
            if workload > delay_limit:
                workload = delay_limit
            total += workload
        return c_k + total / m

    last, response = c_k, estimate(c_k)
    for _ in range(max_iter):
        if response <= last + TOL:
            return response
        if response > d_k:
            return response
        last, response = response, estimate(response)
    return None


def rta_test(costs, periods, m: int, max_rounds: int = 25) -> bool:
    """Bertogna-Cirinei response-time analysis for global EDF.

    The per-task slack bounds are improved over a few rounds (as in the
    reference implementation); the set is schedulable when every response
    time fits within its implicit deadline.
    """
    n = len(costs)
    # Necessary condition; also avoids the expensive fixpoint at high load.
    if sum(c / p for c, p in zip(costs, periods)) > m + TOL * m:
        return False
    slack = [0.0] * n
    for _ in range(max_rounds):
        all_schedulable = True
        updated = False
        for k in range(n):
            response = _rta_response(k, costs, periods, m, slack)
            if response is not None and response <= periods[k] + TOL:
                new_slack = periods[k] - response
                if new_slack > slack[k] + TOL:
                    slack[k] = new_slack
                    updated = True
            else:
                all_schedulable = False
        if all_schedulable:
            return True
        if not updated:
            return False
    return False


def is_schedulable(costs, periods, m: int,
                   method: str = DEFAULT_BASELINE_TEST) -> bool:
    """Run one baseline test (or the disjunction of all of them)."""
    # A sequential task needs C_i <= D_i = T_i on any number of processors.
    if any(c > p + TOL for c, p in zip(costs, periods)):
        return False
    if method == "density":
        return density_test(costs, periods, m)
    if method == "rta":
        return rta_test(costs, periods, m)
    if method == "best":
        # Ordered cheapest-first.  A pass is a proof, so short-circuiting is
        # safe and keeps the cost near the density test for easy task sets.
        return (density_test(costs, periods, m)
                or rta_test(costs, periods, m))
    raise ValueError(
        f"unknown baseline test {method!r}; choose from {BASELINE_TESTS}"
    )
