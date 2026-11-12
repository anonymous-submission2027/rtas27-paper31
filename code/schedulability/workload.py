from enum import Enum

import schedtests


class TaskType(Enum):
    HIGH = 1  # HI criticality, not physics-informed
    HIGH_PHYS = 2  # HI criticality, physics-informed (Tcl < T)
    LOW = 3  # LO criticality (never physics-informed, per model)

    @property
    def criticality(self) -> "TaskType":
        # collapse to HI/LO for analysis-side sums
        return TaskType.HIGH if self in (TaskType.HIGH, TaskType.HIGH_PHYS) else self

    @property
    def is_phys(self) -> bool:
        return self == TaskType.HIGH_PHYS


class Workload:
    def __init__(
        self,
        wcet: list[float],
        wcet_low: list[float],
        period: list[float],
        period_degraded: list[float],
        task_type: list[TaskType],
        period_close: list[float] | None = None,
    ):
        """

        :param wcet: Worst-case execution time for each task
        :param wcet_low: Worst-case execution time for each task in low mode
        :param period: Period for each task
        :param period_close: Period for each task in close mode. if LO, then period_close = period
        :param period_degraded: Period for each task in degraded mode. if HI, then period_degraded = period
        :param task_type: Type of each task (high, high_phys, or low)
        """
        self.wcet = wcet
        self.wcet_low = wcet_low
        self.period = period
        self.period_degraded = period_degraded
        self.task_type = task_type
        self.period_close = period_close if period_close is not None else list(period)

    def to_pretty_table(self) -> str:
        """
        simple table representation of the workload
        """
        table = "Workload:\nTask\tWCET\tWCET Low\tPeriod\tPeriod Close\tPeriod Degraded\tTask Type\n"
        for i in range(len(self.wcet)):
            table += (
                f"{i}\t{self.wcet[i]:.2f}\t{self.wcet_low[i]:.2f}\t{self.period[i]:.2f}"
                f"\t{self.period_close[i]:.2f}\t{self.period_degraded[i]:.2f}"
                f"\t{self.task_type[i].name}\n"
            )

        table += f"naive utilization: {self.naive_utilization():.4f}\n"
        return table

    def __repr__(self):
        return (
            f"Workload(wcet={self.wcet}, wcet_low={self.wcet_low}, period={self.period},"
            f" period_close={self.period_close}, period_degraded={self.period_degraded},"
            f" task_type={self.task_type})"
        )

    def __str__(self):
        return self.to_pretty_table()

    # utility functions

    def naive_utilization(self) -> float:
        """
        utilization if run using pessimistic WCETs and original periods
        """
        return sum(w / p for w, p in zip(self.wcet, self.period))

    @staticmethod
    def u_max(m: int) -> float:
        # fpEDF schedulable utilization bound
        return (m + 1) / 2.0

    # per-mode HI-task utilizations (overruns only affect LO tasks)

    def u_blue_hi(self) -> float:
        # sum over HI of wcet_low / period
        return sum(self.wcet_low[i] / self.period[i] for i in self._hi_indices())

    def u_green_hi(self) -> float:
        # sum over HI of wcet / period
        return sum(self.wcet[i] / self.period[i] for i in self._hi_indices())

    def u_orange_hi(self) -> float:
        # sum over HI of wcet_low / period_close
        return sum(self.wcet_low[i] / self.period_close[i] for i in self._hi_indices())

    def u_red_hi(self) -> float:
        # sum over HI of wcet / period_close
        return sum(self.wcet[i] / self.period_close[i] for i in self._hi_indices())

    # per-mode LO-task utilizations (an overrunning LO job is dropped, so LO
    # tasks always cost wcet_low)
    def u_lo_lo(self) -> float:
        # Blue: sum over LO of wcet_low / period
        return sum(self.wcet_low[i] / self.period[i] for i in self._lo_indices())

    def u_hi_lo(self) -> float:
        # every other mode: sum over LO of wcet_low / period_degraded
        return sum(self.wcet_low[i] / self.period_degraded[i] for i in self._lo_indices())

    # classical (single-mode) baselines

    def nominal_utilizations(self) -> list[float]:
        """Per-task utilizations of baseline A (the nominal system).

        An implementer's unoptimized system: every task runs its pessimistic
        WCET at its baseline period ``T``. Physics-informed tasks are *not*
        forced to their close period here, so this is the load the x-axis is
        normalized to. It is the UUniFast draw and therefore does not depend on
        the HI/LO split or on the physics proportion.
        """
        return [w / p for w, p in zip(self.wcet, self.period)]

    def u_nominal(self) -> float:
        """Total utilization of baseline A (nominal periods)."""
        return sum(self.nominal_utilizations())

    def u_nominal_max(self) -> float:
        """Largest single-task utilization in baseline A."""
        return max(self.nominal_utilizations(), default=0.0)

    def close_utilizations(self) -> list[float]:
        """Per-task utilizations of baseline B (the close-period system).

        The same task set with every physics-informed task forced to its close
        period ``Tcl`` all the time -- the safe but pessimistic system an
        implementer falls back to when the nominal periods cannot meet the
        physical safety requirement. Unlike baseline A, this load grows with
        the number of physics-informed tasks.
        """
        return [w / p for w, p in zip(self.wcet, self.period_close)]

    def u_close(self) -> float:
        """Total utilization of baseline B (close periods)."""
        return sum(self.close_utilizations())

    def u_close_max(self) -> float:
        """Largest single-task utilization in baseline B."""
        return max(self.close_utilizations(), default=0.0)

    def _density_test(self, utilizations: list[float], m: int) -> bool:
        """Global-EDF density test on a single-mode workload.

            U <= m - (m - 1) * U_max

        Kept as a convenience alias for the cheapest baseline test; see
        ``schedtests`` for BCL-RTA.
        """
        bound = m - (m - 1) * max(utilizations, default=0.0)
        return sum(utilizations) <= bound + schedtests.TOL * m

    def is_schedulable_nominal(self, m: int,
                               test: str = schedtests.DEFAULT_BASELINE_TEST) -> bool:
        """Baseline A: global-EDF test at nominal periods.

        ``test`` is one of ``density``, ``rta`` or ``best`` (the default
        disjunction); see :mod:`schedtests`.
        """
        return schedtests.is_schedulable(self.wcet, self.period, m, method=test)

    def is_schedulable_close(self, m: int,
                             test: str = schedtests.DEFAULT_BASELINE_TEST) -> bool:
        """Baseline B: global-EDF test with physics at close periods."""
        return schedtests.is_schedulable(self.wcet, self.period_close, m,
                                         method=test)

    def is_schedulable(self, m: int) -> tuple[bool, float | None]:
        """
        Run the schedulability test (Theorem 1). Returns (schedulable, x).
        part one:  u_lo_lo + u_red_hi <= umax  (x = None, no scaling needed)
        part two:  u_orange_hi / (umax - u_lo_lo)
                       + u_red_hi / (umax - u_hi_lo) <= 1,
                   and a valid x exists (see scaling_factor).
        """
        umax = self.u_max(m)
        # part one: fpEDF alone, no x needed
        if self.u_lo_lo() + self.u_red_hi() <= umax:
            return (True, None)
        x = self.scaling_factor(m)
        if x is None:
            return (False, None)
        return (True, x)

    def scaling_factor(self, m: int) -> float | None:
        """
        Minimum valid scaling factor x in Theorem 1's bound.
        x scales HI periods in Blue (xT) and Orange (xTcl) only; Green/Red are unscaled.

            lower = max(u_orange_hi / (umax - u_lo_lo), x_min)
            upper = min(1 - u_red_hi / (umax - u_hi_lo), x_max)

        where x_min = max over HI tasks of C_LO / Tcl and
        x_max = 1 - max over HI tasks of C_HI / Tcl.
        returns None if part one passes (no x needed) or if no x exists;
        callers wanting to distinguish the two should call is_schedulable.
        """
        umax = self.u_max(m)
        # part one passes -> fpEDF alone, no scaling factor applies
        if self.u_lo_lo() + self.u_red_hi() <= umax:
            return None
        slack_blue = umax - self.u_lo_lo()
        slack_deg = umax - self.u_hi_lo()
        if slack_blue <= 0 or slack_deg <= 0:
            return None
        # part-two feasibility condition from Theorem 1
        if self.u_orange_hi() / slack_blue + self.u_red_hi() / slack_deg > 1:
            return None
        hi = self._hi_indices()
        x_min = max((self.wcet_low[i] / self.period_close[i] for i in hi), default=0.0)
        x_max = 1 - max((self.wcet[i] / self.period_close[i] for i in hi), default=0.0)
        lower = max(self.u_orange_hi() / slack_blue, x_min)
        upper = min(1 - self.u_red_hi() / slack_deg, x_max)
        if lower > upper:
            return None
        return lower

    def _hi_indices(self) -> list[int]:
        return [i for i, t in enumerate(self.task_type) if t.criticality == TaskType.HIGH]

    def _lo_indices(self) -> list[int]:
        return [i for i, t in enumerate(self.task_type) if t.criticality == TaskType.LOW]
