#!/usr/bin/env python3
"""Sweep normalized nominal utilization for several series values (default:
runtime optimism) and log the schedulable fraction to CSV -- the classic MC
schedulability curve (cf. Fig. 7 of the cited work): x-axis = normalized
nominal utilization (baseline A), one line per series value.

For each (series, unorm) point, --samples random tasksets are generated and each
is classified as:
  part1     schedulable by fpEDF alone (scaling factor x not needed)
  xmatters  fpEDF fails but a valid x recovers it (x is load-bearing)
  unsched   infeasible even with x
"schedulable" = part1 + xmatters. part1 alone (fpEDF-only) is logged too, so the
plot can show what the scaling factor x buys.

Samples that exhaust ``max_attempts`` without producing a taskset that satisfies
the model are counted as ``genfail``, not as unschedulable, and are excluded
from the fractions. Each series value prints its failure rate so the retry
budget can be tuned (``--max-attempts``).

  nominal   baseline A: the unoptimized system, every task at its baseline
            period with its pessimistic WCET. Evaluated with a global-EDF
            schedulability test (density, BCL-RTA, or their union; select with
            --baseline-test). This load is the x-axis and does not depend on
            prop_hi or prop_phys.

  close     baseline B: the same system with physics-informed tasks forced to
            their close periods all the time -- the safe but pessimistic
            fallback. Evaluated with the same test. This load grows with the
            number of physics-informed tasks.

    python3 sweep.py                            # unorm x runtime_optimism={2,4,8,16} -> sweep_results.csv
    python3 sweep.py -n 1000 -o out.csv
    python3 sweep.py --series m --values 2 4 8  # lines over m instead of runtime_optimism

Series/knob meanings: runtime optimism = C_HI/C_LO (=1/lo_fraction),
Tcl = T_close/T, Tdeg = T_deg/T, plus m, ntasks, prop_hi, prop_phys.
runtime_optimism/Tcl/Tdeg sweep with both range ends pinned; use
runtime_optimism_min/runtime_optimism_max (etc.) to sweep one end only.
"""
import argparse
import csv
import os
from collections.abc import Iterator, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from generate_tasks import (
    MAX_ATTEMPTS,
    DEFAULT_GENERATION_PARAMS,
    GenerationParams,
    InfeasibleGeneration,
    TaskCount,
    build_testcase,
    num_tasks_bounds,
)
from schedtests import BASELINE_TESTS, DEFAULT_BASELINE_TEST


@dataclass(frozen=True)
class SweepConfig:
    """One point of the (series x normalized-utilization) sweep.

    Generation knobs are (min, max) ranges; equal endpoints pin the knob.
    ``ntasks`` is a fixed int or a ``range``/``(min, max)`` tuple drawn per
    generated taskset.
    """
    m: int = 4
    ntasks: TaskCount = range(16, 32)
    prop_hi: float = 0.5
    prop_phys: float = 0.5
    runtime_optimism_min: float = 1.5   # C_HI/C_LO (= 1/lo_fraction)
    runtime_optimism_max: float = 4.0
    Tcl_min: float = 0.1     # T_close/T
    Tcl_max: float = 0.5
    Tdeg_min: float = 2.0     # T_deg/T
    Tdeg_max: float = 8.0
    max_attempts: int = MAX_ATTEMPTS   # rejection-sampling retry budget
    baseline_test: str = DEFAULT_BASELINE_TEST  # density | rta | best
    unorm: float = 0.0        # normalized nominal utilization (per grid point)

    @property
    def lo_fraction_range(self) -> tuple[float, float]:
        """wcet_low/wcet range; runtime optimism = 1/lo_fraction, so invert."""
        return (1.0 / self.runtime_optimism_max,
                1.0 / self.runtime_optimism_min)

    @property
    def close_period_phys_mult_range(self) -> tuple[float, float]:
        """T_close/T range for HI physics tasks."""
        return (self.Tcl_min, self.Tcl_max)

    @property
    def degradation_period_mult_range(self) -> tuple[float, float]:
        """T_deg/T range for LO tasks."""
        return (self.Tdeg_min, self.Tdeg_max)

    @property
    def period_base_range(self) -> tuple[float, float]:
        """Base (close-mode for physics) period range; not swept."""
        return DEFAULT_GENERATION_PARAMS.period_base_range

    def generation_params(self) -> GenerationParams:
        """Materialize the generation ranges for this sweep point."""
        return GenerationParams(
            lo_fraction_range=self.lo_fraction_range,
            close_period_phys_mult_range=self.close_period_phys_mult_range,
            degradation_period_mult_range=self.degradation_period_mult_range,
            period_base_range=self.period_base_range,
            max_attempts=self.max_attempts,
        )


# held fixed while (series x normalized-utilization) is swept
FIXED = SweepConfig()
# range knobs: --series runtime_optimism pins both ends; *_min/*_max vary one
RANGE_KNOBS = ("runtime_optimism", "Tcl", "Tdeg")
# knobs that must be whole numbers even though --values parses floats
INTEGER_KNOBS = ("m", "ntasks")
# config fields written to CSV (everything except the x-axis)
CONFIG_COLUMNS = [f.name for f in fields(SweepConfig) if f.name != "unorm"]
# knobs that can distinguish the lines, including the pinned range aliases;
# baseline_test is a string choice, not a numeric series
SERIES_CHOICES = [c for c in (*CONFIG_COLUMNS, *RANGE_KNOBS)
                  if c != "baseline_test"]
# normalized-utilization axis: wide and fine for a smooth curve
UNORM_GRID = np.linspace(0.20, 1.10, 46).tolist()
SERIES_DEFAULT = ("runtime_optimism", [2.0, 4.0, 8.0, 16.0])


@dataclass
class Classification:
    """Outcome counts for one (series, unorm) sweep point."""
    part1: int = 0
    xmatters: int = 0
    unsched: int = 0
    genfail: int = 0
    nominal: int = 0
    close: int = 0

    @property
    def n(self) -> int:
        """Successfully generated samples (excludes ``genfail``)."""
        return self.part1 + self.xmatters + self.unsched

    @property
    def attempts(self) -> int:
        return self.n + self.genfail

    @property
    def genfail_pct(self) -> float:
        return round(100.0 * self.genfail / self.attempts, 2) if self.attempts else 0.0

    @property
    def part1_pct(self) -> float:
        return round(100.0 * self.part1 / self.n, 2) if self.n else 0.0

    @property
    def sched_pct(self) -> float:
        return round(100.0 * (self.part1 + self.xmatters) / self.n, 2) if self.n else 0.0

    @property
    def nominal_pct(self) -> float:
        return round(100.0 * self.nominal / self.n, 2) if self.n else 0.0

    @property
    def close_pct(self) -> float:
        return round(100.0 * self.close / self.n, 2) if self.n else 0.0


def classify(cfg: SweepConfig, n: int) -> Classification:
    # pin the inflation knobs for this batch
    params = cfg.generation_params()
    c = Classification()
    # UUniFast can't pack unorm * m into a task count; check the largest draw
    # so we only skip points where no sample could succeed.
    if cfg.unorm * cfg.m / num_tasks_bounds(cfg.ntasks)[1] > 0.9:
        return c
    for i in range(n):
        try:
            wl = build_testcase(cfg.m, cfg.unorm, cfg.ntasks, cfg.prop_hi,
                                cfg.prop_phys, seed=i, params=params)
        except InfeasibleGeneration:
            # Not an analytical result: no taskset satisfied the model within
            # max_attempts. Counted separately so the retry budget can be tuned.
            c.genfail += 1
            continue
        if wl.is_schedulable_nominal(cfg.m, cfg.baseline_test):
            c.nominal += 1
        if wl.is_schedulable_close(cfg.m, cfg.baseline_test):
            c.close += 1
        s, x = wl.is_schedulable(cfg.m)
        if s and x is None:
            c.part1 += 1
        elif s:
            c.xmatters += 1
        else:
            c.unsched += 1
    return c


def _series_fields(series: str, value: float) -> dict[str, float]:
    """Map a --series knob to the SweepConfig fields it sets.

    runtime_optimism/Tcl/Tdeg pin both ends; a *_min/*_max name varies just
    that end. Integer knobs are coerced (CLI values arrive as floats).
    """
    if series in RANGE_KNOBS:
        return {f"{series}_min": value, f"{series}_max": value}
    if series in INTEGER_KNOBS:
        if value != int(value):
            raise ValueError(f"{series} must be an integer; got {value:g}")
        return {series: int(value)}
    return {series: value}


def default_jobs() -> int:
    """Number of usable CPUs (honours affinity, e.g. in containers)."""
    try:
        return len(os.sched_getaffinity(0))
    except AttributeError:
        return os.cpu_count() or 1


def _classify_point(task: tuple[SweepConfig, int]) -> Classification:
    """Process-pool entry point; top-level so it can be pickled."""
    cfg, samples = task
    return classify(cfg, samples)


def run_points(points: list[SweepConfig], samples: int,
               pool: ProcessPoolExecutor | None = None
               ) -> Iterator[tuple[SweepConfig, Classification]]:
    """Classify points, yielding results in input order (serial or parallel).

    Processes are used because the work is CPU-bound and Python-heavy; every
    point is independent and fully seeded, so results do not depend on the
    number of workers.

    Pass the *whole* batch (all series values) in one call: ``pool.map``
    submits every point up front, so a slow straggler in one series value
    cannot leave workers idle while the next value starts.
    """
    if pool is None:
        for cfg in points:
            yield cfg, classify(cfg, samples)
        return
    tasks = ((cfg, samples) for cfg in points)
    yield from zip(points, pool.map(_classify_point, tasks))


def _config_row(cfg: SweepConfig) -> dict:
    """CSV fields for a config; a task-count spec becomes its inclusive bounds."""
    row = asdict(cfg)
    lo, hi = num_tasks_bounds(cfg.ntasks)
    row["ntasks"] = lo if lo == hi else f"{lo}-{hi}"
    return row


def run_sweep(
    base: SweepConfig,
    series: str,
    values: Sequence[float],
    samples: int,
    out: str,
    jobs: int | None = None,
    grid: Sequence[float] | None = None,
) -> None:
    """Run one (series x normalized-utilization) sweep and write its CSV."""
    if series not in SERIES_CHOICES:
        raise ValueError(f"unknown series {series!r}; choose from {SERIES_CHOICES}")
    jobs = default_jobs() if jobs is None else jobs
    if jobs < 1:
        raise ValueError("jobs must be at least 1")
    grid = UNORM_GRID if grid is None else grid

    cols = ["series", "series_value", "unorm", *CONFIG_COLUMNS, "n",
            "genfail", "genfail_pct", "part1", "xmatters", "unsched",
            "nominal", "close", "part1_pct", "sched_pct", "nominal_pct",
            "close_pct"]
    pool = ProcessPoolExecutor(max_workers=jobs) if jobs > 1 else None
    try:
        with open(out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()

            # Flatten (series value x unorm) into one batch.  A per-value
            # pool.map would block on each value's stragglers before starting
            # the next value; submitting everything at once keeps all workers
            # busy across series boundaries.
            specs = [(vi, sv, replace(base, unorm=u,
                                      **_series_fields(series, sv)))
                     for vi, sv in enumerate(values) for u in grid]
            points = [cfg for _, _, cfg in specs]
            summaries = [
                {"fails": 0, "attempts": 0, "fail_points": []}
                for _ in values
            ]
            remaining = [len(grid) for _ in values]
            print(f"{series} = {', '.join(f'{sv:g}' for sv in values)} "
                  f"({len(points)} points, {jobs} worker(s)) ...", flush=True)

            def print_summary(vi: int) -> None:
                sv = values[vi]
                summary = summaries[vi]
                fails, attempts = summary["fails"], summary["attempts"]
                if fails:
                    pct = 100.0 * fails / attempts if attempts else 0.0
                    print(f"{series} = {sv:g}: generation failures: "
                          f"{fails}/{attempts} ({pct:.2f}%) -- consider "
                          f"raising max_attempts (now {base.max_attempts})",
                          flush=True)
                    for u, nfail, nattempt in summary["fail_points"]:
                        print(f"    unorm={u:g}: {nfail}/{nattempt}", flush=True)
                else:
                    print(f"{series} = {sv:g}: generation failures: "
                          f"0/{attempts}", flush=True)

            for (vi, sv, cfg), (_, c) in zip(specs,
                                             run_points(points, samples, pool)):
                w.writerow(dict(series=series, series_value=sv, **_config_row(cfg),
                                n=c.n, genfail=c.genfail,
                                genfail_pct=c.genfail_pct,
                                part1=c.part1, xmatters=c.xmatters,
                                unsched=c.unsched, nominal=c.nominal,
                                close=c.close, part1_pct=c.part1_pct,
                                sched_pct=c.sched_pct,
                                nominal_pct=c.nominal_pct,
                                close_pct=c.close_pct))
                summary = summaries[vi]
                summary["fails"] += c.genfail
                summary["attempts"] += c.attempts
                if c.genfail:
                    summary["fail_points"].append(
                        (cfg.unorm, c.genfail, c.attempts))
                remaining[vi] -= 1
                if remaining[vi] == 0:
                    print_summary(vi)
    finally:
        if pool is not None:
            pool.shutdown(cancel_futures=True)
    print(f"\nwrote {out}", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", "--samples", type=int, default=500)
    ap.add_argument("-o", "--out", default="sweep_results.csv")
    ap.add_argument("--series", default=SERIES_DEFAULT[0], choices=SERIES_CHOICES,
                    help="parameter that distinguishes the lines "
                         "(default runtime_optimism); runtime_optimism/Tcl/Tdeg "
                         "pin both range ends, *_min/*_max vary one")
    ap.add_argument("--values", nargs="*", type=float, default=None,
                    help="series values (default: 2 4 8 16 for runtime_optimism)")
    ap.add_argument("-j", "--jobs", type=int, default=default_jobs(),
                    help="worker processes (default: all available CPUs; 1 = serial)")
    ap.add_argument("--max-attempts", type=int, default=MAX_ATTEMPTS,
                    help="generation retry budget per taskset; raise it if the "
                         "failure report is non-zero (default: %(default)s)")
    ap.add_argument("--baseline-test", choices=BASELINE_TESTS,
                    default=DEFAULT_BASELINE_TEST,
                    help="global-EDF test for baselines A/B: density, rta, "
                         "or best = their union (default: %(default)s)")
    args = ap.parse_args()
    if args.jobs < 1:
        ap.error("--jobs must be at least 1")
    if args.max_attempts < 1:
        ap.error("--max-attempts must be at least 1")
    svals = args.values if args.values is not None else SERIES_DEFAULT[1]
    base = replace(FIXED, max_attempts=args.max_attempts,
                   baseline_test=args.baseline_test)
    run_sweep(base, args.series, svals, args.samples, args.out, args.jobs)


if __name__ == "__main__":
    main()
