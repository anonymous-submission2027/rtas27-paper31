#!/usr/bin/env python3
"""Run the standard sweep suite from notes.md.

Each experiment uses the notes' default ranges:
  runtime optimism (C_HI/C_LO): 1.5 .. 4.0
  T_close/T:                    0.05 .. 0.5
  T_deg/T:                      2.0 .. 8.0

Outputs, under results/ by default:
  results/varied_prop_hi/sweep.{csv,png,pdf}
  results/varied_prop_phys/sweep.{csv,png,pdf}
  results/varied_runtime_optimism/sweep.{csv,png,pdf}
  results/varied_m/sweep.{csv,png,pdf}

Every plot also contains baseline A (nominal, dotted) and baseline B (close,
dash-dot).

    python3 run_sweeps.py
    python3 run_sweeps.py -n 1000 -j 8
    python3 run_sweeps.py --only varied_m
    python3 run_sweeps.py --no-plot        # CSVs only
"""
import argparse
from dataclasses import replace
from pathlib import Path

from plot_sweep import plot_csv
from generate_tasks import MAX_ATTEMPTS
from schedtests import BASELINE_TESTS, DEFAULT_BASELINE_TEST
from sweep import SweepConfig, default_jobs, run_sweep

# notes.md "default settings"; SweepConfig already defaults to these, but keep
# them explicit so the runners stay tied to the documented experiments.
DEFAULT_RANGES = {
    "runtime_optimism_min": 1.5,
    "runtime_optimism_max": 4.0,
    "Tcl_min": 0.1,
    "Tcl_max": 0.5,
    "Tdeg_min": 2.0,
    "Tdeg_max": 8.0,
}

# name -> (series knob, series values)
EXPERIMENTS = {
    "varied_prop_hi": ("prop_hi", [0.2, 0.5, 0.8]),
    "varied_prop_phys": ("prop_phys", [0.2, 0.5, 0.8]),
    "varied_runtime_optimism": ("runtime_optimism", [1.5, 2.0, 4.0]),
    "varied_m": ("m", [1, 2, 4]),
}


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", "--samples", type=int, default=500)
    ap.add_argument("-j", "--jobs", type=int, default=default_jobs(),
                    help="worker processes (default: all available CPUs; 1 = serial)")
    ap.add_argument("-o", "--out", default="results", help="output root directory")
    ap.add_argument("--max-attempts", type=int, default=MAX_ATTEMPTS,
                    help="generation retry budget per taskset; raise it if the "
                         "failure report is non-zero (default: %(default)s)")
    ap.add_argument("--only", nargs="*", choices=list(EXPERIMENTS), default=None,
                    help="run only these experiments")
    ap.add_argument("--baseline-test", choices=BASELINE_TESTS,
                    default=DEFAULT_BASELINE_TEST,
                    help="global-EDF test for baselines A/B: density, rta, "
                         "or best = their union (default: %(default)s)")
    ap.add_argument("--no-plot", action="store_true", help="write CSVs only")
    args = ap.parse_args()
    if args.jobs < 1:
        ap.error("--jobs must be at least 1")
    if args.max_attempts < 1:
        ap.error("--max-attempts must be at least 1")

    base = replace(SweepConfig(), **DEFAULT_RANGES,
                   max_attempts=args.max_attempts,
                   baseline_test=args.baseline_test)
    out_root = Path(args.out)
    selected = list(EXPERIMENTS) if args.only is None else args.only

    for name in selected:
        series, values = EXPERIMENTS[name]
        exp_dir = out_root / name
        exp_dir.mkdir(parents=True, exist_ok=True)
        csv_path = exp_dir / "sweep.csv"
        print(f"=== {name}: {series} = {values} ===", flush=True)
        run_sweep(base, series, values, args.samples, str(csv_path), args.jobs)
        if not args.no_plot:
            plot_csv(str(csv_path), str(exp_dir / "sweep"))

    print("\nOutputs:")
    for name in selected:
        print(f"  {out_root / name}/sweep.csv" +
              ("" if args.no_plot else " (+ .png/.pdf)"))


if __name__ == "__main__":
    main()
