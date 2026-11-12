#!/usr/bin/env python3
"""MC schedulability curve from a sweep.py CSV (cf. Fig. 7 of the cited work).

One line per series value (default runtime optimism). Solid = schedulable with our scheme
(fpEDF + EDF-VD, i.e. part1 + x). Two reference curves per series:
  dotted   baseline A (nominal): pessimistic WCETs at baseline periods T,
           global-EDF test (density, BCL-RTA or their union).
  dash-dot baseline B (close): physics-informed tasks forced to their close
           periods Tcl all the time, same test.
The x-axis is the normalized utilization of baseline A.

    python3 plot_sweep.py                 # sweep_results.csv -> sweep.png/.pdf
    python3 plot_sweep.py results.csv -o fig
"""
import argparse
import collections
import csv
import os

MARKERS = ["o", "D", "^", "*", "s", "v", "P"]
COLORS = ["#e63946", "#2a9d8f", "#3a86ff", "#111111", "#f4a261", "#8338ec", "#606c38"]
# Compact legend labels; the sweep field names are verbose.
SERIES_LABELS = {
    "runtime_optimism": "opt",
    "prop_hi": "p_HI",
    "prop_phys": "p_phys",
    "Tcl": "Tcl/T",
    "Tdeg": "Tdeg/T",
    "ntasks": "n",
}
# Neither baseline can pass past normalized utilization 1: both have total
# utilization >= unorm * m, which no sound global-EDF test can certify for
# U > m (this is independent of the density/RTA choice).
BASELINE_U_BOUND = 1.0


def _clip_baseline(xs, ys, bound=BASELINE_U_BOUND):
    """Pin the baseline to zero for x > bound, stepping down at bound.

    Sampled grid points straddle the u = 1 boundary, so interpolating between
    them would draw a slope implying baseline acceptances above 1.
    """
    if not xs or xs[-1] <= bound:
        return xs, ys
    keep = [j for j, x in enumerate(xs) if x <= bound]
    if not keep:
        return [bound, xs[-1]], [0.0, 0.0]
    i = keep[-1]
    return (list(xs[:i + 1]) + [bound, bound, xs[-1]],
            list(ys[:i + 1]) + [ys[i], 0.0, 0.0])


def load(path):
    series = collections.defaultdict(list)
    meta = {"series": "runtime_optimism", "m": "?", "ms": set(),
            "baseline_test": None}
    with open(path) as f:
        reader = csv.DictReader(f)
        need = {"series", "series_value", "unorm", "sched_pct", "part1_pct", "m",
                "nominal_pct", "close_pct"}
        missing = need - set(reader.fieldnames or [])
        if missing:
            raise SystemExit(
                f"{path} is missing columns {sorted(missing)} (has {reader.fieldnames}).\n"
                f"It looks like an old-format CSV -- regenerate it with:\n"
                f"    python3 sweep.py -o {path}")
        for r in reader:
            meta["series"], meta["m"] = r["series"], r["m"]
            meta["ms"].add(r["m"])
            meta["baseline_test"] = r.get("baseline_test") or None
            series[float(r["series_value"])].append(
                (float(r["unorm"]), float(r["sched_pct"]) / 100.0,
                 float(r["part1_pct"]) / 100.0,
                 float(r["nominal_pct"]) / 100.0,
                 float(r["close_pct"]) / 100.0))
    for k in series:
        series[k].sort()
    return series, meta


def _same_curve(curves):
    """True when every curve has identical y values (a shared reference)."""
    if not curves:
        return True
    ref = curves[0]
    return all(len(c) == len(ref) and all(abs(a - b) < 1e-9 for a, b in zip(c, ref))
               for c in curves[1:])


def plot_csv(csv_path: str, out_prefix: str) -> None:
    """Plot one sweep CSV to <out_prefix>.png and .pdf."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 30, "axes.labelsize": 30})

    series, meta = load(csv_path)
    if not series:
        raise SystemExit(f"no rows in {csv_path}")

    # If m is constant, show it once as the legend title instead of repeating
    # it in every entry. When m is the swept series, each line names its own m.
    fixed_m = next(iter(meta["ms"])) if len(meta["ms"]) == 1 else None
    series_name = meta["series"]
    series_label = SERIES_LABELS.get(series_name, series_name)
    values = sorted(series)

    # A reference curve that is identical for every series is drawn once, in a
    # neutral colour, instead of being overplotted once per series colour.
    def baseline(column):
        out = {}
        for sv in values:
            pts = series[sv]
            out[sv] = _clip_baseline([p[0] for p in pts], [p[column] for p in pts])
        return out

    nominal, close = baseline(3), baseline(4)
    nominal_shared = _same_curve([nominal[sv][1] for sv in values])
    close_shared = _same_curve([close[sv][1] for sv in values])
    neutral = "#444444"
    test_suffix = (f" ({meta['baseline_test']})"
                   if meta.get("baseline_test") else "")
    normal_label = f"Normal baseline{test_suffix}"
    close_label = f"Close baseline{test_suffix}"

    fig, ax = plt.subplots(figsize=(7.5, 5.2))
    xmin = xmax = None
    for i, sv in enumerate(values):
        pts = series[sv]
        xs = [p[0] for p in pts]
        sched = [p[1] for p in pts]
        col, mk = COLORS[i % len(COLORS)], MARKERS[i % len(MARKERS)]
        if series_name == "m":
            label = f"m={sv:g}"
        elif fixed_m is not None:
            label = f"{series_label}={sv:g}"
        else:
            label = f"m={meta['m']}, {series_label}={sv:g}"
        ax.plot(xs, sched, color=col, marker=mk, ms=6, lw=2.0, markevery=3,
                label=label)
        if not nominal_shared or i == 0:
            bx, by = nominal[sv]
            ax.plot(bx, by, color=neutral if nominal_shared else col,
                    ls=":", lw=1.5 if nominal_shared else 1.3, alpha=0.9,
                    label=normal_label if i == 0 else None)
        if not close_shared or i == 0:
            bx, by = close[sv]
            ax.plot(bx, by, color=neutral if close_shared else col,
                    ls="-.", lw=1.5 if close_shared else 1.3, alpha=0.9,
                    label=close_label if i == 0 else None)
        xmin = xs[0] if xmin is None else min(xmin, xs[0])
        xmax = xs[-1] if xmax is None else max(xmax, xs[-1])

    ax.set_xlabel("Normalized utilization")
    ax.set_ylabel("Sched Ratio")
    ax.set_ylim(-0.02, 1.02)
    ax.set_xlim(xmin, xmax)
    ax.grid(alpha=0.3)
    plt.setp(ax.spines.values(), alpha=0.5)
    # legend_title = (f"m = {fixed_m}"
    #                 if fixed_m is not None and series_name != "m" else None)
    handles, labels = ax.get_legend_handles_labels()
    for baseline in (normal_label, close_label):
        if baseline in labels:
            i = labels.index(baseline)
            handles.append(handles.pop(i))
            labels.append(labels.pop(i))
    ax.legend(handles, labels, loc="upper right", frameon=True, fontsize=18,
              title=None, title_fontsize=18, facecolor="none", edgecolor="0.5")

    fig.tight_layout()
    outdir = os.path.dirname(out_prefix)
    if outdir:
        os.makedirs(outdir, exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(f"{out_prefix}.{ext}", dpi=200, bbox_inches="tight")
        print(f"wrote {out_prefix}.{ext}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", default="sweep_results.csv")
    ap.add_argument("-o", "--out", default="sweep", help="output prefix (.png + .pdf)")
    args = ap.parse_args()
    plot_csv(args.csv, args.out)


if __name__ == "__main__":
    main()
