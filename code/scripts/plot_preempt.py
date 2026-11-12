#!/usr/bin/env python3
"""Plot a casestudy `<file>_preempt.json` run log from the Physics-Aware MC executor.

    python3 scripts/plot_preempt.py mc0_preempt.json            # -> mc0_preempt.timeline.png + .dist.png
    python3 scripts/plot_preempt.py mc0_preempt.json -o out/run # -> out/run.timeline.png + .dist.png
    python3 scripts/plot_preempt.py mc0_preempt.json --show     # also open an interactive window

Needs matplotlib (`pip install matplotlib`). The stdlib text report
(scripts/analyze_preempt.py) needs no third-party packages.

Two figures are produced:
  <prefix>.timeline.png  — four time-aligned panels sharing the 0..spin x-axis:
      1. global mode band (BLUE/GREEN/ORANGE/RED) + physics-event markers
      2. per-task execution Gantt + watchdog-timeout ticks
      3. CPU time per job vs time, with C_LO / C_HI lines, red = tripped watchdog
      4. effective release interval per job (period adaptation: scaling / bg / penalty)
  <prefix>.dist.png      — per-task ECDF of CPU time vs C_LO / C_HI

Budgets are charged on CPU time, so everything budget-related uses `cpu_time_us`,
never the wall `duration_us` (which includes preemption and overstates execution).
"""
import argparse
import collections
import json
import os
import sys

MODE_NAMES = {0: "BLUE", 1: "GREEN", 2: "ORANGE", 3: "RED"}
MODE_COLORS = {0: "#2563eb", 1: "#16a34a", 2: "#f59e0b", 3: "#dc2626"}
# fixed categorical order for the (up to 4) real tasks
TASK_PALETTE = ["#2563eb", "#0ea5e9", "#e11d48", "#f59e0b"]


def kind(e):
    return e.get("operation") or e.get("type") or "?"


def resolve_logfile(path):
    # accept the path as given, or find it under analysis/ (the usual output dir)
    if os.path.exists(path):
        return path
    alt = os.path.join("analysis", os.path.basename(path))
    if os.path.exists(alt):
        return alt
    return path  # fall through so load() raises a clear FileNotFoundError


def load(path):
    with open(path) as f:
        data = json.load(f)
    recs = [(r["entry"], r["time"]) for r in data if isinstance(r.get("entry"), dict)]
    recs.sort(key=lambda rt: rt[1])
    if not recs:
        raise SystemExit("no records in log")
    return recs


def parse(recs):
    bk = collections.defaultdict(list)
    for e, t in recs:
        bk[kind(e)].append((e, t))
    ss = next((t for e, t in recs if kind(e) == "spin_start"), recs[0][1])
    se = next((t for e, t in recs if kind(e) == "spin_end"), recs[-1][1])
    ms = lambda t: (t - ss) / 1000.0

    tasks = collections.OrderedDict()
    for e, _ in bk["register_task"]:
        tasks[e["name"]] = dict(crit=e["crit"], T=e["period_us"] / 1000,
                                c_lo=e["c_lo_us"] / 1000, c_hi=e["c_hi_us"] / 1000)

    # global mode timeline (assume BLUE at spin start)
    tl = [(0.0, 0)]
    for e, t in bk["starting_mode_switch"]:
        if e["mode"] != tl[-1][1]:
            tl.append((ms(t), e["mode"]))
    modes = []
    for i, (t, m) in enumerate(tl):
        end = tl[i + 1][0] if i + 1 < len(tl) else ms(se)
        modes.append((t, end, m))

    # pair exec_start/exec_end by (desc, run_count) -> job intervals + cpu time
    starts = {}
    jobs = collections.defaultdict(list)
    for e, t in recs:
        k = kind(e)
        if k == "exec_start":
            starts[(e["desc"], e["run_count"])] = t
        elif k == "exec_end":
            st = starts.get((e["desc"], e["run_count"]))
            if st is not None:
                jobs[e["desc"]].append(dict(s=ms(st), e=ms(t),
                                            cpu=e.get("cpu_time_us", 0) / 1000))

    wd = collections.defaultdict(list)
    for e, t in bk["watchdog_timeout"]:
        wd[e["desc"]].append(ms(t))

    # tag jobs that a watchdog fired during (its budget-timer tripped mid-job)
    for desc, jl in jobs.items():
        wl = wd.get(desc, [])
        for j in jl:
            j["tripped"] = any(j["s"] <= w <= j["e"] for w in wl)

    phys = [(ms(t), e["close"]) for e, t in bk["physics_event"]]
    return dict(dur=ms(se), tasks=tasks, modes=modes, jobs=jobs, wd=wd, phys=phys)


def task_order(a):
    # real registered tasks only, in registration order (skip ROS internals)
    return [n for n in a["tasks"] if n in a["jobs"]]


def fig_timeline(a, path):
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 15, "axes.labelsize": 17,
                         "xtick.labelsize": 13, "ytick.labelsize": 13})
    names = task_order(a)
    colors = {n: TASK_PALETTE[i % len(TASK_PALETTE)] for i, n in enumerate(names)}
    fig, (ax0, ax1, ax2) = plt.subplots(
        3, 1, figsize=(12, 8), sharex=True,
        gridspec_kw=dict(height_ratios=[0.6, len(names) * 0.5, 2], hspace=0.28))

    # 1) mode band
    for s, e, m in a["modes"]:
        ax0.axvspan(s, e, color=MODE_COLORS[m], alpha=0.85, lw=0)
    for t, close in a["phys"]:
        for ax in (ax0, ax1, ax2):
            ax.axvline(t, color="#111827", ls=(0, (2, 2)), lw=1, alpha=0.6)
    ax0.set_yticks([])
    ax0.set_ylabel("mode", rotation=0, ha="right", va="center")
    handles = [plt.Rectangle((0, 0), 1, 1, color=MODE_COLORS[m]) for m in sorted(MODE_NAMES)]
    ax0.legend(handles, [MODE_NAMES[m] for m in sorted(MODE_NAMES)],
               ncol=4, loc="lower center", bbox_to_anchor=(0.5, 1.02),
               frameon=False, fontsize=13, handlelength=1.2)

    # 2) per-task execution Gantt + watchdog ticks
    for row, n in enumerate(names):
        bars = [(j["s"], j["e"] - j["s"]) for j in a["jobs"][n]]
        ax1.broken_barh(bars, (row - 0.4, 0.8), facecolors=colors[n], edgecolor="none")
        for w in a["wd"].get(n, []):
            ax1.plot(w, row, marker="|", color="#111827", ms=10, mew=1.4)
    ax1.set_yticks(range(len(names)))
    ax1.set_yticklabels([f"{n} ({'HI' if a['tasks'][n]['crit'] else 'LO'})" for n in names],
                        fontsize=13)
    ax1.set_ylim(-0.6, len(names) - 0.4)
    ax1.invert_yaxis()
    ax1.set_ylabel("execution")
    ax1.plot([], [], marker="|", color="#111827", ms=10, mew=1.4, ls="none",
             label="watchdog timeout")
    ax1.legend(loc="upper right", fontsize=12, frameon=True, framealpha=0.95,
               edgecolor="#9ca3af", handletextpad=0.3, borderpad=0.5)

    # 3) cpu time per job vs time, with C_LO/C_HI, red if tripped
    for n in names:
        jl = a["jobs"][n]
        xs = [(j["s"] + j["e"]) / 2 for j in jl]
        ys = [j["cpu"] for j in jl]
        cs = ["#dc2626" if j.get("tripped") else colors[n] for j in jl]
        ax2.scatter(xs, ys, c=cs, s=14, edgecolor="white", linewidth=0.4, zorder=3)
    clo = sorted({t["c_lo"] for t in a["tasks"].values()})
    chi = sorted({t["c_hi"] for t in a["tasks"].values()})
    for v in clo:
        ax2.axhline(v, color="#6b7280", ls="--", lw=1)
    for v in chi:
        ax2.axhline(v, color="#374151", ls="-", lw=1)
    ax2.set_ylabel("CPU time / job (ms)")

    # explicit key: one dot per task, the tripped-watchdog dot, and both budgets
    import matplotlib.lines as mlines
    def dot(color, label):
        return mlines.Line2D([], [], marker="o", ls="none", ms=6, color=color,
                             markeredgecolor="white", markeredgewidth=0.4, label=label)
    handles = [dot(colors[n], f"{n} ({'HI' if a['tasks'][n]['crit'] else 'LO'})") for n in names]
    handles.append(dot("#dc2626", "tripped watchdog"))
    handles.append(mlines.Line2D([], [], color="#6b7280", ls="--", lw=1,
                                 label="C_LO " + "/".join(f"{v:.0f}" for v in clo)))
    handles.append(mlines.Line2D([], [], color="#374151", ls="-", lw=1,
                                 label="C_HI " + "/".join(f"{v:.0f}" for v in chi)))
    ax2.legend(handles=handles, loc="lower right", ncol=2, fontsize=11,
               frameon=True, framealpha=0.9, edgecolor="#d1d5db",
               handletextpad=0.4, columnspacing=1.0, title="CPU time per job",
               title_fontsize=12)

    ax2.set_xlabel("time since spin start (ms)")
    ax2.set_xlim(0, a["dur"])

    fig.suptitle("Physics-Aware MC executor — run timeline", fontsize=18, y=0.995)
    fig.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def fig_dist(a, path):
    import matplotlib.pyplot as plt
    names = task_order(a)
    colors = {n: TASK_PALETTE[i % len(TASK_PALETTE)] for i, n in enumerate(names)}
    fig, ax = plt.subplots(figsize=(8, 5))
    for n in names:
        v = sorted(j["cpu"] for j in a["jobs"][n])
        if not v:
            continue
        y = [100 * (i + 1) / len(v) for i in range(len(v))]
        ax.step(v, y, where="post", color=colors[n], lw=1.8,
                label=f"{n} ({'HI' if a['tasks'][n]['crit'] else 'LO'})")
    for v in {t["c_lo"] for t in a["tasks"].values()}:
        ax.axvline(v, color="#6b7280", ls="--", lw=1)
        ax.text(v, 101, "C_LO", ha="center", fontsize=7, color="#6b7280")
    for v in {t["c_hi"] for t in a["tasks"].values()}:
        ax.axvline(v, color="#374151", ls="-", lw=1)
        ax.text(v, 101, "C_HI", ha="center", fontsize=7, color="#374151")
    import matplotlib.ticker as mtick
    ax.set_xlabel("CPU time per job (ms)")
    ax.set_ylabel("% of jobs that finished at or below this CPU time")
    ax.yaxis.set_major_formatter(mtick.PercentFormatter(decimals=0))
    ax.set_ylim(0, 105)
    ax.legend(loc="lower right", fontsize=8, frameon=False)
    ax.set_title("Per-task CPU-time distribution", fontsize=12)
    fig.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def _paper_style():
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "dejavuserif",
                         "font.size": 8, "axes.labelsize": 8,
                         "xtick.labelsize": 7, "ytick.labelsize": 7,
                         "legend.fontsize": 7, "axes.linewidth": 0.6,
                         "xtick.major.width": 0.6, "ytick.major.width": 0.6})


# paper figures: modes keep the four colours; tasks are neutral so the two
# never collide. HI tasks dark, LO tasks light.
HI_SHADE, LO_SHADE = "#374151", "#9ca3af"
MODE_LETTER = {0: "B", 1: "G", 2: "O", 3: "R"}


def task_labels(a, names):
    # tau_1.. in registration order, HI first numbering as registered
    return {n: rf"$\tau_{{{i + 1}}}$ ({'HI' if a['tasks'][n]['crit'] else 'LO'})"
            for i, n in enumerate(names)}


def fig_paper_timeline(a, path, window=None, width=3.5):
    """Single-column timeline for the paper: mode strip + execution Gantt.

    window=(t0_ms, t1_ms) crops to a stretch of the run; times are shown in s.
    """
    import matplotlib.pyplot as plt
    import matplotlib.lines as mlines
    import matplotlib.patches as mpatches
    _paper_style()
    names = task_order(a)
    labels = task_labels(a, names)
    t0, t1 = window if window else (0.0, a["dur"])
    s = lambda t: t / 1000.0  # ms -> s

    fig, (ax0, ax1) = plt.subplots(
        2, 1, figsize=(width, 0.55 + 0.32 * len(names) + 0.5), sharex=True,
        gridspec_kw=dict(height_ratios=[0.55, 0.32 * len(names)], hspace=0.08))

    # 1) mode strip, colour + letter so it survives greyscale / colour-blindness
    for ms0, ms1, m in a["modes"]:
        lo, hi = max(ms0, t0), min(ms1, t1)
        if hi <= lo:
            continue
        ax0.axvspan(s(lo), s(hi), color=MODE_COLORS[m], alpha=0.85, lw=0)
        if (hi - lo) / (t1 - t0) > 0.035:  # only label bands wide enough
            ax0.text(s((lo + hi) / 2), 0.5, MODE_LETTER[m], ha="center", va="center",
                     color="white", fontsize=7, fontweight="bold",
                     transform=ax0.get_xaxis_transform())
    ax0.set_yticks([])
    ax0.set_ylabel("mode", rotation=0, ha="right", va="center")

    # physics events: up = raised, down = cleared, on the mode strip; a faint
    # guide line through the Gantt
    for t, close in a["phys"]:
        if not t0 <= t <= t1:
            continue
        ax0.plot(s(t), 1.0, marker="^" if close else "v", color="#111827", ms=4,
                 transform=ax0.get_xaxis_transform(), clip_on=False, zorder=5)
        ax1.axvline(s(t), color="#111827", ls=(0, (2, 2)), lw=0.6, alpha=0.5)

    # 2) execution Gantt; HI overruns and LO drops get different markers
    for row, n in enumerate(names):
        hi = a["tasks"][n]["crit"]
        bars = [(s(j["s"]), s(j["e"] - j["s"])) for j in a["jobs"][n]
                if j["e"] >= t0 and j["s"] <= t1]
        ax1.broken_barh(bars, (row - 0.35, 0.7),
                        facecolors=HI_SHADE if hi else LO_SHADE, edgecolor="none")
        for w in a["wd"].get(n, []):
            if t0 <= w <= t1:
                ax1.plot(s(w), row, marker="|" if hi else "x", color="#dc2626" if hi else "#111827",
                         ms=6 if hi else 4, mew=1.0, zorder=4)
    ax1.set_yticks(range(len(names)))
    ax1.set_yticklabels([labels[n] for n in names])
    ax1.set_ylim(-0.6, len(names) - 0.4)
    ax1.invert_yaxis()
    ax1.set_xlim(s(t0), s(t1))
    ax1.set_xlabel("time (s)")

    # one legend above everything: modes, then event / overrun markers
    handles = [mpatches.Patch(color=MODE_COLORS[m], label=f"{MODE_LETTER[m]} = {MODE_NAMES[m].title()}")
               for m in sorted(MODE_NAMES)]
    handles += [
        mlines.Line2D([], [], marker="^", ls="none", color="#111827", ms=4, label="event raised"),
        mlines.Line2D([], [], marker="v", ls="none", color="#111827", ms=4, label="event cleared"),
        mlines.Line2D([], [], marker="|", ls="none", color="#dc2626", ms=6, mew=1.0, label="HI overrun"),
        mlines.Line2D([], [], marker="x", ls="none", color="#111827", ms=4, mew=1.0, label="LO job dropped"),
    ]
    ax0.legend(handles=handles, ncol=4, loc="lower center", bbox_to_anchor=(0.5, 1.15),
               frameon=False, handlelength=1.0, handletextpad=0.4, columnspacing=0.8)

    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def fig_paper_dist(a, path, width=3.5):
    """Single-column ECDF of per-job CPU time against C_LO / C_HI."""
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mtick
    _paper_style()
    names = task_order(a)
    labels = task_labels(a, names)
    styles = ["-", "--", "-", "--"]
    fig, ax = plt.subplots(figsize=(width, 1.8))
    for i, n in enumerate(names):
        v = sorted(j["cpu"] for j in a["jobs"][n])
        if not v:
            continue
        y = [100 * (k + 1) / len(v) for k in range(len(v))]
        hi = a["tasks"][n]["crit"]
        ax.step(v, y, where="post", lw=1.0, ls=styles[i % 4],
                color=HI_SHADE if hi else LO_SHADE, label=labels[n])
    for v in {t["c_lo"] for t in a["tasks"].values()}:
        ax.axvline(v, color="#6b7280", ls=":", lw=0.8)
        ax.text(v, 103, r"$C^{LO}$", ha="center", va="bottom", fontsize=7)
    for v in {t["c_hi"] for t in a["tasks"].values()}:
        ax.axvline(v, color="#111827", ls="-", lw=0.8)
        ax.text(v, 103, r"$C^{HI}$", ha="center", va="bottom", fontsize=7)
    ax.set_xlabel("CPU time per job (ms)")
    ax.set_ylabel("jobs (%)")
    ax.yaxis.set_major_formatter(mtick.PercentFormatter(decimals=0))
    ax.set_ylim(0, 102)
    ax.legend(loc="upper left", frameon=False, handlelength=1.8)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logfile")
    ap.add_argument("-o", "--out", help="output path prefix (default: alongside logfile)")
    ap.add_argument("--show", action="store_true", help="also open an interactive window")
    ap.add_argument("--paper", action="store_true",
                    help="also write single-column PDF figures for the paper")
    ap.add_argument("--window", nargs=2, type=float, metavar=("T0_MS", "T1_MS"),
                    help="crop the paper timeline to [T0, T1] ms since spin start")
    ap.add_argument("--width", type=float, default=3.5,
                    help="paper figure width in inches (3.5 = one IEEE column, 7.16 = two)")
    args = ap.parse_args()

    logfile = resolve_logfile(args.logfile)
    a = parse(load(logfile))
    prefix = args.out or os.path.splitext(logfile)[0]
    outdir = os.path.dirname(prefix)
    if outdir:
        os.makedirs(outdir, exist_ok=True)

    tl, dist = prefix + ".timeline.png", prefix + ".dist.png"
    fig_timeline(a, tl)
    fig_dist(a, dist)
    print(f"wrote {tl}\nwrote {dist}")
    if args.paper:
        ptl, pdist = prefix + ".paper_timeline.pdf", prefix + ".paper_dist.pdf"
        fig_paper_timeline(a, ptl, window=args.window, width=args.width)
        fig_paper_dist(a, pdist, width=args.width)
        print(f"wrote {ptl}\nwrote {pdist}")
    if args.show:
        import matplotlib.pyplot as plt
        for p in (tl, dist):
            img = plt.imread(p)
            plt.figure(figsize=(11, 8)); plt.imshow(img); plt.axis("off")
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())