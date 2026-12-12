# plots from the experiment CSVs, one panel per map, one line per solver
#   python plot_results.py results\*.csv results\ecbs\*.csv results\icbs\*.csv
# saves success_rate.png, runtime.png (solved runs only, log scale), ct_nodes.png (CBS family only)
import argparse
import csv
import json
from collections import defaultdict
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# fixed color + label per solver so every panel matches the legend
# (had a bug before where colors got swapped between panels)
STYLE = {
    "cbs": ("#1f77b4", "CBS"),                     # blue
    "icbs": ("#e377c2", "ICBS"),                   # pink
    "prioritized": ("#ff7f0e", "Prioritized"),     # orange
    "joint_astar": ("#2ca02c", "Joint-space A*"),  # green
    "ecbs_w1.01": ("#d62728", "ECBS w=1.01"),      # red
    "ecbs_w1.05": ("#9467bd", "ECBS w=1.05"),      # purple
    "ecbs_w1.1": ("#8c564b", "ECBS w=1.1"),        # brown
    "ecbs_w1.5": ("#17becf", "ECBS w=1.5"),        # cyan
}
MARKERS = {"cbs": "o", "icbs": "P", "prioritized": "o", "joint_astar": "o",
           "ecbs_w1.01": "s", "ecbs_w1.05": "^", "ecbs_w1.1": "D", "ecbs_w1.5": "v"}
MAP_ORDER = ["random-32-32-20", "room-32-32-4", "maze-32-32-2",
             "warehouse-10-20-10-2-1", "Boston_0_256"]


def short(solver):
    # 'solvers.cbs:solve' -> 'cbs', 'solvers.ecbs:solve_w1_05' -> 'ecbs_w1.05'
    module, _, func = solver.partition(":")
    name = module.split(".")[-1]
    if func.startswith("solve_w"):
        name += "_w" + func[len("solve_w"):].replace("_", ".")
    return name


def style(solver):
    name = short(solver)
    return STYLE.get(name, (None, name))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="*", default=["results.csv"], help="one or more result CSVs")
    ap.add_argument("--prefix", default="", help="prefix for the output file names")
    args = ap.parse_args()

    # merge all files, if the same (map, scen, k, solver) is in two files keep the last one
    merged = {}
    for path in args.csv:
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                merged[(r["map"], r["scen"], r["k"], r["solver"])] = r
    rows = list(merged.values())

    maps = sorted({r["map"] for r in rows},
                  key=lambda m: (MAP_ORDER.index(m) if m in MAP_ORDER else 99, m))
    solvers = sorted({r["solver"] for r in rows}, key=lambda s: list(STYLE).index(short(s))
                     if short(s) in STYLE else 99)

    scens = defaultdict(set)                         # (map, solver) -> scenario ids
    tried = defaultdict(set)                         # (map, solver) -> k values that were run
    solved = defaultdict(lambda: defaultdict(int))   # (map, solver) -> k -> # solved
    runtimes = defaultdict(lambda: defaultdict(list))
    ct = defaultdict(lambda: defaultdict(list))
    for r in rows:
        key, k = (r["map"], r["solver"]), int(r["k"])
        scens[key].add(r["scen"])
        tried[key].add(k)
        if r["success"] == "1":
            solved[key][k] += 1
            runtimes[key][k].append(float(r["runtime_s"]))
            st = json.loads(r["stats"] or "{}")
            if "high_level_expanded" in st:
                ct[key][k].append(st["high_level_expanded"])

    def figure(name, ylabel, values, log=False, only_ct=False, ylim=None):
        fig, axes = plt.subplots(1, len(maps), figsize=(3.6 * len(maps), 3.4), squeeze=False)
        handles = {}
        for ax, m in zip(axes[0], maps):
            for s in solvers:
                key = (m, s)
                if key not in scens or (only_ct and not ct[key]):
                    continue
                xs, ys = values(key)
                if xs:
                    color, label = style(s)
                    (line,) = ax.plot(xs, ys, marker=MARKERS.get(short(s), "o"), markersize=4,
                                      color=color, label=label)
                    handles[label] = line
            ax.set_title(m, fontsize=10)
            ax.set_xlabel("number of agents k")
            if ylim:
                ax.set_ylim(*ylim)
            if log:
                ax.set_yscale("log")
            ax.grid(alpha=0.3)
        axes[0][0].set_ylabel(ylabel)
        if handles:
            fig.legend(handles.values(), handles.keys(), loc="lower center",
                       ncol=min(len(handles), 2 * len(maps)), frameon=False, fontsize=9)
        fig.tight_layout(rect=(0, 0.08 if len(handles) <= 2 * len(maps) else 0.16, 1, 1))
        out = f"{args.prefix}{name}.png"
        fig.savefig(out, dpi=150)
        plt.close(fig)
        print(f"saved {out}")

    # a scenario that failed at some k wasn't run for bigger k, so it counts as failed there
    # -> success rate = solved / all scenarios
    def success(key):
        ks = sorted(tried[key])
        return ks, [solved[key][k] / len(scens[key]) for k in ks]

    # mean over solved runs only (no fake zeros for k where nothing was solved)
    def avg(table):
        def f(key):
            ks = [k for k in sorted(tried[key]) if table[key][k]]
            return ks, [mean(table[key][k]) for k in ks]
        return f

    figure("success_rate", "success rate", success, ylim=(-0.05, 1.05))
    figure("runtime", "mean runtime of solved runs (s)", avg(runtimes), log=True)
    figure("ct_nodes", "mean CT nodes expanded", avg(ct), log=True, only_ct=True)


if __name__ == "__main__":
    main()