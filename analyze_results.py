# numbers + analysis plots for the report, from the experiment CSVs
#   python analyze_results.py results\*.csv results\ecbs\*.csv results\icbs\*.csv
# saves suboptimality.png, ct_vs_root.png and summary.txt (everything printed also goes in summary.txt)
import argparse
import csv
import json
import math
from collections import defaultdict
from statistics import mean, median

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MAP_ORDER = ["random-32-32-20", "room-32-32-4", "maze-32-32-2",
             "warehouse-10-20-10-2-1", "Boston_0_256"]
MAP_COLORS = dict(zip(MAP_ORDER, ["tab:blue", "tab:orange", "tab:red", "tab:purple", "tab:green"]))
SOLVER_ORDER = ["cbs", "icbs", "ecbs_w1.01", "ecbs_w1.05", "ecbs_w1.1", "ecbs_w1.5",
                "prioritized", "joint_astar"]


def short(solver):
    # 'solvers.cbs:solve' -> 'cbs', 'solvers.ecbs:solve_w1_05' -> 'ecbs_w1.05'
    module, _, func = solver.partition(":")
    name = module.split(".")[-1]
    if func.startswith("solve_w"):
        name += "_w" + func[len("solve_w"):].replace("_", ".")
    return name


def spearman(xs, ys):
    # rank correlation, wrote it myself so I don't need scipy (ties get the average rank)
    def ranks(v):
        order = sorted(range(len(v)), key=lambda i: v[i])
        r = [0.0] * len(v)
        i = 0
        while i < len(v):
            j = i
            while j + 1 < len(v) and v[order[j + 1]] == v[order[i]]:
                j += 1
            for t in range(i, j + 1):
                r[order[t]] = (i + j) / 2 + 1
            i = j + 1
        return r
    rx, ry = ranks(xs), ranks(ys)
    mx, my = mean(rx), mean(ry)
    num = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    den = math.sqrt(sum((a - mx) ** 2 for a in rx) * sum((b - my) ** 2 for b in ry))
    return num / den if den else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--time-limit", type=float, default=60.0)
    args = ap.parse_args()

    # key = (map, scen, k, solver). if a run shows up twice the later file wins
    rows = {}
    for path in args.csv:
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                rows[(r["map"], r["scen"], int(r["k"]), short(r["solver"]))] = r
    maps = sorted({m for m, *_ in rows}, key=lambda m: MAP_ORDER.index(m) if m in MAP_ORDER else 99)
    n_scen = {m: len({s for mm, s, _, _ in rows if mm == m}) for m in maps}
    lines = []

    def say(text=""):
        print(text)
        lines.append(text)

    # ---------- 1. correctness: CBS should match joint A* exactly ----------
    say("== Correctness: CBS vs joint-space A* (both optimal) on instances both solved")
    for m in maps:
        same = diff = 0
        for (mm, s, k, solver), r in rows.items():
            if mm != m or solver != "joint_astar" or r["success"] != "1":
                continue
            c = rows.get((m, s, k, "cbs"))
            if c and c["success"] == "1":
                same += int(c["soc"]) == int(r["soc"])
                diff += int(c["soc"]) != int(r["soc"])
        if same + diff:
            say(f"  {m}: {same} of {same + diff} instances give identical optimal SOC")

    # ---------- 2. scalability ----------
    say("\n== Scalability (%d scenarios per map, %.0f s limit)" % (max(n_scen.values()), args.time_limit))
    all_solvers = sorted({sv for *_, sv in rows},
                         key=lambda v: SOLVER_ORDER.index(v) if v in SOLVER_ORDER else 99)
    for m in maps:
        say(f"  {m}")
        for solver in all_solvers:
            ks = sorted({k for mm, _, k, sv in rows if mm == m and sv == solver})
            if not ks:
                continue
            # a scenario that failed at some k isn't run for bigger k -> counts as failed there
            rate = {k: sum(1 for (mm, s, kk, sv), r in rows.items()
                           if mm == m and kk == k and sv == solver and r["success"] == "1") / n_scen[m]
                    for k in ks}
            all_solved = max([k for k in ks if rate[k] == 1.0], default=None)
            # 50% point = where the success curve crosses 0.5 (linear interpolation)
            half = None
            for a, b in zip(ks, ks[1:]):
                if rate[a] >= 0.5 > rate[b]:
                    half = a + (rate[a] - 0.5) / (rate[a] - rate[b]) * (b - a)
                    break
            best = max([k for k in ks if rate[k] > 0], default=None)
            half_txt = f"50% at k~{half:.0f}" if half else f"still >=50% at k={ks[-1]}" \
                if rate[ks[-1]] >= 0.5 else "50% between tested k values"
            say(f"    {solver:12s} 100% up to k={all_solved}, {half_txt}, largest solved k={best}")

    # ---------- 3. why prioritized planning fails ----------
    # fails way before the time limit = it got stuck (incomplete), not a timeout
    say("\n== Prioritized planning failures")
    for m in maps:
        fails = [r for (mm, _, _, sv), r in rows.items() if mm == m and sv == "prioritized" and r["success"] == "0"]
        quick = [r for r in fails if float(r["runtime_s"]) < 0.9 * args.time_limit]
        if fails:
            ks = sorted(int(r["k"]) for r in quick)
            say(f"  {m}: {len(fails)} failures, {len(quick)} of them incomplete (no solution found, "
                f"median {median(float(r['runtime_s']) for r in quick):.2f} s; smallest k={ks[0] if ks else '-'}), "
                f"{len(fails) - len(quick)} timeouts" if quick else
                f"  {m}: {len(fails)} failures, all timeouts")
        else:
            say(f"  {m}: no failures")

    # ---------- 4. how far from optimal is PP ----------
    say("\n== Prioritized SOC / CBS SOC (instances both solved)")
    ratio = defaultdict(lambda: defaultdict(list))
    for (m, s, k, sv), r in rows.items():
        if sv != "prioritized" or r["success"] != "1":
            continue
        c = rows.get((m, s, k, "cbs"))
        if c and c["success"] == "1":
            ratio[m][k].append(int(r["soc"]) / int(c["soc"]))
    fig, axes = plt.subplots(1, len(maps), figsize=(3.6 * len(maps), 3.2), squeeze=False)
    for ax, m in zip(axes[0], maps):
        ks = sorted(ratio[m])
        if not ks:
            continue
        allr = [x for k in ks for x in ratio[m][k]]
        opt = sum(1 for x in allr if x == 1.0)
        say(f"  {m}: mean {mean(allr):.4f}, max {max(allr):.3f}, "
            f"prioritized optimal on {opt} of {len(allr)} ({100 * opt / len(allr):.0f}%)")
        ax.plot(ks, [mean(ratio[m][k]) for k in ks], marker="o", markersize=3,
                color=MAP_COLORS.get(m), label="mean")
        ax.fill_between(ks, [min(ratio[m][k]) for k in ks], [max(ratio[m][k]) for k in ks],
                        color=MAP_COLORS.get(m), alpha=0.2, label="min-max")
        ax.axhline(1.0, color="black", linewidth=0.8, linestyle="--")
        ax.set_title(m, fontsize=10)
        ax.set_xlabel("number of agents k")
        ax.grid(alpha=0.3)
    axes[0][0].set_ylabel("SOC prioritized / SOC CBS")
    fig.tight_layout()
    fig.savefig("suboptimality.png", dpi=150)
    plt.close(fig)
    print("saved suboptimality.png")

    # ---------- 4b. ECBS: real gap vs CBS, and the certified bound cost/LB ----------
    ecbs_solvers = [v for v in all_solvers if v.startswith("ecbs")]
    if ecbs_solvers:
        say("\n== ECBS suboptimality")
        say("  vs CBS optimum (instances CBS also solved):  mean / max of SOC_ECBS / SOC_CBS")
        say("  certified bound (all ECBS solutions):        mean / max of SOC_ECBS / LB  (true ratio is at most this)")
        for m in maps:
            for solver in ecbs_solvers:
                vs_opt, vs_lb = [], []
                for (mm, s, k, sv), r in rows.items():
                    if mm != m or sv != solver or r["success"] != "1":
                        continue
                    st = json.loads(r["stats"] or "{}")
                    if st.get("lb"):
                        vs_lb.append(int(r["soc"]) / st["lb"])
                    c = rows.get((m, s, k, "cbs"))
                    if c and c["success"] == "1":
                        vs_opt.append(int(r["soc"]) / int(c["soc"]))
                if vs_lb:
                    opt_txt = f"{mean(vs_opt):.4f} / {max(vs_opt):.4f} over {len(vs_opt)}" if vs_opt else "-"
                    say(f"  {m:24s} {solver:12s} vs CBS {opt_txt};  vs LB {mean(vs_lb):.4f} / {max(vs_lb):.4f} over {len(vs_lb)}")

    # ---------- 4c. ICBS vs CBS ----------
    # ICBS has to give the same SOC as CBS (both optimal). also: how many more it solves,
    # node/time ratio at the biggest k where both solved >= 5 scenarios, and how many
    # of its splits were on cardinal conflicts
    if "icbs" in all_solvers:
        say("\n== ICBS vs CBS")
        for m in maps:
            same = diff = only_icbs = only_cbs = 0
            by_k = defaultdict(list)
            for (mm, s, k, sv), r in rows.items():
                if mm != m or sv != "icbs":
                    continue
                c = rows.get((m, s, k, "cbs"))
                if c is None:
                    continue
                ok_i, ok_c = r["success"] == "1", c["success"] == "1"
                only_icbs += ok_i and not ok_c
                only_cbs += ok_c and not ok_i
                if ok_i and ok_c:
                    same += int(r["soc"]) == int(c["soc"])
                    diff += int(r["soc"]) != int(c["soc"])
                    si, sc = json.loads(r["stats"]), json.loads(c["stats"])
                    by_k[k].append((sc["high_level_expanded"] / si["high_level_expanded"],
                                    float(c["runtime_s"]) / float(r["runtime_s"])))
            card = semi = non = 0
            for (mm, s, k, sv), r in rows.items():
                if mm == m and sv == "icbs":
                    st = json.loads(r["stats"] or "{}")
                    card += st.get("cardinal", 0)
                    semi += st.get("semi_cardinal", 0)
                    non += st.get("non_cardinal", 0)
            say(f"  {m}: same SOC on {same} of {same + diff} both solved; "
                f"solved only by ICBS {only_icbs}, only by CBS {only_cbs}")
            big = [k for k in sorted(by_k) if len(by_k[k]) >= 5]
            if big:
                k = big[-1]
                say(f"      at k={k} ({len(by_k[k])} runs): median CBS/ICBS nodes "
                    f"{median(a for a, _ in by_k[k]):.2f}, time {median(b for _, b in by_k[k]):.2f}")
            if card + semi + non:
                tot = card + semi + non
                say(f"      splits: cardinal {100 * card / tot:.0f}%, semi {100 * semi / tot:.0f}%, "
                    f"non-cardinal {100 * non / tot:.0f}%")

    # ---------- 5. CT size vs root conflicts ----------
    say("\n== CBS: constraint-tree nodes expanded vs conflicts in the root node")
    fig, ax = plt.subplots(figsize=(5.5, 4.2))
    for m in maps:
        pts = []
        for (mm, s, k, sv), r in rows.items():
            if mm != m or sv != "cbs":
                continue
            st = json.loads(r["stats"] or "{}")
            if "root_conflicts" in st and st.get("high_level_expanded"):
                pts.append((st["root_conflicts"], st["high_level_expanded"], r["success"] == "1"))
        ok = [p for p in pts if p[2]]
        bad = [p for p in pts if not p[2]]
        if ok:
            say(f"  {m}: Spearman rho = {spearman([p[0] for p in ok], [p[1] for p in ok]):.2f} "
                f"over {len(ok)} solved runs (all k pooled)")
            # same thing at a FIXED k, so it's not just "more robots = more of everything"
            by_k = defaultdict(list)
            for (mm, s, k, sv), r in rows.items():
                if mm == m and sv == "cbs" and r["success"] == "1":
                    st = json.loads(r["stats"] or "{}")
                    by_k[k].append((st["root_conflicts"], st["high_level_expanded"]))
            within = [f"k={k}: {spearman([a for a, _ in v], [b for _, b in v]):.2f}"
                      for k, v in sorted(by_k.items())
                      if len(v) >= 10 and len({a for a, _ in v}) > 1]
            if within:
                say("      at fixed k (>=10 solved runs): " + ", ".join(within))
        # +1 so zero conflicts still shows up on the log axis
        ax.scatter([p[0] + 1 for p in ok], [p[1] for p in ok], s=12, alpha=0.7,
                   color=MAP_COLORS.get(m), label=m)
        ax.scatter([p[0] + 1 for p in bad], [p[1] for p in bad], s=22, marker="x",
                   color=MAP_COLORS.get(m))
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("conflicts in the root node + 1")
    ax.set_ylabel("CT nodes expanded")
    ax.set_title("dots = solved, x = hit the time limit", fontsize=9)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig("ct_vs_root.png", dpi=150)
    plt.close(fig)
    print("saved ct_vs_root.png")

    with open("summary.txt", "w") as f:
        f.write("\n".join(lines) + "\n")
    print("saved summary.txt")


if __name__ == "__main__":
    main()