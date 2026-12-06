#!/usr/bin/env python3
"""Recompute every timing result from a raw Wokwi Serial Monitor log.

Usage:  python3 tools/parse_log.py logs/run1.log [--out results] [--figs]

It does not trust the board's own SUM_ lines: it recomputes start delay, response
time and deadline outcome for every job and message from the raw JOB/MSG lines,
then checks that the two agree.
"""
import argparse
import csv
import json
import os
import re
from collections import defaultdict

JOB_FIELDS = ["phase", "task", "id", "kind", "release", "start", "finish", "deadline", "sd", "resp", "met"]
MSG_FIELDS = ["phase", "id", "src", "cls", "kind", "free", "ver", "applied", "event", "tx_start", "tx_end",
              "rx", "done", "e2e", "deadline", "met"]


def parse(path):
    jobs, msgs, trace, board = [], [], defaultdict(list), defaultdict(dict)
    meta = {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if line.startswith("JOB,"):
                v = line.split(",")[1:]
                r = dict(zip(JOB_FIELDS, v))
                for k in ["id", "release", "start", "finish", "deadline", "sd", "resp"]:
                    r[k] = int(r[k])
                jobs.append(r)
            elif line.startswith("MSG,"):
                v = line.split(",")[1:]
                r = dict(zip(MSG_FIELDS, v))
                for k in ["id", "src", "free", "ver", "applied", "event", "tx_start", "tx_end", "rx", "done",
                          "e2e", "deadline"]:
                    r[k] = int(r[k])
                msgs.append(r)
            elif line.startswith("TRACE,"):
                _, ph, _, i, t = line.split(",")
                trace[ph].append(int(t))
            elif line.startswith(("SUM_JOB,", "SUM_MSG,", "NOISE,")):
                parts = line.split(",")
                tag, ph = parts[0], parts[1]
                key = tag + ":" + (parts[2] if tag != "NOISE" else "NOISE")
                board[ph][key] = dict(p.split("=") for p in parts[2:] if "=" in p)
            elif line.startswith(("#CONFIG,", "#PARAMS,", "#CAL,", "#PHASE_START,", "ORDER,")):
                tag = line.split(",")[0].lstrip("#")
                meta.setdefault(tag, []).append(line)
    return jobs, msgs, trace, board, meta


def summarise(jobs, msgs):
    out = defaultdict(dict)
    by = defaultdict(list)
    for j in jobs:
        by[(j["phase"], j["task"])].append(j)
    for (ph, task), js in by.items():
        resp = [j["finish"] - j["release"] for j in js]
        sd = [j["start"] - j["release"] for j in js]
        miss = sum(1 for j in js if j["finish"] > j["deadline"])
        out[ph][task] = dict(jobs=len(js), max_start_delay_ms=max(sd) / 1000, max_resp_ms=max(resp) / 1000,
                             avg_resp_ms=sum(resp) / len(resp) / 1000, misses=miss)
    bym = defaultdict(list)
    for m in msgs:
        bym[(m["phase"], m["cls"])].append(m)
    for (ph, cls), ms in bym.items():
        e2e = [m["done"] - m["event"] for m in ms]
        miss = sum(1 for m in ms if m["done"] - m["event"] > m["deadline"])
        out[ph]["MSG_" + cls] = dict(msgs=len(ms), min_e2e_ms=min(e2e) / 1000, avg_e2e_ms=sum(e2e) / len(e2e) / 1000,
                                     max_e2e_ms=max(e2e) / 1000, misses=miss,
                                     stale_ignored=sum(1 for m in ms if m["applied"] == 0))
    return out


def check_against_board(summary, board):
    problems = []
    for ph, rows in board.items():
        for key, vals in rows.items():
            tag, name = key.split(":")
            if tag == "SUM_JOB" and name in summary.get(ph, {}):
                mine = summary[ph][name]
                if abs(mine["max_resp_ms"] - float(vals["max_resp_ms"])) > 0.002 or mine["misses"] != int(vals["misses"]):
                    problems.append((ph, name, mine, vals))
    return problems


def figures(jobs, msgs, trace, outdir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # ---- Fig: measured execution timeline, first 100 ms of SCHED_NORMAL ----
    ph = "SCHED_NORMAL"
    win = 100_000
    fig, ax = plt.subplots(figsize=(9, 3.2))
    rows = {"SENSOR (P5)": 5, "DISPLAY (P4)": 4, "LINK tx (P4)": 3, "STATUS (P3)": 2, "ANALYTICS (P2)": 1}
    colors = {"SENSOR (P5)": "#c0392b", "DISPLAY (P4)": "#8e44ad", "LINK tx (P4)": "#7f8c8d",
              "STATUS (P3)": "#2980b9", "ANALYTICS (P2)": "#27ae60"}
    for j in jobs:
        if j["phase"] != ph or j["release"] >= win:
            continue
        name = {"SENSOR": "SENSOR (P5)", "STATUS": "STATUS (P3)", "ANALYTICS": "ANALYTICS (P2)"}[j["task"]]
        if j["task"] == "ANALYTICS" and trace.get(ph):
            # draw only the intervals in which analytics was actually executing (gaps = preempted)
            pts = [j["start"]] + trace[ph]
            for a, b in zip(pts, pts[1:]):
                if b - a <= 1300:
                    ax.broken_barh([(a / 1000, (b - a) / 1000)], (rows[name] - 0.3, 0.6), color=colors[name])
            continue
        ax.broken_barh([(j["start"] / 1000, (j["finish"] - j["start"]) / 1000)], (rows[name] - 0.3, 0.6),
                       color=colors[name])
        ax.text((j["start"] + j["finish"]) / 2000, rows[name], {"SENSOR": "S", "STATUS": "ST"}[j["task"]] + str(j["id"]),
                ha="center", va="center", fontsize=7, color="white")
        ax.plot([j["release"] / 1000], [rows[name] + 0.38], marker="v", color="black", ms=5)
    for m in msgs:
        if m["phase"] != ph or m["event"] >= win:
            continue
        ax.broken_barh([(m["tx_start"] / 1000, (m["tx_end"] - m["tx_start"]) / 1000)], (3 - 0.2, 0.4),
                       color=colors["LINK tx (P4)"], alpha=0.7)
        ax.text((m["tx_start"] + m["tx_end"]) / 2000, 3, ("U" if m["cls"] == "URGENT" else "R") + str(m["id"]),
                ha="center", va="center", fontsize=7, color="white")
        ax.broken_barh([(m["rx"] / 1000, max(0.4, (m["done"] - m["rx"]) / 1000))], (4 - 0.3, 0.6),
                       color=colors["DISPLAY (P4)"])
    for m in msgs:
        if m["phase"] == ph and m["cls"] == "URGENT" and m["event"] < win:
            ax.annotate(f"FULL shown at {m['done']/1000:.1f} ms: response {(m['done']-m['event'])/1000:.1f} ms < 50 ms",
                        xy=(m["done"] / 1000, 4), xytext=(34, 4.45), fontsize=7, va="center",
                        arrowprops=dict(arrowstyle="->", lw=0.7))
    a0 = [j for j in jobs if j["phase"] == ph and j["task"] == "ANALYTICS" and j["id"] == 0]
    if a0:
        ax.text(a0[0]["finish"] / 1000 + 1, 1, f"A0 finishes at {a0[0]['finish']/1000:.1f} ms", fontsize=7, va="center")
        ax.annotate("gap = A0 preempted by S0", xy=(11.2, 1.3), xytext=(18, 1.62), fontsize=7, va="center",
                    arrowprops=dict(arrowstyle="->", lw=0.7))
    ax.set_yticks(list(rows.values()))
    ax.set_yticklabels(list(rows.keys()), fontsize=8)
    ax.set_xlim(0, 100)
    ax.set_xlabel("time since t0 (ms)   [v = job release]")
    ax.grid(axis="x", alpha=0.3)
    ax.set_title("Measured execution trace, SCHED_NORMAL first 100 ms (Wokwi log)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_measured_trace.png"), dpi=200)
    plt.close(fig)

    # ---- Fig: Part 3 link timeline, first cycle, FIFO vs urgent-first ----
    fig, axes = plt.subplots(2, 1, figsize=(9, 3.2), sharex=True)
    for ax, ph in zip(axes, ["COMM_FIFO", "COMM_URGENT_FIRST"]):
        for m in msgs:
            if m["phase"] != ph or m["event"] >= 200_000:
                continue
            c = "#c0392b" if m["cls"] == "URGENT" else "#7f8c8d"
            ax.broken_barh([(m["tx_start"] / 1000, (m["tx_end"] - m["tx_start"]) / 1000)], (0.6, 0.8), color=c,
                           edgecolor="white")
            ax.text((m["tx_start"] + m["tx_end"]) / 2000, 1.0, ("U" if m["cls"] == "URGENT" else "R") + str(m["id"]),
                    ha="center", va="center", fontsize=7, color="white")
            ax.plot([m["event"] / 1000], [1.55], marker="v", color=c, ms=5)
            if m["cls"] == "URGENT":
                e = (m["done"] - m["event"]) / 1000
                ax.plot([m["done"] / 1000], [0.45], marker="^", color=c, ms=6)
                ax.text(m["done"] / 1000 - 1, 0.42, f"{e:.1f} ms {'MISS' if e * 1000 > m['deadline'] else 'met'}",
                        ha="right", va="center", fontsize=7, color=c)
        ax.set_yticks([])
        ax.set_ylim(0.3, 1.75)
        ax.set_ylabel("FIFO" if ph == "COMM_FIFO" else "Urgent-\nfirst", fontsize=9)
        ax.grid(axis="x", alpha=0.3)
    axes[-1].set_xlim(0, 115)
    axes[-1].set_xlabel("time in cycle (ms)   v = message generated, ^ = urgent FULL shown on display")
    axes[0].set_title("Link transmissions, first 200 ms cycle (red = urgent FULL, grey = routine)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_comm_timeline.png"), dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--out", default="results")
    ap.add_argument("--figs", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    jobs, msgs, trace, board, meta = parse(a.log)
    summary = summarise(jobs, msgs)
    for ph, rows in board.items():
        if "NOISE:NOISE" in rows:
            n = rows["NOISE:NOISE"]
            summary[ph]["NOISE"] = dict(jobs=int(n["jobs"]), max_start_delay_ms=float(n["max_start_delay_ms"]),
                                        max_resp_ms=float(n["max_resp_ms"]), misses=int(n["misses"]),
                                        note="aggregated on board")
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    with open(os.path.join(a.out, "jobs.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=JOB_FIELDS)
        w.writeheader()
        w.writerows(jobs)
    with open(os.path.join(a.out, "messages.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=MSG_FIELDS)
        w.writeheader()
        w.writerows(msgs)
    for ph, rows in summary.items():
        print(f"== {ph}")
        for k, v in rows.items():
            print(f"   {k:14s} {v}")
    probs = check_against_board(summary, board)
    print("\nCheck vs on-board summaries:", "OK" if not probs else probs)
    for k in ("CONFIG", "CAL", "ORDER"):
        for l in meta.get(k, []):
            print(l)
    if a.figs:
        figures(jobs, msgs, trace, a.out)
        print("figures written to", a.out)


if __name__ == "__main__":
    main()
