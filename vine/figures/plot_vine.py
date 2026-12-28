#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
"""ROSE Vine figures in the style of the RTAS paper's (bench/figures/plot_*.py): 1:1 latency by size, 1:N, M:N, stage breakdown.
Reads the result directories of the measurement harness (--data DIR, or $NP_OUT_DIR; default ../bench/out); writes vine_fig*.{pdf,png} next to this script (or --out DIR)."""
import argparse, glob, json, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

B = os.environ.get("NP_OUT_DIR") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bench", "out")
HUE = {"vine_tcp": "#2a78d6", "vine_udp": "#2a78d6", "fastdds_tcp": "#e87ba4", "fastdds_udp": "#008300",
       "cyclone_udp": "#4a3aa7", "cyclone_tcp": "#eda100", "zenoh_tcp": "#8d6e63", "raw_tcp": "#8a8880"}
LABEL = {"vine_tcp": "ROSE Vine (TCP link)", "vine_udp": "ROSE Vine (UDP link)", "fastdds_tcp": "FastDDS TCP", "fastdds_udp": "FastDDS UDP",
         "cyclone_udp": "Cyclone UDP", "cyclone_tcp": "Cyclone TCP", "zenoh_tcp": "Zenoh TCP", "raw_tcp": "raw TCP socket"}
LS = {"vine_udp": (0, (3, 1.5)), "raw_tcp": (0, (1, 1.5))}
MK = {"vine_tcp": "o", "vine_udp": "D", "fastdds_tcp": "s", "fastdds_udp": "^", "cyclone_udp": "v", "cyclone_tcp": "P", "zenoh_tcp": "X", "raw_tcp": "."}
INK, INK2, INK3 = "#0b0b0b", "#52514e", "#8a8880"
FS = {"tick": 7.2, "label": 8.5, "legend": 7.0, "anno": 6.2, "title": 8.5}
DIRT = {"x2pi": "x86 → Pi (Pi subscribes)", "pi2x": "Pi → x86 (Pi publishes)"}

def style(ax, grid="y"):
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    for s in ("left", "bottom"): ax.spines[s].set_color(INK3)
    ax.tick_params(colors=INK2, labelsize=FS["tick"], length=2.5, which="both")
    (ax.yaxis if grid == "y" else ax.xaxis).grid(True, color="#e6e4df", linewidth=0.6)
    ax.set_axisbelow(True)

def handles(arms):
    return [Line2D([], [], color=HUE[a], marker=MK[a], ms=3.6, lw=1.3, linestyle=LS.get(a, "-"), label=LABEL[a]) for a in arms]

def save(fig, out, stem):
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(out, f"{stem}.{ext}"), dpi=220, bbox_inches="tight", pad_inches=0.03)
    plt.close(fig); print("wrote", stem)

def line(ax, arm, xs, ys, dl, lw=1.3):
    """ys with None gaps; a point that lost messages (<99.5%) is drawn hollow, one below 50% is left out."""
    pts = [(x, y, d) for x, y, d in zip(xs, ys, dl) if y is not None and d is not None and d >= 50]
    if not pts: return
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=HUE[arm], lw=lw, linestyle=LS.get(arm, "-"), zorder=4 if arm.startswith("vine") else 3)
    for x, y, d in pts:
        ax.plot([x], [y], marker=MK[arm], ms=3.6 if arm != "raw_tcp" else 3, color=HUE[arm], mfc=HUE[arm] if d >= 99.5 else "white", mew=0.9,
                zorder=5 if arm.startswith("vine") else 3)

# ---------- 1:1 by size
def fig_size(out):
    old = json.load(open(f"{B}/wired_ap_results.json"))
    SZ = [("64", 64), ("256", 256), ("1k", 1024), ("4k", 4096), ("16k", 16384), ("64k", 65536), ("256k", 262144), ("1m", 1 << 20), ("2m", 2 << 20), ("4m", 4 << 20)]
    def get(d, arm, s):
        if arm.startswith("vine"):
            for dd in ("vine3", "vine2"):                       # default module parameters where measured
                p = f"{B}/{dd}/{d}_{arm}_Array{s}/result.json"
                if os.path.exists(p): r = json.load(open(p)); return r["lat_ms"]["p50"], r["delivery_pct"]
            return None, None
        r = old.get(f"{d}_{arm}_{'Raw' if arm.startswith('raw') else 'Array'}{s}")
        return (r["lat_ms"]["p50"], r["delivery_pct"]) if r and r.get("lat_ms") else (None, None)
    arms = ["raw_tcp", "fastdds_udp", "fastdds_tcp", "cyclone_udp", "cyclone_tcp", "zenoh_tcp", "vine_udp", "vine_tcp"]
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.5), sharey=True)
    for ax, d in zip(axs, ("x2pi", "pi2x")):
        for arm in arms:
            v = [get(d, arm, s) for s, _ in SZ]
            line(ax, arm, [b for _, b in SZ], [x[0] for x in v], [x[1] for x in v])
        ax.set_xscale("log", base=2); ax.set_yscale("log")
        ax.set_xticks([b for _, b in SZ]); ax.set_xticklabels(["64B", "256B", "1K", "4K", "16K", "64K", "256K", "1M", "2M", "4M"])
        ax.set_xlabel("message size (Array, 1:1)", color=INK2, fontsize=FS["label"]); ax.set_title(DIRT[d], fontsize=FS["title"], color=INK)
        style(ax)
    axs[0].set_ylabel("latency p50 (ms, log)", color=INK2, fontsize=FS["label"])
    fig.legend(handles=handles(arms), fontsize=FS["legend"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 0.02), handlelength=2.2, columnspacing=1.0)
    fig.tight_layout(pad=0.4); save(fig, out, "vine_fig1_size")

# ---------- 1:N
def fig_fan(out):
    R = {}
    for dd in ("fan", "fan_vine"):
        for p in glob.glob(f"{B}/{dd}/*/result.json"):
            r = json.load(open(p)); R[(r["type"], r["cfg"], r["nsub"])] = r
    arms = ["fastdds_udp", "fastdds_tcp", "cyclone_udp", "zenoh_tcp", "vine_udp", "vine_tcp"]; NS = [1, 2, 4, 8]
    def series(t, arm, key, scale=1.0):
        ys, dl = [], []
        for n in NS:
            r = R.get((t, arm, n)); v = r.get(key) if r else None
            ys.append(v * scale if v is not None and v > 0 else None); dl.append(r["delivery_min"] if r else None)
        return ys, dl
    fig, axs = plt.subplots(2, 3, figsize=(7.1, 4.3))
    top = [("PointCloud1m", "PointCloud2 1 MB, 10 Hz"), ("PointCloud4m", "PointCloud2 4 MB, 10 Hz"), ("Array1k", "Array 1 KB, 1000 Hz")]
    for ax, (t, title) in zip(axs[0], top):
        for arm in arms:
            ys, dl = series(t, arm, "p50_max"); line(ax, arm, NS, ys, dl)
        ax.set_yscale("log"); ax.set_xscale("log", base=2); ax.set_xticks(NS); ax.set_xticklabels(NS)
        ax.set_title(title, fontsize=FS["title"], color=INK); style(ax)
    axs[0][0].set_ylabel("latency p50, slowest sub (ms, log)", color=INK2, fontsize=FS["label"] - 0.5)
    ax = axs[1][0]                                              # delivery, 4 MB
    for arm in arms:
        ys = [R[("PointCloud4m", arm, n)]["delivery_min"] if ("PointCloud4m", arm, n) in R else None for n in NS]
        pts = [(n, y) for n, y in zip(NS, ys) if y is not None]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=HUE[arm], marker=MK[arm], ms=3.6, lw=1.3, linestyle=LS.get(arm, "-"), zorder=4 if arm.startswith("vine") else 3)
    ax.set_ylim(-4, 104); ax.set_ylabel("delivered, worst sub (%)", color=INK2, fontsize=FS["label"]); ax.set_title("PointCloud2 4 MB: delivery", fontsize=FS["title"], color=INK)
    ax = axs[1][1]                                              # wire bytes, 1 MB
    for arm in arms:
        ys, dl = series("PointCloud1m", arm, "wire_bytes_per_msg", 1e-6); line(ax, arm, NS, ys, dl)
    ax.set_ylabel("on the wire per message (MB)", color=INK2, fontsize=FS["label"]); ax.set_title("PointCloud2 1 MB: bytes sent", fontsize=FS["title"], color=INK)
    ax = axs[1][2]                                              # Pi CPU, 1 MB
    for arm in arms:
        ys, dl = series("PointCloud1m", arm, "pi_cpu_ms_per_msg"); line(ax, arm, NS, ys, dl)
    ax.set_yscale("log"); ax.set_ylabel("Pi CPU per message (ms, log)", color=INK2, fontsize=FS["label"]); ax.set_title("PointCloud2 1 MB: receiver CPU", fontsize=FS["title"], color=INK)
    for ax in axs[1]:
        ax.set_xscale("log", base=2); ax.set_xticks(NS); ax.set_xticklabels(NS); ax.set_xlabel("subscribers on the Pi (1:N)", color=INK2, fontsize=FS["label"]); style(ax)
    fig.legend(handles=handles(arms) + [Line2D([], [], color=INK2, marker="o", mfc="white", lw=0, ms=3.6, label="lost messages (<99.5%); <50% not drawn")],
               fontsize=FS["legend"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 0.01), handlelength=2.2, columnspacing=1.0)
    fig.tight_layout(pad=0.4, h_pad=1.0); save(fig, out, "vine_fig2_fanout")

# ---------- M:N
def fig_mn(out):
    R = {}
    for dd in ("mn", "mn2"):
        for p in glob.glob(f"{B}/{dd}/*/result.json"):
            r = json.load(open(p)); R[(r["dir"], r["type"], r["M"], r["S"], r["cfg"])] = r
    arms = ["fastdds_udp", "fastdds_tcp", "cyclone_udp", "zenoh_tcp", "vine_udp", "vine_tcp"]
    small = [("Array1k", 4, 1), ("Array1k", 16, 1), ("Array1k", 4, 4), ("Array1k", 8, 4)]; big = [("PointCloud1m", 4, 1), ("PointCloud1m", 4, 4)]
    fig, axs = plt.subplots(2, 2, figsize=(7.1, 4.4), gridspec_kw={"width_ratios": [2, 1]})
    w = 0.13
    for row, d in enumerate(("x2pi", "pi2x")):
        for ax, conds, unit in ((axs[row][0], small, "Array 1 KB, 100 Hz per topic"), (axs[row][1], big, "PointCloud2 1 MB, 10 Hz")):
            tops = []
            for ci, (t, M, S) in enumerate(conds):
                for ai, arm in enumerate(arms):
                    r = R.get((d, t, M, S, arm)); x = ci + (ai - (len(arms) - 1) / 2) * w
                    if not r or r["lat_ms"]["p50"] is None or r["delivery_min_sub"] < 50:
                        ax.text(x, 0, "×", ha="center", va="bottom", fontsize=FS["anno"] + 2, color=HUE[arm], transform=ax.get_xaxis_transform()); continue
                    p50, p99, dl = r["lat_ms"]["p50"], r["lat_ms"]["p99"], r["delivery_min_sub"]
                    ax.bar(x, p50, w * 0.9, color=HUE[arm], hatch="////" if arm == "vine_udp" else None, edgecolor="white" if arm == "vine_udp" else "none",
                           linewidth=0, alpha=1.0 if dl >= 99.5 else 0.45, zorder=3)
                    ax.plot([x, x], [p50, p99], color=INK2, lw=0.6, zorder=4); ax.plot([x], [p99], marker="_", color=INK2, ms=3, mew=0.6, zorder=4)
                    if dl < 99.5: ax.text(x, p99 * 1.08, f"{dl:.0f}%", ha="center", va="bottom", fontsize=FS["anno"] - 1, color=INK2, rotation=90)
                    tops.append(p99)
            ax.set_yscale("log"); ax.set_xticks(range(len(conds))); ax.set_xticklabels([f"{M}×{S}" for _, M, S in conds])
            if tops: ax.set_ylim(min(0.2, min(tops) / 3) if conds is small else 5, max(tops) * 2.2)
            ax.set_title(f"{DIRT[d]}: {unit}" if conds is small else unit, fontsize=FS["title"] - 0.6, color=INK); style(ax)
            if row == 1: ax.set_xlabel("topics × subscribers per topic", color=INK2, fontsize=FS["label"])
        axs[row][0].set_ylabel("latency p50, tick p99 (ms, log)", color=INK2, fontsize=FS["label"] - 0.5)
    hs = [Patch(facecolor=HUE[a], hatch="////" if a == "vine_udp" else None, edgecolor="white" if a == "vine_udp" else "none", linewidth=0, label=LABEL[a]) for a in arms]
    hs += [Patch(facecolor=INK3, alpha=0.45, label="lost messages (% delivered, worst sub)"), Line2D([], [], color=INK2, marker="$×$", lw=0, ms=5, label="below 50% delivered")]
    fig.legend(handles=hs, fontsize=FS["legend"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 0.01), columnspacing=1.0)
    fig.tight_layout(pad=0.4, h_pad=1.0); save(fig, out, "vine_fig3_mn")
    # receiver / sender CPU, 1 KB 8x4 and 1 MB 4x4
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.5))
    for ax, (t, M, S, title) in zip(axs, (("Array1k", 8, 4, "Array 1 KB, 8×4"), ("PointCloud1m", 4, 4, "PointCloud2 1 MB, 4×4"))):
        labels = []; x = 0
        for d in ("x2pi", "pi2x"):
            for key, who in (("pub_host_cpu_ms_per_msg", "sender"), ("sub_host_cpu_ms_per_msg", "receiver")):
                for ai, arm in enumerate(arms):
                    r = R.get((d, t, M, S, arm)); v = r.get(key) if r else None
                    xx = x + (ai - (len(arms) - 1) / 2) * w
                    if v is None or v <= 0 or r["delivery_min_sub"] < 50:
                        ax.text(xx, 0, "×", ha="center", va="bottom", fontsize=FS["anno"] + 2, color=HUE[arm], transform=ax.get_xaxis_transform()); continue
                    ax.bar(xx, v, w * 0.9, color=HUE[arm], hatch="////" if arm == "vine_udp" else None, edgecolor="white" if arm == "vine_udp" else "none", linewidth=0,
                           alpha=1.0 if r["delivery_min_sub"] >= 99.5 else 0.45, zorder=3)
                host = ("x86" if who == "sender" else "Pi") if d == "x2pi" else ("Pi" if who == "sender" else "x86")
                labels.append(f"{host}\n{who}"); x += 1
        ax.set_yscale("log"); ax.set_xticks(range(4)); ax.set_xticklabels(labels); ax.set_title(title, fontsize=FS["title"], color=INK, pad=13); style(ax)
        ax.axvline(1.5, color=INK3, lw=0.5, linestyle=(0, (2, 2))); lo, hi = ax.get_ylim(); ax.set_ylim(lo / 1.6, hi)
        ax.text(0.25, 1.01, "x86 → Pi", transform=ax.transAxes, ha="center", va="bottom", fontsize=FS["anno"] + 0.6, color=INK2); ax.text(0.75, 1.01, "Pi → x86", transform=ax.transAxes, ha="center", va="bottom", fontsize=FS["anno"] + 0.6, color=INK2)
    axs[0].set_ylabel("CPU per message (ms, log)", color=INK2, fontsize=FS["label"] - 0.5)
    fig.legend(handles=hs, fontsize=FS["legend"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 0.02), columnspacing=1.0)
    fig.tight_layout(pad=0.4); save(fig, out, "vine_fig4_mn_cpu")

# ---------- stages
def fig_stage(out):
    SEG = [("publish call → registered in kernel", "#1f5fae"), ("wait for the link's send thread", "#eda100"), ("build packets → NIC", "#6aa5e8"),
           ("NIC, cable, NIC", "#eb6834"), ("wait for the link's receive thread", "#8d6e63"), ("place in Mirror Arena, wake subscriber", "#1baf7a"), ("subscriber wakes → callback", "#8fd3b6")]
    def vine(dd, run):
        o = json.load(open(f"{B}/{dd}/{run}/vstage.json")); s, r = o["send"], o["recv"]; g = lambda x: x or 0
        return [g(s["call_to_publish"]), g(s["publish_to_waking"]) + g(s["waking_to_thread"]), g(s["thread_to_nic"]), g(o["between"]),
                g(r["nic_to_waking"]) + g(r["waking_to_place"]), g(r["place_to_wake_sub"]) + g(o.get("direct_place")), g(r["wake_sub_to_take"]) + g(r["take_to_callback"])]
    def other(run):
        o = json.load(open(f"{B}/vstage/{run}/vstage.json")); return [o["send"]["send_total"], o["between"], o["recv"]["recv_total"]]
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.0), sharey=True)
    for ax, d in zip(axs, ("x2pi", "pi2x")):
        rows = [("Vine UDP, link threads", vine("vstage_off", f"{d}_vine_udp_Array64")), ("Vine UDP, no hand-offs", vine("vstage_on", f"{d}_vine_udp_Array64"))]
        for i, (name, v) in enumerate(rows):
            left = 0
            for (lab, col), x in zip(SEG, v):
                ax.barh(i, x, left=left, color=col, height=0.62, edgecolor="white", linewidth=0.5, zorder=3); left += x
            ax.text(left + 6, i, f"{left:.0f}", va="center", fontsize=FS["anno"], color=INK2)
        for i, (name, arm) in enumerate((("Cyclone UDP", "cyclone_udp"), ("FastDDS UDP", "fastdds_udp")), start=2):
            v = other(f"{d}_{arm}_Array64"); left = 0
            for x, col in zip(v, ("#b9c7d8", "#eb6834", "#c5dccf")):
                ax.barh(i, x, left=left, color=col, height=0.62, edgecolor="white", linewidth=0.5, zorder=3); left += x
            ax.text(left + 6, i, f"{left:.0f}", va="center", fontsize=FS["anno"], color=INK2)
        ax.set_yticks(range(4)); ax.set_yticklabels(["Vine UDP\nlink threads", "Vine UDP\nno hand-offs", "Cyclone UDP", "FastDDS UDP"])
        if d == "x2pi": ax.invert_yaxis()
        ax.set_xlabel("time per 64 B message, stage medians (µs)", color=INK2, fontsize=FS["label"]); ax.set_title(DIRT[d], fontsize=FS["title"], color=INK); style(ax, "x")
        ax.set_xlim(0, 620)
    hs = [Patch(facecolor=c, label=l) for l, c in SEG] + [Patch(facecolor="#b9c7d8", label="sending host, whole (others)"), Patch(facecolor="#c5dccf", label="receiving host, whole (others)")]
    fig.legend(handles=hs, fontsize=FS["legend"] - 0.3, frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, 0.0), columnspacing=1.0)
    fig.tight_layout(pad=0.4); save(fig, out, "vine_fig5_stages")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.dirname(os.path.abspath(__file__))); ap.add_argument("--data", default=B); a = ap.parse_args(); B = a.data
    os.makedirs(a.out, exist_ok=True)
    fig_size(a.out); fig_fan(a.out); fig_mn(a.out); fig_stage(a.out)
