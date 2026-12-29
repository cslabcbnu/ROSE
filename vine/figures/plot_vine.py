#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
"""ROSE Vine figures in the style of the RTAS paper's (bench/figures/plot_*.py): 1:1 latency by size, 1:N, M:N, stage breakdown, large messages on the real link, UDP runs of datagrams, 1 to 11 subscribing hosts.
Reads the result directories of the measurement harness (--data DIR, or $NP_OUT_DIR; default ../bench/out); writes vine_fig*.{pdf,png} next to this script (or --out DIR)."""
import argparse, glob, json, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter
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

def plain_log(ax):
    """log axis with plain numbers (0.2, 5, 100) instead of powers of ten"""
    ax.yaxis.set_major_locator(LogLocator(base=10, subs=(1, 2, 5))); ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}")); ax.yaxis.set_minor_formatter(NullFormatter())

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

def bar(ax, x, v, w, arm, dl):
    ax.bar(x, v, w * 0.9, color=HUE[arm], hatch="////" if arm == "vine_udp" else None, edgecolor="white" if arm == "vine_udp" else "none",
           linewidth=0, alpha=1.0 if dl >= 99.5 else 0.45, zorder=3)

def cross(ax, x, arm):
    ax.text(x, 0, "×", ha="center", va="bottom", fontsize=FS["anno"] + 2, color=HUE[arm], transform=ax.get_xaxis_transform())

def bar_handles(arms):
    hs = [Patch(facecolor=HUE[a], hatch="////" if a == "vine_udp" else None, edgecolor="white" if a == "vine_udp" else "none", linewidth=0, label=LABEL[a]) for a in arms]
    return hs + [Patch(facecolor=INK3, alpha=0.45, label="lost messages (% delivered, worst sub)"), Line2D([], [], color=INK2, marker="$×$", lw=0, ms=5, label="below 50% delivered")]

# ---------- large messages on the real link, vine-0.6 (runs of datagrams on UDP links)
def fig_large(out):
    R = {}
    for dd in ("mn5_base", "mn5_on"):
        for p in glob.glob(f"{B}/{dd}/*/result.json"):
            r = json.load(open(p)); R[(r["dir"], r["type"], r["M"], r["cfg"])] = r
    arms = ["fastdds_udp", "fastdds_tcp", "cyclone_udp", "zenoh_tcp", "vine_udp", "vine_tcp"]
    conds = [("Array64k", 4, "64 KB\n4 topics"), ("PointCloud1m", 1, "1 MB\n1 topic"), ("PointCloud1m", 4, "1 MB\n4 topics"), ("PointCloud4m", 1, "4 MB\n1 topic")]
    cols = [("lat", "latency p50, tick p99 (ms, log)"), ("pub_host_cpu_ms_per_msg", "sending host CPU per message (ms, log)"), ("sub_host_cpu_ms_per_msg", "receiving host CPU per message (ms, log)")]
    fig, axs = plt.subplots(2, 3, figsize=(7.1, 4.4)); w = 0.13
    for row, d in enumerate(("x2pi", "pi2x")):
        for ax, (key, yl) in zip(axs[row], cols):
            for ci, (t, M, _) in enumerate(conds):
                for ai, arm in enumerate(arms):
                    r = R.get((d, t, M, arm)); x = ci + (ai - (len(arms) - 1) / 2) * w
                    if not r or r["lat_ms"]["p50"] is None or r["delivery_min_sub"] < 50: cross(ax, x, arm); continue
                    dl = r["delivery_min_sub"]; v = r["lat_ms"]["p50"] if key == "lat" else r[key]
                    bar(ax, x, v, w, arm, dl); top = v
                    if key == "lat":
                        top = r["lat_ms"]["p99"]; ax.plot([x, x], [v, top], color=INK2, lw=0.6, zorder=4); ax.plot([x], [top], marker="_", color=INK2, ms=3, mew=0.6, zorder=4)
                        if dl < 99.5: ax.text(x, top * 1.08, f"{dl:.0f}%", ha="center", va="bottom", fontsize=FS["anno"] - 1, color=INK2, rotation=90)
            ax.set_yscale("log"); ax.set_xticks(range(len(conds))); ax.set_xticklabels([c[2] for c in conds], fontsize=FS["tick"] - 0.6)
            lo, hi = ax.get_ylim(); ax.set_ylim(lo, hi * 1.6)
            if row == 0: ax.set_title(yl, fontsize=FS["title"] - 1.2, color=INK)
            style(ax)
        axs[row][0].set_ylabel(DIRT[d], color=INK2, fontsize=FS["label"] - 0.8)
    fig.legend(handles=bar_handles(arms), fontsize=FS["legend"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 0.01), columnspacing=1.0)
    fig.tight_layout(pad=0.4, h_pad=1.0); save(fig, out, "vine_fig6_large")

# ---------- UDP link before and after runs of datagrams (vine-0.5 -> vine-0.6), with the TCP link
def fig_udp_runs(out):
    R = {}
    for dd, tag in (("mn5_off", "off"), ("mn5_on", "on")):
        for p in glob.glob(f"{B}/{dd}/*/result.json"):
            r = json.load(open(p)); R[(r["dir"], r["type"], r["M"], r["cfg"], tag)] = r
    rows = [("vine_udp", "off", "UDP link, one datagram per call (0.5)", "#9bbfe8", None), ("vine_udp", "on", "UDP link, runs of datagrams (0.6)", HUE["vine_udp"], "////"), ("vine_tcp", "on", "TCP link", "#1f5fae", None)]
    conds = [("x2pi", "PointCloud1m", "1 MB"), ("x2pi", "PointCloud4m", "4 MB"), ("pi2x", "PointCloud1m", "1 MB"), ("pi2x", "PointCloud4m", "4 MB")]
    cols = [("delivery_pct", "delivered (%)", False), ("pub_host_cpu_ms_per_msg", "sending host CPU\nper message (ms)", False), ("sub_host_cpu_ms_per_msg", "receiving host CPU\nper message (ms)", False), ("p99", "latency p99 (ms)", False)]
    fig, axs = plt.subplots(1, 4, figsize=(7.1, 2.3)); w = 0.26
    for ax, (key, title, _) in zip(axs, cols):
        for ci, (d, t, _) in enumerate(conds):
            for ri, (arm, tag, _, col, hatch) in enumerate(rows):
                r = R.get((d, t, 1, arm, tag))
                if not r: continue
                v = r["lat_ms"]["p99"] if key == "p99" else r[key]; x = ci + (ri - 1) * w
                ax.bar(x, v, w * 0.9, color=col, hatch=hatch, edgecolor="white" if hatch else "none", linewidth=0, zorder=3)
                if key == "delivery_pct" and v < 99.5: ax.text(x, v + 2, f"{v:.0f}", ha="center", va="bottom", fontsize=FS["anno"], color=INK2)
        ax.set_xticks(range(len(conds))); ax.set_xticklabels([c[2] for c in conds]); ax.set_title(title, fontsize=FS["title"] - 1.4, color=INK); style(ax)
        ax.axvline(1.5, color=INK3, lw=0.5, linestyle=(0, (2, 2)))
        for xc, lab in ((0.25, "x86 → Pi"), (0.75, "Pi → x86")): ax.text(xc, -0.2, lab, transform=ax.transAxes, ha="center", va="top", fontsize=FS["anno"] + 0.4, color=INK2)
        if key == "delivery_pct": ax.set_ylim(0, 108)
    hs = [Patch(facecolor=col, hatch=hatch, edgecolor="white" if hatch else "none", linewidth=0, label=lab) for _, _, lab, col, hatch in rows]
    fig.legend(handles=hs, fontsize=FS["legend"], frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.02), columnspacing=1.0)
    fig.tight_layout(pad=0.4); save(fig, out, "vine_fig7_udp_runs")

# ---------- one publishing host, 1..11 subscribing hosts (VMs)
def fig_hosts(out):
    R = {}
    for p in glob.glob(f"{B}/mh1/*/result.json"):
        r = json.load(open(p))
        if r["cfg"] != "vine_udp": R[(r["type"], r["cfg"], r["H"])] = r           # vine_udp of mh1 predates 0.6
    for p in glob.glob(f"{B}/mh2/*/result.json"):
        r = json.load(open(p))
        if r["cfg"] == "vine_udp": R[(r["type"], r["cfg"], r["H"])] = r
    arms = ["fastdds_udp", "fastdds_tcp", "cyclone_udp", "zenoh_tcp", "vine_udp", "vine_tcp"]; HS = [1, 2, 4, 8, 11]
    R = {(t, "zenoh_tcp" if c == "zenoh_rt" else c, h): r for (t, c, h), r in R.items()}
    wl = [("Array1k", "Array 1 KB, 100 Hz, 4 topics"), ("Array64k", "Array 64 KB, 50 Hz, 4 topics"), ("PointCloud1m", "PointCloud2 1 MB, 10 Hz, 2 topics")]
    met = [("lat", "latency p50 (ms, log)", 1.0), ("pub_host_cpu_ms_per_msg", "publishing host CPU\nper message (ms, log)", 1.0),
           ("sub_host_cpu_ms_per_msg", "subscribing host CPU\nper message (ms, log)", 1.0), ("pub_wire_bytes_per_msg", "sent by the publishing host\nper message (MB, log)", 1e-6)]
    fig, axs = plt.subplots(4, 3, figsize=(7.1, 7.0), sharex=True)
    for ri, (key, yl, sc) in enumerate(met):
        for ax, (t, title) in zip(axs[ri], wl):
            for arm in arms:
                ys, dl = [], []
                for h in HS:
                    r = R.get((t, arm, h)); v = None
                    if r: v = r["lat_ms"]["p50"] if key == "lat" else r.get(key)
                    ys.append(v * sc if v is not None and v > 0 else None); dl.append(r["delivery_min_reader"] if r else None)
                line(ax, arm, HS, ys, dl)
            ax.set_yscale("log"); ax.set_xticks(HS); ax.set_xticklabels(HS); style(ax); plain_log(ax)
            if ri == 0: ax.set_title(title, fontsize=FS["title"] - 0.8, color=INK)
            if ri == len(met) - 1: ax.set_xlabel("subscribing hosts", color=INK2, fontsize=FS["label"])
        axs[ri][0].set_ylabel(yl, color=INK2, fontsize=FS["label"] - 1.0)
    fig.legend(handles=handles(arms) + [Line2D([], [], color=INK2, marker="o", mfc="white", lw=0, ms=3.6, label="lost messages (<99.5%, worst reader); <50% not drawn")],
               fontsize=FS["legend"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 0.01), handlelength=2.2, columnspacing=1.0)
    fig.tight_layout(pad=0.4, h_pad=0.8); save(fig, out, "vine_fig8_hosts")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.dirname(os.path.abspath(__file__))); ap.add_argument("--data", default=B); a = ap.parse_args(); B = a.data
    os.makedirs(a.out, exist_ok=True)
    for f in (fig_size, fig_fan, fig_mn, fig_stage, fig_large, fig_udp_runs, fig_hosts):
        try: f(a.out)
        except FileNotFoundError as e: print("skipped", f.__name__, "-", e.filename)
