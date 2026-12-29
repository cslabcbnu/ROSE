#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
"""ROSE Vine figures in the form of the RTAS paper's evaluation figures: one question per figure, the latency
distribution of every middleware side by side (ROSE Vine first and saturated, the others pale), the factor to the
best other where there is one, bars for resources.

Reads the result directories of the measurement harness (--data DIR, or $NP_OUT_DIR) and writes
vine_eval_fig*.{pdf,png} next to this script (or --out DIR). Latency samples are read from the runs' CSV files once
and kept in DIR/vine_samples.json; --fresh reads them again."""
import argparse, glob, json, math, os, re
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter

B = os.environ.get("NP_OUT_DIR") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bench", "out")
ARMS = ["vine", "zenoh", "fastdds_tcp", "fastdds_udp", "cyclone"]
LABEL = {"vine": "ROSE Vine", "zenoh": "Zenoh", "fastdds_tcp": "Fast DDS (TCP)", "fastdds_udp": "Fast DDS (UDP)", "cyclone": "Cyclone DDS"}
HUE = {"vine": "#2a78d6", "zenoh": "#8d6e63", "fastdds_tcp": "#e87ba4", "fastdds_udp": "#008300", "cyclone": "#4a3aa7"}
CFG = {"vine": ("vine_tcp",), "zenoh": ("zenoh_tcp", "zenoh_rt"), "fastdds_tcp": ("fastdds_tcp",), "fastdds_udp": ("fastdds_udp",), "cyclone": ("cyclone_udp",)}
RED, INK, INK2, EDGE, BG = "#c8102e", "#0b0b0b", "#52514e", "#8a8880", "#fcfcfa"
plt.rcParams.update({"font.size": 9.5, "axes.facecolor": BG, "figure.facecolor": BG, "savefig.facecolor": BG})

# ---------------------------------------------------------------- latency samples
def col(p, i):
    out = []
    with open(p) as f:
        next(f)
        for l in f:
            try: out.append(int(l.split(",")[i]))
            except (ValueError, IndexError): pass
    return out

def thin(a, n=3000):
    a = sorted(a)
    return a if len(a) <= n else [a[int(i * (len(a) - 1) / (n - 1))] for i in range(n)]

def two_host(run, pi2x):
    """A run between the server and the Pi: (latencies in ms, % of messages delivered, over all subscribers)."""
    ob = [int(x) for x in open(f"{run}/off_before").read().split()]; oa = [int(x) for x in open(f"{run}/off_after").read().split()]
    slope = (oa[0] - ob[0]) / max(oa[2] - ob[2], 1); off = lambda tx: ob[0] + slope * (tx - ob[2])
    cpub = json.load(open(f"{run}/cpu_pi.json" if pi2x else f"{run}/cpu_x86.json"))
    pubs = sorted(glob.glob(f"{run}/pub.csv") + glob.glob(f"{run}/pub_*.csv")); lat = []; per = []
    for pf in pubs:
        m = re.search(r"pub_(\d+)\.csv$", pf)
        subs = glob.glob(f"{run}/sub_{m.group(1)}_*.csv") if m else glob.glob(f"{run}/sub.csv") + glob.glob(f"{run}/sub_*.csv")
        seq, t0 = col(pf, 0), col(pf, 1); t0_by = dict(zip(seq, t0))
        ws = {s for s, t in zip(seq, t0) if cpub["mono_start"] <= t < cpub["mono_end"]}
        for sf in subs:
            l = [(r + off(r + t0_by[s]) if pi2x else r - off(t0_by[s])) / 1e6 for s, r in zip(col(sf, 0), col(sf, 1)) if s in ws]
            lat += l; per.append(100.0 * len(l) / len(ws) if ws else 0.0)
    return thin(lat), (sum(per) / len(per) if per else 0.0)

def many_host(run):
    """A run among the VMs: publisher on host 1, subscribers on hosts 2.."""
    cp = json.load(open(f"{run}/cpu_1.json")); off = lambda n: int(open(f"{run}/h{n}/off").read()); lat = []; per = []
    hosts = sorted(int(os.path.basename(d)[1:]) for d in glob.glob(f"{run}/h*") if os.path.basename(d) != "h1")
    for pf in sorted(glob.glob(f"{run}/h1/pub_*.csv")):
        i = re.search(r"pub_(\d+)\.csv$", pf).group(1); seq, t0 = col(pf, 0), col(pf, 1)
        ws = {s for s, t in zip(seq, t0) if cp["mono_start"] <= t < cp["mono_end"]}
        for n in hosts:
            d = off(n) - off(1); subs = glob.glob(f"{run}/h{n}/sub_{i}_*.csv")
            if not subs: per.append(0.0)
            for sf in subs:
                l = [(r + d) / 1e6 for s, r in zip(col(sf, 0), col(sf, 1)) if s in ws]
                lat += l; per.append(100.0 * len(l) / len(ws) if ws else 0.0)
    return thin(lat), (sum(per) / len(per) if per else 0.0)

class Samples:
    def __init__(self, fresh):
        self.path = os.path.join(B, "vine_samples.json"); self.d = {}
        if not fresh and os.path.exists(self.path): self.d = json.load(open(self.path))
        self.dirty = False
    def get(self, rel, kind="two"):
        """rel: run directory under the data directory. Returns (samples, delivered %) or (None, None) if the run is not there."""
        if rel not in self.d:
            run = os.path.join(B, rel)
            if not os.path.isdir(run): return None, None
            try: s, dl = many_host(run) if kind == "many" else two_host(run, os.path.basename(rel).startswith("pi2x"))
            except (OSError, ValueError, StopIteration): s, dl = [], 0.0
            self.d[rel] = {"ms": [round(x, 4) for x in s], "delivered": dl}; self.dirty = True
        return self.d[rel]["ms"], self.d[rel]["delivered"]
    def first(self, rels, kind="two"):
        for r in rels:
            s, dl = self.get(r, kind)
            if s is not None: return s, dl
        return None, None
    def save(self):
        if self.dirty: json.dump(self.d, open(self.path, "w"))

def result(rels):
    for r in rels:
        p = os.path.join(B, r, "result.json")
        if os.path.exists(p): return json.load(open(p))
    return None

# ---------------------------------------------------------------- drawing
def frame(ax):
    for s in ax.spines.values(): s.set_color(EDGE); s.set_linewidth(1.1)
    ax.tick_params(colors=INK, length=3, width=0.8); ax.tick_params(which="minor", length=1.8, width=0.6, colors=INK)
    ax.yaxis.grid(True, color="#dcdad5", linewidth=0.7); ax.yaxis.grid(True, which="minor", color="#ebe9e4", linewidth=0.5); ax.set_axisbelow(True)

def plain(ax):
    lo, hi = ax.get_ylim()
    if hi / lo < 300: ax.yaxis.set_major_locator(LogLocator(base=10, subs=(1, 2, 5)))     # a short axis still gets a few numbers
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}")); ax.yaxis.set_minor_formatter(NullFormatter())

def violin(ax, x, ms, arm, width=0.36):
    """Distribution on a log axis, median as a black line. Returns the median."""
    v = np.log10(np.clip(np.asarray(ms, dtype=float), 1e-4, None)); lo, hi = v.min(), v.max(); med = float(np.median(v))
    main = arm == "vine"; c = HUE[arm]
    if hi - lo < 1e-6: lo, hi = lo - 0.01, hi + 0.01
    g = np.linspace(lo, hi, 160); bw = max(1.06 * v.std() * len(v) ** -0.2, (hi - lo) / 60, 0.004)
    idx = np.linspace(0, len(v) - 1, min(len(v), 600)).astype(int); vs = np.sort(v)[idx]
    dens = np.exp(-0.5 * ((g[:, None] - vs[None, :]) / bw) ** 2).sum(axis=1); dens = dens / dens.max() * width
    ax.fill_betweenx(10 ** g, x - dens, x + dens, color=c, alpha=1.0 if main else 0.42, linewidth=0, zorder=3)
    ax.plot([x, x], [10 ** lo, 10 ** hi], color=c, lw=0.8, alpha=1.0 if main else 0.8, zorder=3)
    ax.plot([x - width, x + width], [10 ** med] * 2, color=INK, lw=0.9, zorder=4)
    return 10 ** med

def factor(ax, x, low, high):
    """Red double arrow from ROSE Vine's median to the best other's, with the factor."""
    ax.annotate("", xy=(x, high), xytext=(x, low), arrowprops=dict(arrowstyle="<|-|>", color=RED, lw=1.6, shrinkA=0, shrinkB=0, mutation_scale=9), zorder=6)
    r = high / low
    ax.text(x + 0.12, math.sqrt(low * high), f"{r:.0f}×" if r >= 10 else f"{r:.1f}×", color=RED, fontweight="bold", fontsize=11, va="center", ha="left", zorder=6)

def lost(ax, x, y, dl):
    ax.text(x, y, f"{dl:.0f}%" if dl is not None else "0%", ha="center", va="bottom", fontsize=6.5, color=INK2, zorder=6)

def group(ax, S, x0, runs_of, kind="two", arrow=True, step=1.0):
    """One group of violins (one per middleware) starting at x0. runs_of(arm) -> candidate run directories.
    A middleware that delivered under 99% carries its delivery; one under 50% is not drawn."""
    med = {}; ok = {}; top = {}
    for i, arm in enumerate(ARMS):
        x = x0 + i * step; s, dl = S.first(runs_of(arm), kind)
        if s is None: continue
        if not s or dl < 50: ax.text(x, 0.02, "✕", transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=8, color=HUE[arm], alpha=0.8); \
            ax.text(x, 0.085, f"{dl:.0f}%", transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=6.5, color=INK2); continue
        med[arm] = violin(ax, x, s, arm); ok[arm] = dl >= 99; top[arm] = max(s)
        if dl < 99: lost(ax, x, top[arm] * 1.12, dl)
    others = [med[a] for a in ARMS[1:] if a in med and ok[a]]
    if arrow and "vine" in med and others:
        best = min(others); ba = [a for a in ARMS[1:] if med.get(a) == best][0]; xb = x0 + ARMS.index(ba) * step
        if best / med["vine"] >= 2:
            xa = x0 + 0.5 * step
            ax.plot([x0, xa], [med["vine"]] * 2, color=EDGE, lw=0.8, ls=":", zorder=5); ax.plot([xa, xb], [best] * 2, color=EDGE, lw=0.8, ls=":", zorder=5)
            factor(ax, xa, med["vine"], best)
    return med

def legend(fig, y=0.0, ncol=5, extra=()):
    hs = [Patch(facecolor=HUE[a], alpha=1.0 if a == "vine" else 0.42, label=LABEL[a]) for a in ARMS] + list(extra)
    fig.legend(handles=hs, frameon=False, ncol=ncol, loc="upper center", bbox_to_anchor=(0.5, y), fontsize=9, columnspacing=1.4, handlelength=1.8)

def save(fig, out, stem):
    for ext in ("pdf", "png"): fig.savefig(os.path.join(out, f"{stem}.{ext}"), dpi=300, bbox_inches="tight", pad_inches=0.04)
    plt.close(fig); print("wrote", stem)

NOTE = "% : share of messages delivered, shown when under 99%;  ✕ : under 50%, not drawn"

def groups_figure(S, out, stem, groups, kind="two", ylabel="publish → subscriber callback\nlatency (ms, log)", note=True):
    """groups: [(label, runs_of)]. One row of violin groups, as the RTAS latency figures."""
    fig, ax = plt.subplots(figsize=(7.1, 2.5)); gap = len(ARMS) + 1.6
    gain = []                                                    # the factor is drawn once, on the group where it is largest
    for gi, (lab, runs_of) in enumerate(groups):
        m = {}
        for a in ARMS:
            s_, dl = S.first(runs_of(a), kind)
            if s_ and dl >= (0 if a == "vine" else 99): m[a] = float(np.median(s_))
        o = [v for a, v in m.items() if a != "vine"]; gain.append(min(o) / m["vine"] if o and "vine" in m else 0)
    for gi, (lab, runs_of) in enumerate(groups): group(ax, S, gi * gap, runs_of, kind, arrow=gi == int(np.argmax(gain)))
    ax.set_yscale("log"); plain(ax); frame(ax)
    ax.set_xticks([gi * gap + (len(ARMS) - 1) / 2 for gi in range(len(groups))]); ax.set_xticklabels([g[0] for g in groups], fontsize=10.5)
    ax.set_xlim(-1.0, (len(groups) - 1) * gap + len(ARMS)); ax.set_ylabel(ylabel)
    lo, hi = ax.get_ylim(); ax.set_ylim(lo / 1.5, hi * 1.5)
    legend(fig, 0.02)
    if note: fig.text(0.5, -0.1, NOTE, ha="center", va="top", fontsize=7.5, color=INK2)
    fig.tight_layout(pad=0.3); save(fig, out, stem)

# ---------------------------------------------------------------- figures
def fig_size(S, out):
    """1:1, the server publishes and the Pi subscribes, by message size."""
    def runs(sz):
        return lambda arm: [f"{dd}/x2pi_vine_tcp_Array{sz}" for dd in ("vine4", "vine3", "vine2")] if arm == "vine" else [f"wired_ap/x2pi_{CFG[arm][0]}_Array{sz}"]
    groups_figure(S, out, "vine_eval_fig1_size", [("64 B", runs("64")), ("4 KB", runs("4k")), ("64 KB", runs("64k")), ("1 MB", runs("1m")), ("4 MB", runs("4m"))])

def fig_fanout(S, out):
    """One publisher on the server, S subscribers on the Pi, PointCloud2 1 MB at 10 Hz."""
    def runs(n):
        return lambda arm: [f"fan_vine/vine_tcp_PointCloud1m_n{n}"] if arm == "vine" else [f"fan/{CFG[arm][0]}_PointCloud1m_n{n}"]
    groups_figure(S, out, "vine_eval_fig2_fanout", [(f"S={n}", runs(n)) for n in (1, 2, 4, 8)])

def fig_topology(S, out):
    """Three topologies towards the Pi, one panel each, as the RTAS topology column."""
    def mn(t, hz, M, s):
        return lambda arm: [f"mn2/x2pi_vine_tcp_{t}_{hz}hz_m{M}_s{s}"] if arm == "vine" else [f"mn/x2pi_{CFG[arm][0]}_{t}_{hz}hz_m{M}_s{s}"]
    fan8 = lambda arm: ["fan_vine/vine_tcp_PointCloud1m_n8"] if arm == "vine" else [f"fan/{CFG[arm][0]}_PointCloud1m_n8"]
    panels = [("1:8  (1 MB)", fan8), ("8 topics × 4 subscribers  (1 KB)", mn("Array1k", 100, 8, 4)), ("4 topics × 4 subscribers  (1 MB)", mn("PointCloud1m", 10, 4, 4))]
    fig, axs = plt.subplots(3, 1, figsize=(3.5, 5.6))
    for ax, (title, runs_of) in zip(axs, panels):
        group(ax, S, 0, runs_of, step=1.3); ax.set_yscale("log"); plain(ax); frame(ax); ax.set_xticks([]); ax.set_xlim(-0.9, 4 * 1.3 + 0.9)
        lo, hi = ax.get_ylim(); ax.set_ylim(lo / 1.6, hi * 5); ax.text(0.02, 0.96, title, transform=ax.transAxes, va="top", ha="left", fontsize=10)
    fig.supylabel("publish → subscriber callback latency (ms, log)", fontsize=9.5, x=-0.03)
    legend(fig, 0.02, ncol=2); fig.text(0.5, -0.1, NOTE, ha="center", va="top", fontsize=7, color=INK2)
    fig.tight_layout(pad=0.3, h_pad=0.6); save(fig, out, "vine_eval_fig3_topology")

def pair_bars(ax, vals, labels=True):
    """vals: {arm: (light, dark)}; None = not delivered."""
    w = 0.36
    for i, arm in enumerate(ARMS):
        for k, (v, a) in enumerate(zip(vals.get(arm, (None, None)), (0.45, 1.0))):
            x = i + (k - 0.5) * w
            if v is None or v <= 0: ax.text(x, 0.02, "✕", transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=8, color=HUE[arm]); continue
            ax.bar(x, v, w * 0.94, color=HUE[arm], alpha=a, edgecolor="#55534f", linewidth=0.5, zorder=3)
    ax.set_yscale("log"); plain(ax); frame(ax); ax.set_xticks(range(len(ARMS)))
    ax.set_xticklabels([LABEL[a] for a in ARMS], rotation=30, ha="right", rotation_mode="anchor", fontsize=9)

def fig_resources(S, out):
    """CPU per message on the sending and the receiving host, 1 MB (lighter) and 4 MB (darker), server to Pi."""
    def val(arm, t, key):
        r = result([f"mn5_on/x2pi_vine_tcp_{t}_10hz_m1_s1"] if arm == "vine" else [f"mn5_base/x2pi_{CFG[arm][0]}_{t}_10hz_m1_s1"])
        return r[key] if r and (r.get("delivery_min_sub") or 0) >= 50 else None
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.7))
    for ax, key, title in zip(axs, ("pub_host_cpu_ms_per_msg", "sub_host_cpu_ms_per_msg"), ("(a) sending host (x86)", "(b) receiving host (Pi)")):
        pair_bars(ax, {a: (val(a, "PointCloud1m", key), val(a, "PointCloud4m", key)) for a in ARMS})
        ax.text(0.03, 0.95, title, transform=ax.transAxes, va="top", fontsize=10.5); lo, hi = ax.get_ylim(); ax.set_ylim(lo, hi * 2.5)
    axs[0].set_ylabel("CPU per message (ms, log)")
    fig.legend(handles=[Patch(facecolor="#b5b3ae", label="1 MB: lighter bar"), Patch(facecolor="#55534f", label="4 MB: darker bar")],
               frameon=False, ncol=2, loc="upper center", bbox_to_anchor=(0.5, 0.0), fontsize=9)
    fig.text(0.5, -0.09, "✕ : under 50% delivered", ha="center", va="top", fontsize=7.5, color=INK2)
    fig.tight_layout(pad=0.3, w_pad=1.4); save(fig, out, "vine_eval_fig4_resources")

def mh_runs(t, hz, M, h):
    return lambda arm: [f"mh_raw/{dd}/{c}_{t}_{hz}hz_m{M}_s2_h{h}" for dd in (("mh2", "mh1") if arm == "vine" else ("mh1",)) for c in CFG[arm]]

def fig_hosts(S, out):
    """One publishing host, 1 to 11 subscribing hosts (VMs), PointCloud2 1 MB at 10 Hz, two subscribers a host."""
    groups_figure(S, out, "vine_eval_fig5_hosts", [(f"{h} host" + ("s" if h > 1 else ""), mh_runs("PointCloud1m", 10, 2, h)) for h in (1, 2, 4, 8, 11)], kind="many")

def fig_hosts_resources(S, out):
    """What the publishing host pays per message with 1 (lighter) and 11 (darker) subscribing hosts."""
    def val(arm, h, key, sc):
        r = result([f"{dd}/{c}_PointCloud1m_10hz_m2_s2_h{h}" for dd in (("mh2", "mh1") if arm == "vine" else ("mh1",)) for c in CFG[arm]])
        return r[key] * sc if r and (r.get("delivery_min_reader") or 0) >= 50 else None
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.7))
    for ax, key, sc, title, yl in zip(axs, ("pub_host_cpu_ms_per_msg", "pub_wire_bytes_per_msg"), (1.0, 1e-6), ("(a) CPU", "(b) bytes sent"),
                                      ("publishing host CPU\nper message (ms, log)", "sent per message (MB, log)")):
        pair_bars(ax, {a: (val(a, 1, key, sc), val(a, 11, key, sc)) for a in ARMS})
        ax.text(0.03, 0.95, title, transform=ax.transAxes, va="top", fontsize=10.5); ax.set_ylabel(yl); lo, hi = ax.get_ylim(); ax.set_ylim(lo, hi * 2.5)
    fig.legend(handles=[Patch(facecolor="#b5b3ae", label="1 subscribing host: lighter bar"), Patch(facecolor="#55534f", label="11 subscribing hosts: darker bar")],
               frameon=False, ncol=2, loc="upper center", bbox_to_anchor=(0.5, 0.0), fontsize=9)
    fig.tight_layout(pad=0.3, w_pad=1.4); save(fig, out, "vine_eval_fig6_hosts_resources")

def fig_stages(S, out):
    """Where a 64 B message's time goes, server to Pi: sending host, wire, receiving host (stage medians)."""
    def vine(dd):
        o = json.load(open(f"{B}/{dd}/x2pi_vine_udp_Array64/vstage.json")); s, r = o["send"], o["recv"]; g = lambda x: x or 0
        return [g(s["call_to_publish"]) + g(s["publish_to_waking"]) + g(s["waking_to_thread"]) + g(s["thread_to_nic"]), g(o["between"]),
                g(r["nic_to_waking"]) + g(r["waking_to_place"]) + g(r["place_to_wake_sub"]) + g(o.get("direct_place")) + g(r["wake_sub_to_take"]) + g(r["take_to_callback"])]
    def other(cfg):
        o = json.load(open(f"{B}/vstage/x2pi_{cfg}_Array64/vstage.json")); return [o["send"]["send_total"], o["between"], o["recv"]["recv_total"]]
    rows = [("ROSE Vine", vine("vstage_on")), ("ROSE Vine 0.3", vine("vstage_off")), ("Cyclone DDS", other("cyclone_udp")), ("Fast DDS (UDP)", other("fastdds_udp"))]
    seg = [("sending host", "#8a93a3"), ("NIC, cable, NIC", "#c8102e"), ("receiving host", "#e6e1d8")]
    fig, ax = plt.subplots(figsize=(3.5, 3.3))
    for i, (name, v) in enumerate(rows):
        b = 0
        for (lab, c), x in zip(seg, v): ax.bar(i, x, 0.62, bottom=b, color=c, edgecolor="#55534f", linewidth=0.6, zorder=3); b += x
    ax.set_xticks(range(len(rows))); ax.set_xticklabels([r[0] for r in rows], rotation=30, ha="right", rotation_mode="anchor", fontsize=9)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    ax.yaxis.grid(True, color="#dcdad5", linewidth=0.7); ax.set_axisbelow(True); ax.set_ylabel("publish → callback time\nof a 64 B message (µs)")
    top = max(sum(r[1]) for r in rows); ax.set_ylim(0, top * 1.08)
    for k, (lab, key) in enumerate((("sending host", 0), ("wire", 1), ("receiving host", 2), ("total (µs)", None))):
        y = 1.36 - k * 0.09; ax.text(-0.14, y, lab, transform=ax.transAxes, ha="right", va="center", fontsize=8, color=RED if key == 1 else INK)
        for i, (_, v) in enumerate(rows):
            val = sum(v) if key is None else v[key]
            ax.text(i, y, f"{val:.0f}", transform=ax.get_xaxis_transform(), ha="center", va="center", fontsize=8,
                    color=HUE["vine"] if (i == 0 and key in (0, 2)) else (RED if key == 1 else INK), fontweight="bold" if (i == 0 and key in (0, 2)) else "normal")
    fig.legend(handles=[Patch(facecolor=c, edgecolor="#55534f", label=l) for l, c in seg], frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, 0.0), fontsize=8.5, columnspacing=1.0)
    fig.tight_layout(pad=0.3); save(fig, out, "vine_eval_fig7_stages")

def fig_links(S, out):
    """The two kinds of Vine link on large messages, and the UDP link before it sent and read runs of datagrams."""
    rows = [("mn5_off", "vine_udp", "UDP link, one datagram per call (vine-0.5)", "#a9c8ee"), ("mn5_on", "vine_udp", "UDP link, runs of datagrams (vine-0.6)", "#2a78d6"), ("mn5_on", "vine_tcp", "TCP link", "#154a8f")]
    conds = [("x2pi", "PointCloud1m", "1 MB"), ("x2pi", "PointCloud4m", "4 MB"), ("pi2x", "PointCloud1m", "1 MB"), ("pi2x", "PointCloud4m", "4 MB")]
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.5)); w = 0.26
    for ax, key, title in zip(axs, ("pub_host_cpu_ms_per_msg", "delivery_pct"), ("(a) sending host CPU per message (ms)", "(b) delivered (%)")):
        for ci, (d, t, _) in enumerate(conds):
            for ri, (dd, cfg, _, c) in enumerate(rows):
                r = result([f"{dd}/{d}_{cfg}_{t}_10hz_m1_s1"])
                if not r: continue
                x = ci + (ri - 1) * w; ax.bar(x, r[key], w * 0.94, color=c, edgecolor="#55534f", linewidth=0.5, zorder=3)
                if key == "delivery_pct" and r[key] < 99: ax.text(x, r[key] + 2, f"{r[key]:.0f}", ha="center", va="bottom", fontsize=8, color=RED, fontweight="bold")
        frame(ax); ax.set_xticks(range(4)); ax.set_xticklabels([c[2] for c in conds], fontsize=10); ax.axvline(1.5, color=EDGE, lw=0.7, ls=(0, (2, 2)))
        for xc, lab in ((0.25, "x86 → Pi"), (0.75, "Pi → x86")): ax.text(xc, -0.17, lab, transform=ax.transAxes, ha="center", va="top", fontsize=9.5, color=INK2)
        ax.set_title(title, fontsize=10, loc="left")
        if key == "delivery_pct": ax.set_ylim(0, 112)
    fig.legend(handles=[Patch(facecolor=c, edgecolor="#55534f", label=l) for _, _, l, c in rows], frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.05), fontsize=8.5, columnspacing=1.0)
    fig.tight_layout(pad=0.3, w_pad=1.4); save(fig, out, "vine_eval_fig8_links")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.dirname(os.path.abspath(__file__))); ap.add_argument("--data", default=B)
    ap.add_argument("--fresh", action="store_true"); a = ap.parse_args(); B = a.data
    os.makedirs(a.out, exist_ok=True); S = Samples(a.fresh)
    # fig_hosts and fig_hosts_resources (several subscribing hosts) are not drawn: the VM host ran a research
    # kernel when that data was taken and the data is discarded. They come back with new measurements.
    for f in (fig_size, fig_fanout, fig_topology, fig_resources, fig_stages, fig_links):
        try: f(S, a.out)
        except FileNotFoundError as e: print("skipped", f.__name__, "-", e.filename)
    S.save()
