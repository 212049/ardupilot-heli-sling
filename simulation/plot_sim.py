"""Measure and plot sling-angle transients from the simulation's sampled truth."""

from collections import defaultdict
from math import fsum, sqrt

import matplotlib as mpl
from matplotlib import font_manager
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D


def angle_metrics(points):
    """Use sampled truth for RMS and the final persistent entry into ±1 degree."""
    points = sorted((t, a) for t, a in points if t >= 0)
    stats = {}
    for start, end in ((0, 8), (8, 24), (0, 24)):
        window = [a for t, a in points if start <= t < end]
        if not window:
            raise ValueError(f"No angle samples in the {start} to {end} s window")
        stats[f"rms_deg_{start}_to_{end}"] = sqrt(fsum(a * a for a in window) / len(window))

    # The last excursion determines settling, including any subsequent rebound.
    # Estimate entry by linear interpolation of adjacent 40 ms angle samples.
    entry = points[0][0]
    for index in range(len(points) - 1, -1, -1):
        time, angle = points[index]
        if abs(angle) > 1:
            if index == len(points) - 1:
                entry = None
            else:
                next_time, next_angle = points[index + 1]
                boundary = 1 if angle > 0 else -1
                entry = time + (next_time - time) * (boundary - angle) / (next_angle - angle)
            break
    if entry is not None and points[-1][0] - entry < 2:
        entry = None
    stats["settle_1deg_s"] = entry
    return stats


def plot_comparison(rows, output_png):
    """Plot early transients plus the full-record settling metric as a PNG."""
    samples = defaultdict(list)
    for row in rows:
        t = float(row["t_s"])
        if 0 <= t:
            samples[row["case"], row["mode"]].append((t, float(row["angle_deg"])))

    cases = ("nominal", "heavy", "lagged")
    modes = ("off", "fixed", "adaptive", "fast", "guarded")
    styles = {
        "off": {"color": "#455260", "linestyle": (0, (5, 3)), "linewidth": 1.65},
        "fixed": {"color": "#BC5512", "linestyle": (0, (2, 2)), "linewidth": 2.0},
        "adaptive": {"color": "#7452A5", "linestyle": "-.", "linewidth": 1.65},
        "fast": {"color": "#00747B", "linestyle": "-", "linewidth": 2.05},
        "guarded": {"color": "#AC315D", "linestyle": (0, (4, 2)), "linewidth": 2.0},
    }
    fonts = {font.name for font in font_manager.fontManager.ttflist}
    chinese_font = next(
        (name for name in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "PingFang SC")
         if name in fonts), None,
    )
    zh = chinese_font is not None
    case_labels = (
        ("3 kg  ·  标定响应", "5 kg  ·  标定响应", "3 kg  ·  挂载后旋翼响应变慢") if zh else
        ("3 kg  ·  Calibrated response", "5 kg  ·  Calibrated response",
         "3 kg  ·  Rotor response slower under load")
    )
    mode_labels = (("关闭", "固定增益", "原自适应", "快速模式", "阵风保护") if zh
                   else ("Off", "Fixed gain", "Adaptive", "Fast mode", "Gust guard"))
    max_angle = 0.0
    metrics = {}
    for case in cases:
        for mode in modes:
            points = samples[case, mode]
            points.sort()
            metrics[case, mode] = angle_metrics(points)
            max_angle = max(max_angle, max(abs(angle) for t, angle in points if t <= 12))

    with mpl.rc_context({"font.family": chinese_font or "DejaVu Sans", "axes.unicode_minus": False}):
        fig = Figure(figsize=(13.3, 8.0), facecolor="white")
        FigureCanvasAgg(fig)
        grid = fig.add_gridspec(3, 2, width_ratios=(1.58, 1), left=.076, right=.982,
                                top=.775, bottom=.085, wspace=.10, hspace=.50)
        ink, grey = "#182735", "#4B5C69"
        fig.text(.076, .953, "直升机吊载消摆仿真（模拟飞控接口与合成吊摆模型）" if zh
                 else "Sling-load simulation with mock flight interfaces and a synthetic plant",
                 color=ink, fontsize=23, weight="bold", va="center")
        fig.text(.076, .904,
                 "曲线为释放后前 12 s 的摆角，阴影标出 ±1°。稳定时间取最终进入该区间且保持至少 2 s 的时刻。"
                 if zh else "First 12 s after release. Settling requires the angle to stay within the shaded ±1° band to the end, for at least 2 s.",
                 color=grey, fontsize=11, va="center")
        legend_handles = [Line2D([], [], **styles[m]) for m in modes]
        fig.legend(legend_handles, mode_labels, loc="center left", bbox_to_anchor=(.070, .853),
                   frameon=False, ncol=5, fontsize=10.5, handlelength=2.8, columnspacing=2.5)
        ylimit = max(1, max_angle * 1.10)
        for i, case in enumerate(cases):
            ax = fig.add_subplot(grid[i, 0])
            ax.axhspan(-1, 1, color="#E7F1EF", zorder=0)
            ax.axhline(0, color="#A2AFB6", linewidth=.8, zorder=1)
            for mode in modes:
                times, angles = zip(*samples[case, mode])
                ax.plot(times, angles, **styles[mode])
            ax.set(xlim=(0, 12), ylim=(-ylimit, ylimit), xticks=range(0, 13, 2))
            ax.set_title(case_labels[i], loc="left", fontsize=12.3, weight="bold", color=ink, pad=6)
            ax.set_ylabel("摆角（°）" if zh else "Angle (°)", fontsize=9.5, color=grey)
            ax.grid(axis="y", color="#CBD4D8", linewidth=.55)
            ax.tick_params(labelsize=8.7, colors=grey, length=3, width=.6)
            for spine in ("left", "bottom"):
                ax.spines[spine].set_color("#AAB6BD")
            for spine in ("top", "right"):
                ax.spines[spine].set_visible(False)
            if i == 2:
                ax.set_xlabel("扰动后时间（s）" if zh else "Time after disturbance (s)", color=grey)
            else:
                ax.tick_params(labelbottom=False)

            summary = fig.add_subplot(grid[i, 1])
            summary.set_axis_off()
            headers = (("控制模式", "0–8 s\nRMS (°)", "0–24 s\nRMS (°)", "稳定时间\n(s)") if zh
                       else ("Mode", "0–8 s\nRMS (°)", "0–24 s\nRMS (°)", "Settling\n(s)"))
            for j, heading in enumerate(headers):
                summary.text((.00, .43, .71, .98)[j], 1.025, heading, transform=summary.transAxes,
                             ha="left" if j == 0 else "right", va="bottom", fontsize=9, color=grey)
            for j, mode in enumerate(modes):
                y = .83 - .195 * j
                summary.text(0, y, mode_labels[j], transform=summary.transAxes, color=styles[mode]["color"],
                             fontsize=10, va="center")
                record = metrics[case, mode]
                settle = record["settle_1deg_s"]
                values = (f"{record['rms_deg_0_to_8']:.3f}", f"{record['rms_deg_0_to_24']:.3f}",
                          "—" if settle is None else f"{settle:.2f}")
                for x, value in zip((.43, .71, .98), values):
                    summary.text(x, y, value, transform=summary.transAxes, color=ink,
                                 fontsize=11, ha="right", va="center")
        fig.savefig(output_png, dpi=155, format="png", facecolor="white")
