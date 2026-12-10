"""Re-run the synthetic two-axis gust and plot the scored sling angle."""

import argparse
import math
import sys
from pathlib import Path

import matplotlib as mpl
from matplotlib import font_manager
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

HERE = Path(__file__).resolve().parent
LIB = HERE / "lib"
sys.path.insert(0, str(LIB))
import fast_validation as validation


def plot_gust(output):
    source = validation.APP.read_text(encoding="utf-8")
    cal = validation.calibration(validation.FIXTURES[0])
    curves = {}
    for mode in ("off", "fast", "guarded"):
        points = []
        def record(time, angle):
            if time <= 8:
                points.append((time, angle))

        result = validation.hover_stress("gust", mode, source, cal, record=record)
        peak = max(points, key=lambda point: point[1])
        if not math.isclose(peak[1], result["peak_angle_deg"], rel_tol=1e-10):
            raise ValueError(f"{mode} peak fell outside the plotted time window")
        curves[mode] = (points, peak)
        print(f"{mode}: {peak[1]:.6f} deg at {peak[0]:.2f} s")

    fonts = {font.name for font in font_manager.fontManager.ttflist}
    font = next((name for name in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "PingFang SC")
                 if name in fonts), None)
    zh = bool(font)
    styles = {
        "off": ("关闭" if zh else "Off", "#455260", (0, (6, 3))),
        "fast": ("快速模式" if zh else "Fast", "#00747B", "-"),
        "guarded": ("阵风保护" if zh else "Gust guard", "#AC315D", (0, (4, 2))),
    }
    with mpl.rc_context({"font.family": font or "DejaVu Sans", "axes.unicode_minus": False}):
        fig = Figure(figsize=(9.8, 4.6), facecolor="white")
        FigureCanvasAgg(fig)
        ax = fig.add_axes([.092, .155, .872, .56])
        fig.text(.091, .918, "单次斜向阵风下的吊物摆角" if zh else "Sling angle after an oblique gust",
                 fontsize=19, weight="bold", color="#182735")
        fig.text(.091, .835, "模拟飞控接口与两轴合成模型，3 kg 吊重，2 m 吊绳。阴影为 0.96 s 半正弦阵风。"
                 if zh else "Mock flight interfaces, synthetic two-axis model, 3 kg load and 2 m sling. Shading shows the 0.96 s half-sine gust.",
                 fontsize=10, color="#4B5C69")
        ax.axvspan(0, .96, color="#E7F1EF")
        for mode, (points, peak) in curves.items():
            name, color, style = styles[mode]
            ts, angles = zip(*points)
            peak_label = "峰值" if zh else "peak"
            label = f"{name}  {peak_label} {peak[1]:.3f}°"
            ax.plot(ts, angles, color=color, linestyle=style, linewidth=2.0, label=label)
            ax.plot(*peak, marker="o", markersize=4, color=color)
        ax.legend(loc="lower left", bbox_to_anchor=(-.01, 1.003), frameon=False,
                  ncol=3, fontsize=10.2, borderaxespad=0, columnspacing=1.9)
        ax.set(xlim=(0, 8), ylim=(0, 1.10 * max(p[1] for _, p in curves.values())),
               xlabel="阵风开始后的时间（s）" if zh else "Time since gust onset (s)",
               ylabel="合成摆角（°）" if zh else "Resultant angle (°)")
        ax.grid(axis="y", color="#CBD4D8", linewidth=.65)
        ax.tick_params(colors="#4B5C69", direction="out", length=3)
        for spine in ("top", "right"):
            ax.spines[spine].set_visible(False)
        for spine in ("left", "bottom"):
            ax.spines[spine].set_color("#AAB6BD")
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=155, format="png", facecolor="white")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "results" / "gust.png")
    plot_gust(parser.parse_args().out)
