"""Assemble the standalone Lua applet and optionally the distribution archives."""

import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "simulation"
APPLET = "APM/scripts/heli_sling.lua"


def assemble():
    source = (ROOT / "heli_sling.lua").read_text(encoding="utf-8").replace(
        "-- Install helper modules in APM/scripts/modules. See README_zh.md before enabling.",
        "-- Standalone SD-card applet. See README_zh.md for calibration and RC switch setup.",
    )
    for name, module in (("mass", "heli_sling_mass"), ("damping", "heli_sling_damp")):
        declaration = f'local {name} = require("{module}")'
        if source.count(declaration) != 1:
            raise ValueError(f"Expected exactly one import of {module}")
        body = (ROOT / f"{module}.lua").read_text(encoding="utf-8").rstrip()
        source = source.replace(declaration, f"local {name} = (function()\n{body}\nend)()")
    destination = ROOT / APPLET
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(source, encoding="utf-8", newline="\n")


def archive(destination, members):
    temporary = destination.with_suffix(".zip.tmp")
    with ZipFile(temporary, "w", ZIP_DEFLATED) as output:
        for name, path in members.items():
            output.write(path, name)
    with ZipFile(temporary) as output:
        if output.testzip() is not None:
            raise ValueError(f"Archive CRC failed for {destination.name}")
        for name, path in members.items():
            if output.read(name) != path.read_bytes():
                raise ValueError(f"Archive content differs from {path}")
    temporary.replace(destination)


def create_archives():
    dist = ROOT / "dist"
    dist.mkdir(exist_ok=True)
    flight = (APPLET, "LICENSE", "README_zh.md", "fit_phase.py", "fit_hover_model.py")
    archive(dist / "H7_Heli_Sling.zip", {name: ROOT / name for name in flight})

    simulation = (
        "README_zh.md", "run_sim.py", "plot_sim.py", "plot_gust.py",
        "results/gust.png", "results/swing.png", "results/timeseries.csv", "results/summary.json",
        "results/fast_validation_revised.json", "results/fast_validation_sealed.json",
        "results/fast_validation_stress.json", "lib/mocks.lua",
        "lib/closed_loop_synthetic.py", "lib/fast_validation.py",
        "lib/spatial_holdout/validate.py", "lib/spatial_holdout/speed_lag.py",
        "lib/spatial_holdout/baseline.lua", "lib/spatial_holdout/result.json",
        "lib/spatial_holdout/speed_lag.json",
    )
    members = {name: SIM / name for name in simulation}
    members.update({
        APPLET: ROOT / APPLET,
        "LICENSE": ROOT / "LICENSE",
        "lib/heli_sling_damp.lua": ROOT / "heli_sling_damp.lua",
        "lib/heli_sling_mass.lua": ROOT / "heli_sling_mass.lua",
    })
    archive(dist / "Heli_Sling_Simulation.zip", members)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", action="store_true", help="also build both release ZIPs in dist/")
    args = parser.parse_args()
    assemble()
    if args.archive:
        create_archives()
