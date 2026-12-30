"""The guide must say what the code does."""
import re

import pytest

from sumo import entry, match, ros, sim
from sumo.robot import HOLD, LARGEST, ROBOT
from sumo.sensors import CAMERA, POINTS, SCAN, SENSORS

DOCS = {p.name: p.read_text() for p in [sim.ROOT / "README.md", *(sim.ROOT / "docs").glob("*.md")]}
R = sim.RULES
FACTS = {
    "1-robot.md": [f"{x:g} Nm" for x in (ROBOT.torque_drive_nm[0], ROBOT.torque_brake_nm[0], ROBOT.torque_brake_nm[2])]
    + [f"{ROBOT.speed_full_torque_rad_s[0]} rad/s (calf {ROBOT.speed_full_torque_rad_s[2]})",
       f"{ROBOT.speed_max_rad_s[0]} rad/s (calf {ROBOT.speed_max_rad_s[2]})", f"{ROBOT.lidar['pitch_rad']} rad",
       ", ".join(map(str, ROBOT.stand[:3])), f"{ROBOT.camera['width_view_deg']:g} degrees wide",
       "[0.28945, 0, -0.046825]"],
    "2-topics.md": [*(f"`{t}`" for t in ros.TOPICS), f"{POINTS:,} per message", f"| {SCAN} |", f"{CAMERA['rate_hz']:g} Hz",
                    f"{ros.POINT.itemsize} bytes", f"0 to {LARGEST[3]:g}", f"0 to {LARGEST[4]:g}",
                    f"{1 / R['timestep']:.0f} times a second", f"within {1000 * match.STEP_LIMIT:.0f} ms",
                    f"{match.MAX_MISSES} misses in a row", f"kp {HOLD[0, 3]:g}, kd {HOLD[0, 4]:g}"],
    "3-rules.md": [f"radius {R['ring_radius']} m", f"{R['ring_height']} m high", f"{R['wall_distance']} m from the centre",
                   f"{R['wall_height']} m high", f"at most **{R['round_seconds'] / 60:.0f} minutes**", f"{ROBOT.start_distance_m} m from the centre",
                   f"{R['down_seconds']:.0f} seconds in a row", f"Less than {100 * R['tie']:.0f} cm", f"up to {match.SUDDEN_DEATH} sudden-death",
                   f"misses {match.MAX_MISSES} commands", f"{ROBOT.body_friction} for the bodies", *(n for n, _, _ in sim.STARTS)],
    "4-match.md": [f"steps of {R['timestep']} s", f"{1 / sim.CONTROL_DT:.0f} times per simulated second", f"| {match.START_LIMIT:.0f} s |",
                   f"| {match.FIRST_LIMIT:.0f} s |", f"| {match.STEP_LIMIT} s |", f"| {match.ROUND_BUDGET:.0f} s, so 10 ms"],
    "5-entry.md": [*(f"\n{f}: " for f in entry.FIELDS), f"{entry.MAX_ZIP >> 20} MB", f"{entry.MAX_UNPACKED >> 20} MB unpacked",
                   f"{entry.MAX_FILES} files"],
    "6-setup.md": ["to 20 (robot 1) or 21 (robot 2)"],
}


@pytest.mark.parametrize("page", FACTS)
def test_numbers_in_the_guide(page):
    missing = [f for f in FACTS[page] if f not in DOCS[page]]
    assert not missing


def test_links_lead_somewhere():
    for name, text in DOCS.items():
        base = sim.ROOT if name == "README.md" else sim.ROOT / "docs"
        for link in re.findall(r"\]\((?!http)([^)#]*)(?:#[^)]*)?\)", text):
            assert not link or (base / link).exists(), f"{name}: {link}"


def test_the_yaml_in_the_guide_is_valid():
    block = re.search(r"```yaml\n(.*?)```", DOCS["5-entry.md"], re.S)[1]
    assert set(entry.read_yaml(block.encode())) == set(entry.FIELDS)


def test_the_first_domains():
    import re as r
    assert r.search(r"^DOMAINS = range\(20, ", (sim.ROOT / "sumo/ros.py").read_text(), r.M)


def test_budget_and_sensor_list():
    assert match.ROUND_BUDGET / sim.MAX_STEPS == pytest.approx(0.010)
    assert {n for t in ros.TOPICS.values() for n in t} == set(SENSORS)
