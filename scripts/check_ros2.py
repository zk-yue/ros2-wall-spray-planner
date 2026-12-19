#!/usr/bin/env python3
"""Build, verify, scan and plan in a separate local ROS domain without a display."""

import csv
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ROS = str(ROOT / "scripts/ros2")


def check():
    os.chdir(ROOT)
    os.environ.update(
        ROS_DOMAIN_ID="79", GAZEBO_MASTER_URI="http://127.0.0.1:11479", OMP_NUM_THREADS="1"
    )
    subprocess.run([ROS, "build"], check=True)
    base = ROOT / "outputs/ros2"
    base.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="check-", dir=base))
    print(f"Results: {out}", flush=True)
    log = out / "simulation.log"
    cloud = out / "room.pcd"
    with log.open("w") as stream:
        sim = subprocess.Popen(
            [
                ROS,
                "launch",
                "wall_sim",
                "room.launch.py",
                "gui:=false",
                "rviz:=false",
                "camera:=false",
            ],
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            # Wait for successful spawning and controller activation, including on slow hosts.
            deadline = time.monotonic() + 120
            while time.monotonic() < deadline:
                status = log.read_text(errors="replace")
                if sim.poll() is not None or "process has died" in status:
                    raise RuntimeError(f"Bringup failed. See {log}")
                if (
                    "spawner-" in status
                    and "gripper_controller" in status
                    and "activate successful" in status
                ):
                    break
                time.sleep(0.5)
            else:
                raise TimeoutError(f"Controllers did not start. See {log}")
            report = subprocess.check_output([ROS, "run", "wall_sim", "verify"], timeout=110)
            (out / "verification.json").write_bytes(report)
            print(report.decode(), flush=True)
            subprocess.run(
                [ROS, "run", "wall_sim", "capture", "--output", str(cloud)], check=True, timeout=105
            )
        finally:
            if sim.poll() is None:
                sim.send_signal(signal.SIGINT)
                try:
                    sim.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(sim.pid, signal.SIGKILL)
                    sim.wait()
                    raise
    if sim.returncode or "process has died" in log.read_text(errors="replace"):
        raise RuntimeError(f"Simulation exited abnormally. See {log}")
    plan = out / "plan"
    subprocess.run(
        [
            sys.executable,
            "-m",
            "wall_point_cloud",
            "run",
            "--input",
            str(cloud),
            "-o",
            str(plan),
            "--gif",
        ],
        check=True,
    )
    summary = json.loads((plan / "summary.json").read_text())
    with (plan / "path.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    cells = {(row["row"], row["col"]) for row in rows}
    transfers = sum(int(row["transfer"]) for row in rows)
    if (
        not rows
        or len(rows) != len(cells)
        or len(rows) != summary["targets"]
        or transfers != summary["transfers"]
    ):
        raise ValueError("Path and coverage summary disagree")
    print(f"Verified {len(rows)} unique cells. Preview: {plan / 'coverage.gif'}")


if __name__ == "__main__":
    check()
