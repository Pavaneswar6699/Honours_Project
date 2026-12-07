#!/usr/bin/env python3
"""Record videos of SILS flights in Gazebo: the unchanged mission node, flown exactly as in the SILS campaign.

Usage (host, project root; container uav_px4, display :0):
    python3 experiments/video/record_flights.py --vehicle quadrotor -n 2
    python3 experiments/video/record_flights.py --vehicle fixedwing -n 2
Output: ~/px4_work/videos/sils_<vehicle>_runNN.mp4 (H.264, real time), and the usual run logs in
logs/sils/video_<vehicle>/ (a normal SILS run; it is not part of any campaign batch).

How: run_batch.run_once() with SITL_GUI=1 (Gazebo window) on /root/honours_worlds/video.sdf = PX4's default.sdf with
the side panel removed (same physics). The GUI camera follows the vehicle (/gui/follow service) and ffmpeg captures
the Gazebo window (x11grab -window_id; capturing the whole screen gives black frames under Wayland).
"""
import argparse
import os
import re
import subprocess
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "experiments", "sils"))
sys.path.insert(0, os.path.join(ROOT, "navigation"))
import run_batch as rb  # noqa: E402

WORLD = "/root/honours_worlds/video.sdf"
OUT = os.path.expanduser("~/px4_work/videos")
SCEN = {"quadrotor": "experiments/sils/scenarios/quad_square.json",
        "fixedwing": "experiments/sils/scenarios/fw_rectangle.json"}
MODEL = {"quadrotor": "x500_0", "fixedwing": "rc_cessna_0"}
# camera offset from the vehicle, world frame [m]: behind/left and above
OFFSET = {"quadrotor": (-5.5, -5.5, 3.5), "fixedwing": (-45.0, -45.0, 25.0)}
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def gz(args, timeout=10):
    return subprocess.run(["docker", "exec", rb.CONT, "gz"] + args, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, timeout=timeout).stdout


def gui_window(timeout=120):
    t0 = time.time()
    while time.time() - t0 < timeout:
        tree = subprocess.run(["xwininfo", "-root", "-tree"], stdout=subprocess.PIPE, text=True).stdout
        m = re.search(r"(0x[0-9a-f]+) \"Gazebo Sim\": \(\"gz-sim-gui\" \"Gazebo GUI\"\)\s+(\d+)x(\d+)", tree)
        if m:
            return m.group(1), int(m.group(2)), int(m.group(3))
        time.sleep(1)
    raise RuntimeError("Gazebo window not found")


class Recorder:
    def __init__(self, vehicle, path, caption):
        self.vehicle, self.path, self.caption = vehicle, path, caption
        self.proc = None
        self.thread = threading.Thread(target=self._start, daemon=True)

    def _start(self):
        # wait for the GUI, then for the vehicle to exist in Gazebo, then follow it
        wid, w, h = gui_window()
        t0 = time.time()
        while time.time() - t0 < 120 and MODEL[self.vehicle] not in gz(["model", "--list"]):
            time.sleep(1)
        time.sleep(3)
        x, y, z = OFFSET[self.vehicle]
        gz(["service", "-s", "/gui/follow/offset", "--reqtype", "gz.msgs.Vector3d", "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000", "--req", f"x: {x}, y: {y}, z: {z}"])
        gz(["service", "-s", "/gui/follow", "--reqtype", "gz.msgs.StringMsg", "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000", "--req", f'data: "{MODEL[self.vehicle]}"'])
        top = 50  # skip the window's title/menu bar
        ch = (h - top) // 2 * 2
        cw = w // 2 * 2
        text = self.caption.replace(":", r"\:")
        vf = (f"crop={cw}:{ch}:0:{top},drawtext=fontfile={FONT}:text='{text}':x=12:y=12:fontsize=22:"
              f"fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=8,"
              f"drawtext=fontfile={FONT}:text='%{{pts\\:hms}}':x=w-tw-12:y=12:fontsize=22:fontcolor=white:"
              f"box=1:boxcolor=black@0.55:boxborderw=8")
        self.proc = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "x11grab", "-framerate", "30",
                                      "-window_id", wid, "-i", os.environ.get("DISPLAY", ":0"), "-vf", vf,
                                      "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p",
                                      self.path], stdin=subprocess.PIPE)
        print(f"[video] recording {self.path}", flush=True)

    def stop(self):
        if self.proc and self.proc.poll() is None:
            try:
                self.proc.communicate(b"q", timeout=20)
            except Exception:
                self.proc.kill()
            print(f"[video] saved {self.path}", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--vehicle", choices=list(SCEN), required=True)
    ap.add_argument("-n", type=int, default=2)
    a = ap.parse_args()
    os.environ["SITL_GUI"] = "1"
    os.makedirs(OUT, exist_ok=True)
    original_stop = rb.stop_sitl
    for i in range(1, a.n + 1):
        path = os.path.join(OUT, f"sils_{a.vehicle}_run{i:02d}.mp4")
        name = {"quadrotor": "Quadrotor (x500), 10 m square, 4 waypoints",
                "fixedwing": "Fixed-wing (rc_cessna), 300 x 200 m rectangle"}[a.vehicle]
        rec = Recorder(a.vehicle, path, f"SILS: PX4 v1.15.4 + Gazebo + ROS 2 | {name} | run {i}")
        started = {"sitl": False}

        def stop_hook(rec=rec, started=started):
            # run_once() calls stop_sitl() before starting SITL and again when the run ends
            if started["sitl"]:
                rec.stop()
            started["sitl"] = True
            original_stop()

        rb.stop_sitl = stop_hook
        rec.thread.start()
        print(f"=== {a.vehicle} video run {i}/{a.n} ===", flush=True)
        tag, ok = rb.run_once(a.vehicle, SCEN[a.vehicle], f"video_{a.vehicle}", i, world_file=WORLD)
        rec.stop()
        row = rb.row_from(tag, ok, f"video_{a.vehicle}")
        print({k: row[k] for k in ("run", "completed", "waypoints_reached", "mission_time_s")} if row else
              "no CSV written", flush=True)
    rb.stop_sitl = original_stop


if __name__ == "__main__":
    main()
