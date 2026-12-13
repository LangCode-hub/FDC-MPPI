#!/usr/bin/env python3
"""Headless FDC-MPPI navigation demo.

Starts the four processes of the upstream README (Gazebo + GO2, laser_to_costmap,
FR-MHE, junior_ctrl), drives the controller's keyboard interface through a pipe
('2' = FixedStand, '4' = Trotting with MPPI navigation), records the GO2 base pose
from /gazebo/model_states and prints a PASS/FAIL line:

  PASS = the controller reports "already reach it" (within 0.42 m of the goal
         (5.1, 2.0)), the base never drops below 0.15 m (no fall) and its centre
         never enters one of the four box obstacles of earth.world.
"""
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Float32MultiArray

WS = "/home/fdc/FDC-MPPI"
LAUNCH = "/opt/fdc_demo/fdc_mppi_headless.launch"
GOAL = (5.1, 2.0)
# (cx, cy, yaw, length, width) of the box obstacles in earth.world.
BOXES = [
    (3.65, 1.15, 0.4, 1.5, 0.48),
    (2.05, 0.9, 0.0, 1.5, 0.48),
    (3.2, -0.55, 0.1, 1.5, 0.48),
    (4.8, -0.05, 0.5, 1.5, 0.48),
]
NAV_TIMEOUT = float(os.environ.get("DEMO_TIMEOUT", "600"))
DISTURBANCE = os.environ.get("DEMO_DISTURBANCE", "0") == "1"
# Physics step of earth.world (upstream: 0.0002 s at 5000 Hz). The demo default uses a
# copy of the world with a 1 ms step (rate 1000 Hz); DEMO_PHYSICS_STEP= (empty) keeps
# the upstream world unchanged.
PHYSICS_STEP = os.environ.get("DEMO_PHYSICS_STEP", "0.001")
WORLD = os.path.join(WS, "src/unitree_ros/unitree_gazebo/worlds/earth.world")


def world_file(out_dir):
    if not PHYSICS_STEP:
        return WORLD
    step = float(PHYSICS_STEP)
    with open(WORLD) as f:
        text = f.read()
    text = text.replace("<max_step_size>0.0002</max_step_size>",
                        f"<max_step_size>{step}</max_step_size>")
    text = text.replace("<real_time_update_rate>5000</real_time_update_rate>",
                        f"<real_time_update_rate>{round(1.0 / step)}</real_time_update_rate>")
    path = os.path.join(out_dir, "earth_demo.world")
    with open(path, "w") as f:
        f.write(text)
    return path


def box_clearance(x, y):
    """Signed distance from (x, y) to the nearest box obstacle (negative inside)."""
    best = float("inf")
    for cx, cy, yaw, length, width in BOXES:
        dx, dy = x - cx, y - cy
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        qx, qy = abs(lx) - length / 2, abs(ly) - width / 2
        outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
        inside = min(max(qx, qy), 0.0)
        best = min(best, outside + inside)
    return best


class Recorder:
    """Keeps the latest GO2 base pose and trajectory statistics."""

    def __init__(self, csv_path):
        self.lock = threading.Lock()
        self.pose = None
        self.min_z = float("inf")
        self.min_clear = float("inf")
        self.path_len = 0.0
        self.recording = False
        self.mu = None
        self.mu_count = 0
        self.csv = open(csv_path, "w")
        self.closed = False
        self.csv.write("sim_time,x,y,z,clearance\n")
        self.last_write = 0.0
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.cb_states, queue_size=1)
        rospy.Subscriber("/robot/mu_estimation", Float32MultiArray, self.cb_mu, queue_size=1)

    def cb_mu(self, msg):
        with self.lock:
            self.mu = list(msg.data)
            self.mu_count += 1

    def cb_states(self, msg):
        if "go2_gazebo" not in msg.name:
            return
        p = msg.pose[msg.name.index("go2_gazebo")].position
        with self.lock:
            if self.recording:
                if self.pose is not None:
                    self.path_len += math.hypot(p.x - self.pose[0], p.y - self.pose[1])
                self.min_z = min(self.min_z, p.z)
                clear = box_clearance(p.x, p.y)
                self.min_clear = min(self.min_clear, clear)
                t = rospy.get_time()
                if not self.closed and t - self.last_write >= 0.1:
                    self.csv.write(f"{t:.2f},{p.x:.3f},{p.y:.3f},{p.z:.3f},{clear:.3f}\n")
                    self.last_write = t
            self.pose = (p.x, p.y, p.z)


def start(cmd, log_path, **kw):
    log = open(log_path, "w")
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True, **kw)


def stop(proc):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=15)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def wait_for(cond, timeout, step=0.5):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return False


def fmt(pose):
    return "(" + ", ".join(f"{v:.2f}" for v in pose) + ")"


def main():
    out_dir = os.environ.get("DEMO_OUTPUT_DIR") or tempfile.mkdtemp(prefix="fdc_mppi_demo_")
    os.makedirs(out_dir, exist_ok=True)
    print(f"[demo] output directory: {out_dir}", flush=True)
    procs = []
    result = False
    try:
        world = world_file(out_dir)
        procs.append(start(["roslaunch", LAUNCH, f"world_file:={world}"],
                           os.path.join(out_dir, "gazebo.log")))
        print(f"[demo] starting Gazebo headless ({os.path.basename(world)}, physics step "
              f"{PHYSICS_STEP or '0.0002 (upstream)'} s) and spawning the GO2 ...", flush=True)
        time.sleep(5)
        rospy.init_node("fdc_demo_monitor", anonymous=True, disable_signals=True)
        rec = Recorder(os.path.join(out_dir, "trajectory.csv"))
        if not wait_for(lambda: rec.pose is not None, 120):
            print("[demo] GO2 model never appeared in /gazebo/model_states")
            return False
        time.sleep(8)  # let the controller spawner load the 12 joint controllers
        print(f"[demo] GO2 spawned, base at {fmt(rec.pose)}", flush=True)

        procs.append(start(["rosrun", "go2_costmap_demo", "laser_to_costmap"],
                           os.path.join(out_dir, "laser_to_costmap.log")))
        procs.append(start([sys.executable,
                            os.path.join(WS, "src/fr_mhe_estimation/src/fr_mhe_node.py")],
                           os.path.join(out_dir, "fr_mhe.log")))
        time.sleep(3)

        ctrl_log_path = os.path.join(out_dir, "junior_ctrl.log")
        ctrl = subprocess.Popen([os.path.join(WS, "devel/lib/unitree_guide/junior_ctrl")],
                                stdin=subprocess.PIPE, stdout=open(ctrl_log_path, "w"),
                                stderr=subprocess.STDOUT, start_new_session=True, cwd=out_dir)
        procs.append(ctrl)
        time.sleep(4)

        def key(k):
            ctrl.stdin.write(k.encode())
            ctrl.stdin.flush()

        print("[demo] key '2': Passive -> FixedStand", flush=True)
        key("2")
        time.sleep(6)
        print(f"[demo] standing, base at {fmt(rec.pose)}", flush=True)
        with rec.lock:
            rec.recording = True
        print("[demo] key '4': FixedStand -> Trotting with FDC-MPPI navigation to (5.1, 2.0)",
              flush=True)
        key("4")
        t0 = time.time()
        sim0 = rospy.get_time()
        pushed = False
        reached = False
        text = ""
        last_print = 0
        progress = (rec.pose[0], rec.pose[1], sim0)
        mu_at_goal = None
        while time.time() - t0 < NAV_TIMEOUT:
            time.sleep(1.0)
            elapsed = time.time() - t0
            if DISTURBANCE and not pushed and elapsed > 8:
                print("[demo] key '3': applying the 30 N disturbance for 2.5 s", flush=True)
                key("3")
                pushed = True
            with open(ctrl_log_path, errors="replace") as f:
                text = f.read()
            if "already reach it" in text:
                reached = True
                mu_at_goal = rec.mu
                break
            if "Switched from trotting to passive" in text:
                print("[demo] controller safety check tripped (body tilted > 60 deg): "
                      "trotting -> passive")
                break
            sim_now = rospy.get_time()
            if math.hypot(rec.pose[0] - progress[0], rec.pose[1] - progress[1]) > 0.1:
                progress = (rec.pose[0], rec.pose[1], sim_now)
            elif sim_now - progress[2] > 20.0:
                print("[demo] no progress for 20 s of simulated time: robot stuck")
                break
            if ctrl.poll() is not None:
                print("[demo] junior_ctrl exited early")
                break
            if rec.pose[2] < 0.12:
                print(f"[demo] base dropped to z={rec.pose[2]:.2f}: robot fell")
                break
            if elapsed - last_print >= 10:
                last_print = elapsed
                print(f"[demo] t={elapsed:5.0f}s sim={rospy.get_time() - sim0:5.1f}s "
                      f"base at {fmt(rec.pose)}, distance to goal "
                      f"{math.hypot(rec.pose[0] - GOAL[0], rec.pose[1] - GOAL[1]):.2f} m",
                      flush=True)
        wall = time.time() - t0
        sim = rospy.get_time() - sim0
        time.sleep(2)
        with rec.lock:
            x, y, z = rec.pose
            dist = math.hypot(x - GOAL[0], y - GOAL[1])
            n_cmd = len(re.findall(r"MPPI computed: vx=", text))
            mu_last = mu_at_goal or rec.mu
            mu = [round(m, 3) for m in mu_last] if mu_last else None
            print("[demo] ---- summary ----")
            print(f"[demo] goal reached (controller message): {reached}")
            print(f"[demo] final base pose ({x:.2f}, {y:.2f}, {z:.2f}), "
                  f"distance to goal {dist:.2f} m")
            print(f"[demo] navigation time {wall:.1f} s wall, {sim:.1f} s sim "
                  f"(real-time factor {sim / max(wall, 1e-6):.2f})")
            print(f"[demo] path length {rec.path_len:.2f} m, min base height {rec.min_z:.2f} m, "
                  f"min clearance of base centre to box obstacles {rec.min_clear:.2f} m")
            print(f"[demo] MPPI commands logged: {n_cmd}; FR-MHE estimates received: "
                  f"{rec.mu_count}, mu (mu1, mu2, mu3) at goal/end = {mu}")
            rec.recording = False
            rec.closed = True
            rec.csv.close()
            result = reached and rec.min_z > 0.15 and rec.min_clear > 0.0
    finally:
        for p in reversed(procs):
            stop(p)
    return result


if __name__ == "__main__":
    ok = main()
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}", flush=True)
    sys.exit(0 if ok else 1)
