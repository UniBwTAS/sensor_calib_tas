"""Headless client of the calibration node: does what the README asks the user to click in rqt.

demo mode:  load the recorded measurements, Reset, Solve, and compare the sensor poses with the
            GUI screenshot of the repository (.github/images/rqt.jpg). The screenshot turned out to show
            the initial poses of the file, before Solve, so this comparison fails after Solve.
live mode:  load, Solve, wait for the four detectors, "Measure new board pose", Verify.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, Empty, String

from sensor_calib_msgs.msg import DetectionStati, EstimatedPoses, MeasurementIndices, Reset, Residuals

BASE = "/sensor_calib/extrinsic_sensor_calib/"
# x, y, z [m], roll, pitch, yaw [deg] as printed in the screenshot, then the limits [m], [deg]
SCREENSHOT = {
    "sensor/camera/surround/front": ((0.203, -0.204, -0.139, -89.833, 0.016, -88.412), 0.005, 0.05),
    "sensor/camera/surround/right": ((-0.177, -0.196, -0.137, -90.090, 0.157, -178.734), 0.005, 0.05),
    "sensor/radar/umrr/32": ((2.370, -0.725, -1.251, -178.420, -0.495, -47.592), 0.020, 0.2),
    "sensor/radar/umrr/35": ((2.437, 0.004, -1.337, -179.355, -1.525, 2.085), 0.020, 0.2),
}


class Client(Node):
    def __init__(self):
        super().__init__("calib_demo")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.last = {}
        self.count = {}
        self.finals = []
        for name, kind in (("status", String), ("sensor_poses", EstimatedPoses), ("residuals", Residuals),
                           ("overall_residuals", Residuals), ("measurement_indices", MeasurementIndices),
                           ("detection_status", DetectionStati)):
            self.create_subscription(kind, BASE + name, lambda msg, n=name: self.store(n, msg), latched)
        self.pubs = {name: self.create_publisher(kind, BASE + "requests/" + name, 1)
                     for name, kind in (("load_from_file", String), ("solve", Empty), ("verify", Empty),
                                        ("measure", Bool), ("reset_sensor_pose", Reset),
                                        ("reset_board_pose", Reset))}

    def store(self, name, msg):
        self.last[name] = msg
        self.count[name] = self.count.get(name, 0) + 1
        if name == "status" and "Optimization done" in msg.data:
            self.finals.append(msg.data)

    def wait(self, condition, what, timeout=120.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if condition():
                return
        sys.exit(f"[demo] RESULT: FAIL (timeout waiting for {what})")

    def request(self, name, msg, answer="overall_residuals"):
        self.wait(lambda: self.pubs[name].get_subscription_count() > 0, name + " subscriber")
        seen = self.count.get(answer, 0)
        self.pubs[name].publish(msg)
        self.wait(lambda: self.count.get(answer, 0) > seen, "the answer to " + name)
        # the node publishes poses and measurement indices just after the residuals
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def poses(self):
        out = {}
        for t in self.last["sensor_poses"].poses:
            p, q = t.transform.translation, t.transform.rotation
            out[t.child_frame_id] = ((p.x, p.y, p.z), Rotation.from_quat([q.x, q.y, q.z, q.w]))
        return out

    def overall(self):
        return {(g.group, g.name): (g.rmse, g.unit, g.count) for g in self.last["overall_residuals"].residual_groups}


def show(title, overall):
    print(f"[demo] {title}")
    for (group, board), (rmse, unit, count) in sorted(overall.items()):
        print(f"         {group:32s} {board:12s} RMSE {rmse:9.3f} {unit}  ({count} residuals)")


def show_each(groups):
    """One line per board pose: RMSE of every sensor."""
    table = {}
    names = []
    for g in groups:
        table.setdefault(g.name, {})[g.group] = f"{g.rmse:.2f} {g.unit}"
        if g.group not in names:
            names.append(g.group)
    names.sort()
    print("[demo] RMSE per snapshot after Solve: " + " | ".join(n.replace("sensor/", "") for n in names))
    for name, row in sorted(table.items()):
        print(f"         {name:20s} " + " | ".join(f"{row.get(n, '-'):>10s}" for n in names))


def compare(poses):
    ok = True
    print("[demo] sensor poses in the LiDAR frame, against the repository's screenshot")
    for name, (ref, lim_m, lim_deg) in SCREENSHOT.items():
        xyz, rot = poses[name]
        rpy = rot.as_euler("xyz", degrees=True)
        d_m = math.dist(xyz, ref[:3])
        d_deg = math.degrees((rot.inv() * Rotation.from_euler("xyz", ref[3:], degrees=True)).magnitude())
        good = d_m <= lim_m and d_deg <= lim_deg
        ok = ok and good
        print(f"         {name:30s} xyz {xyz[0]:.3f} {xyz[1]:.3f} {xyz[2]:.3f}  rpy {rpy[0]:.3f} {rpy[1]:.3f} "
              f"{rpy[2]:.3f}  diff {1000 * d_m:.1f} mm {d_deg:.3f} deg  {'ok' if good else 'OUTSIDE'}")
    return ok


def demo(client, args):
    client.request("load_from_file", String(data=args.file))
    client.wait(lambda: "measurement_indices" in client.last, "measurements")
    index = client.last["measurement_indices"].measurement_indices
    print(f"[demo] loaded {args.file}: {len({m.measurement_idx for m in index})} board poses, "
          f"{len(index)} snapshots")
    show("RMSE as stored in the file", client.overall())
    compare(client.poses())
    everything = {"mode": Reset.MODE_INITIAL_TF, "reset_translation_x": True, "reset_translation_y": True,
                  "reset_translation_z": True, "reset_rotation": True}
    client.request("reset_sensor_pose", Reset(**everything))
    client.request("reset_board_pose", Reset(**everything))
    before = client.overall()
    show("RMSE after Reset (initial poses)", before)
    compare(client.poses())
    client.finals.clear()
    client.request("solve", Empty())
    client.wait(lambda: client.finals, "the solver status", 30.0)
    after = client.overall()
    show("RMSE after Solve", after)
    show_each(client.last["residuals"].residual_groups)
    print("[demo] " + client.finals[-1])
    ok_solver = " CONVERGENCE" in client.finals[-1]
    ok_rmse = all(after[k][0] <= before[k][0] for k in after)
    ok_poses = compare(client.poses())
    print(f"[demo] converged {ok_solver}, every RMSE lower or equal {ok_rmse}, poses within limits {ok_poses}")
    with open(os.path.join(args.out, "demo.json"), "w", encoding="utf-8") as f:
        json.dump({"before": {k[0]: v for k, v in before.items()}, "after": {k[0]: v for k, v in after.items()},
                   "poses": {k: [*v[0], *v[1].as_quat()] for k, v in client.poses().items()}}, f, indent=1)
    return ok_solver and ok_rmse and ok_poses


def live(client, args):
    client.request("load_from_file", String(data=args.file))
    client.request("solve", Empty())
    n_before = len({m.measurement_idx for m in client.last["measurement_indices"].measurement_indices})
    needs = {"camera/surround/front": 4, "camera/surround/right": 4, "lidar": 4}

    def counts():
        return {s.header.frame_id: s.num_detections
                for s in client.last["detection_status"].detection_stati}

    def ready():
        if "detection_status" not in client.last:
            return False
        c = counts()
        return (all(any(k in n and v >= m for n, v in c.items()) for k, m in needs.items())
                and any("radar" in n and v >= 1 for n, v in c.items()))

    client.wait(ready, "detections of all sensor types", 90.0)
    print("[live] detections: " + ", ".join(f"{k} {v}" for k, v in sorted(counts().items())))
    client.request("measure", Bool(data=True))
    n_after = len({m.measurement_idx for m in client.last["measurement_indices"].measurement_indices})
    print(f"[live] board poses {n_before} -> {n_after}")
    client.request("verify", Empty())
    new = [g for g in client.last["residuals"].residual_groups if f"_{n_after - 1:03d}" in g.name]
    ok = n_after == n_before + 1
    limits = {"px": 2.0, "cm": 3.0}
    seen = {"front": False, "right": False, "lidar": False}
    for g in new:
        is_radar = "radar" in g.group
        good = is_radar or g.rmse <= limits[g.unit]
        ok = ok and good
        for k in seen:
            seen[k] = seen[k] or k in g.group
        print(f"[live] {g.group:32s} {g.name}  RMSE {g.rmse:.3f} {g.unit}  ({g.count} residuals)  "
              f"{'not judged' if is_radar else 'ok' if good else 'OUTSIDE'}")
    return ok and all(seen.values())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("demo", "live"))
    parser.add_argument("--file", default="/data/measurements_mucar3.bin")
    parser.add_argument("--out", default=os.environ.get("OUT_DIR", "."))
    args = parser.parse_args()
    rclpy.init()
    client = Client()
    ok = (demo if args.mode == "demo" else live)(client, args)
    print(f"[{args.mode}] RESULT: {'PASS' if ok else 'FAIL'}")
    client.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
