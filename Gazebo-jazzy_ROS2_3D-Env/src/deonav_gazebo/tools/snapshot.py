#!/usr/bin/env python3
"""Save a rendered 3D view of a running DeoNav world (works headless: no Gazebo GUI needed).

    ros2 launch deonav_gazebo deonav_sim.launch.py env:=S gui:=false rviz:=false     # terminal 1
    python3 snapshot.py --env S --out env_S_3d.png                                   # oblique view of the building
    python3 snapshot.py --env S --out top.png --view top
    python3 snapshot.py --env C --out c06.png --pose 40 -12 18 0 0.75 1.57              # x y z roll pitch yaw

A static camera model is spawned in the world, its image is bridged to ROS once, saved, and the camera removed.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--env", required=True, choices=["S", "M", "C"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--view", default="oblique", choices=["oblique", "top"])
    ap.add_argument("--pose", nargs=6, type=float, default=None, metavar=("X", "Y", "Z", "R", "P", "YAW"))
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--fov", type=float, default=1.0)
    a = ap.parse_args()
    L = json.loads((PKG / "layouts" / f"env_{a.env}.json").read_text())
    xs = [v for s in L["spaces"] for v in (s["r"][0], s["r"][2])]
    ys = [v for s in L["spaces"] for v in (s["r"][1], s["r"][3])]
    cx, cy, W, H = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(xs) - min(xs), max(ys) - min(ys)
    aspect = a.width / a.height
    if a.pose:
        pose = a.pose
    elif a.view == "top":
        z = 1.1 * max(W / (2 * math.tan(a.fov / 2)), H * aspect / (2 * math.tan(a.fov / 2)))
        pose = [cx, cy, z, 0, math.pi / 2, math.pi / 2]
    else:
        pitch = 0.80
        d = 0.62 * max(W, H * aspect) / math.tan(a.fov / 2)
        pose = [cx, cy - d * math.cos(pitch), d * math.sin(pitch), 0, pitch, math.pi / 2]
    topic = f"deonav_snapshot_{int(time.time())}"
    sdf = (f"<sdf version='1.9'><model name='{topic}'><static>true</static>"
           f"<pose>{' '.join(f'{v:.4f}' for v in pose)}</pose><link name='link'>"
           f"<sensor name='cam' type='camera'><always_on>true</always_on><update_rate>2</update_rate>"
           f"<topic>{topic}</topic><camera><horizontal_fov>{a.fov}</horizontal_fov><image><width>{a.width}</width>"
           f"<height>{a.height}</height><format>R8G8B8</format></image><clip><near>0.1</near><far>500</far></clip>"
           f"</camera></sensor></link></model></sdf>")
    world = L["world"]
    esc = sdf.replace('"', '\\"')
    r = subprocess.run(["gz", "service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", f'sdf: "{esc}"'],
                       capture_output=True, text=True)
    if "data: true" not in r.stdout:
        sys.exit(f"could not spawn the camera in {world} (is the simulation running?): {r.stdout} {r.stderr}")
    bridge = subprocess.Popen(["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                               f"/{topic}@sensor_msgs/msg/Image[gz.msgs.Image"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        import rclpy
        from sensor_msgs.msg import Image
        rclpy.init()
        node = rclpy.create_node("deonav_snapshot")
        got = []
        node.create_subscription(Image, f"/{topic}", lambda m: got.append(m), 1)
        t0 = time.time()
        while len(got) < 2 and time.time() - t0 < 40:      # the 2nd frame is fully rendered
            rclpy.spin_once(node, timeout_sec=0.5)
        if not got:
            sys.exit("no image received")
        m = got[-1]
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        from PIL import Image as PImage
        PImage.fromarray(img).save(a.out)
        print(f"saved {a.out} ({m.width}x{m.height}), camera pose {[round(v, 2) for v in pose]}")
        node.destroy_node()
        rclpy.try_shutdown()
    finally:
        os.killpg(bridge.pid, signal.SIGTERM)      # 'ros2 run' and the bridge it started
        subprocess.run(["gz", "service", "-s", f"/world/{world}/remove", "--reqtype", "gz.msgs.Entity",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", f'name: "{topic}", type: MODEL'],
                       capture_output=True, text=True)


if __name__ == "__main__":
    main()
