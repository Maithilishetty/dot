"""
Yertle PyBullet simulation, run as its own process.

On macOS the PyBullet GUI and Tk cannot share one process: PyBullet's OpenGL
window takes over the Cocoa event loop and the Tk window stops receiving clicks.
YertleUI therefore starts this script as a child process and talks to it over
stdin/stdout, one JSON message per line.

  YertleUI -> sim (stdin):   {"cmd": "joints", "targets": [12 radians]}
                             {"cmd": "reset"}
                             {"cmd": "quit"}
  sim -> YertleUI (stdout):  {"evt": "ready"}
                             {"evt": "orient", "roll": deg, "pitch": deg, "yaw": deg,
                              "x": m, "y": m, "z": m}
                             {"evt": "closed"}

Joint indices 1..12 follow the URDF: lf1 lf2 lf3 rf1 rf2 rf3 lb1 lb2 lb3 rb1 rb2 rb3.
"""
import json
import math
import sys
import threading
import time

import pybullet as p
import pybullet_data

SERVO_FORCE = 35
STEPS_PER_FRAME = 2
FRAME_SECONDS = 0.008
ORIENT_EVERY_N_FRAMES = 3
START_POS = [0, 0, 0.3]
START_ORN = [0, 0, 0, 1]

_latest_targets = None
_reset_requested = False
_quit_requested = False
_lock = threading.Lock()


def _send(msg):
    try:
        sys.stdout.write(json.dumps(msg) + "\n")
        sys.stdout.flush()
    except (BrokenPipeError, ValueError):
        pass


def _read_commands():
    """Background reader: keep only the most recent joint targets."""
    global _latest_targets, _reset_requested, _quit_requested
    for line in sys.stdin:
        try:
            msg = json.loads(line)
        except ValueError:
            continue
        with _lock:
            cmd = msg.get("cmd")
            if cmd == "joints":
                _latest_targets = msg.get("targets")
            elif cmd == "reset":
                _reset_requested = True
            elif cmd == "quit":
                _quit_requested = True
    # stdin closed: the UI went away.
    with _lock:
        _quit_requested = True


def build_world(urdf_path, gui=True, fixed_base=False):
    """Create the plane and robot. Shared with the headless tests so they run
    exactly the physics the UI shows."""
    p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    plane_id = p.loadURDF("plane.urdf")
    p.setGravity(0, 0, -50)
    p.changeDynamics(plane_id, 0, rollingFriction=1000)
    robot_id = p.loadURDF(urdf_path, START_POS, START_ORN, useFixedBase=fixed_base)
    if gui:
        # Hide PyBullet's debug side panels and camera previews - only the 3D
        # view is useful here. Press G in the window to bring them back.
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
        for preview in (p.COV_ENABLE_RGB_BUFFER_PREVIEW, p.COV_ENABLE_DEPTH_BUFFER_PREVIEW,
                        p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW):
            p.configureDebugVisualizer(preview, 0)
        p.resetDebugVisualizerCamera(0.4, 50, -35, START_POS)
    return robot_id


def apply_targets(robot_id, targets):
    for i, target in enumerate(targets):
        p.setJointMotorControl2(robot_id, i + 1, controlMode=p.POSITION_CONTROL,
                                force=SERVO_FORCE, targetPosition=target)


def body_state(robot_id):
    pos, orn = p.getBasePositionAndOrientation(robot_id)
    roll, pitch, yaw = (v / math.pi * 180 for v in p.getEulerFromQuaternion(orn))
    return {"x": pos[0], "y": pos[1], "z": pos[2], "roll": roll, "pitch": pitch, "yaw": yaw}


def main(urdf_path):
    global _latest_targets, _reset_requested
    robot_id = build_world(urdf_path, gui=True)
    start_pos, start_orn = START_POS, START_ORN

    threading.Thread(target=_read_commands, daemon=True).start()
    _send({"evt": "ready"})

    frame = 0
    while p.isConnected():
        with _lock:
            if _quit_requested:
                break
            targets, _latest_targets = _latest_targets, None
            reset, _reset_requested = _reset_requested, False

        if reset:
            p.resetBasePositionAndOrientation(robot_id, start_pos, start_orn)

        if targets is not None and len(targets) == 12:
            apply_targets(robot_id, targets)

        try:
            for _ in range(STEPS_PER_FRAME):
                p.stepSimulation()
            if frame % ORIENT_EVERY_N_FRAMES == 0:
                state = body_state(robot_id)
                state["evt"] = "orient"
                _send(state)
        except p.error:
            break  # window was closed

        frame += 1
        time.sleep(FRAME_SECONDS)

    _send({"evt": "closed"})
    if p.isConnected():
        p.disconnect()


if __name__ == "__main__":
    main(sys.argv[1])
