#!/usr/bin/env python3
"""Feed MuJoCo state into the C++ Bumi deployment controller."""

import argparse
from contextlib import ExitStack, nullcontext
import ctypes as ct
from pathlib import Path
import time

import mujoco
import numpy as np
import yaml

from sim_remote import LinuxJoystick, button_binding


SIM_DIR = Path(__file__).resolve().parent
ROOT = SIM_DIR.parent
JOINT_COUNT = 21
STAND, LIE, WALK, DEFAULT = range(4)


class PolicyController:
    def __init__(self, library):
        self.lib = ct.CDLL(str(library.resolve()))
        double_array = np.ctypeslib.ndpointer(np.float64, flags="C_CONTIGUOUS")
        int_array = np.ctypeslib.ndpointer(np.intc, flags="C_CONTIGUOUS")
        self.lib.bumi_sim_joint_name.argtypes = [ct.c_int]
        self.lib.bumi_sim_joint_name.restype = ct.c_char_p
        self.lib.bumi_sim_period.restype = ct.c_double
        self.lib.bumi_sim_motion_name.restype = ct.c_char_p
        self.lib.bumi_sim_initialize.argtypes = [ct.c_char_p, ct.POINTER(ct.c_int)]
        self.lib.bumi_sim_initialize.restype = ct.c_char_p
        self.lib.bumi_sim_step.argtypes = [
            ct.c_int64, double_array, double_array, double_array, double_array,
            double_array, int_array, double_array, int_array,
        ]
        self.lib.bumi_sim_step.restype = ct.c_char_p

        ready = ct.c_int()
        self.check_error(self.lib.bumi_sim_initialize(bytes(ROOT), ct.byref(ready)))
        self.motion_ready = bool(ready.value)
        self.period = self.lib.bumi_sim_period()
        self.joints = [self.lib.bumi_sim_joint_name(i).decode() for i in range(JOINT_COUNT)]
        self.commands = np.zeros((JOINT_COUNT, 5))
        self.status = np.zeros(6, dtype=np.intc)
        self.status[0] = DEFAULT

    @staticmethod
    def check_error(message):
        if message is not None:
            raise RuntimeError(message.decode())

    def step(self, tick, joint_pos, joint_vel, quat, gyro, axes, buttons):
        self.check_error(self.lib.bumi_sim_step(tick, joint_pos, joint_vel, quat, gyro,
                                                axes, buttons, self.commands, self.status))
        return self.commands.T

    def motion_name(self):
        return self.lib.bumi_sim_motion_name().decode()


class Physics:
    def __init__(self, xml, controller):
        self.model = model = mujoco.MjModel.from_xml_path(str(xml))
        self.data = data = mujoco.MjData(model)
        if not np.isclose(model.opt.timestep, controller.period, rtol=0, atol=1e-9):
            raise ValueError(f"MJCF timestep must equal the C++ control period ({controller.period} s)")
        base = model.joint("floating_base_joint")
        if base.type.item() != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("The Bumi base joint must be free")
        qpos_addr = base.qposadr.item()
        qvel_addr = base.dofadr.item()
        self.base_pose = data.qpos[qpos_addr:qpos_addr + 7]
        self.base_velocity = data.qvel[qvel_addr:qvel_addr + 6]
        self.quat = data.qpos[qpos_addr + 3:qpos_addr + 7]
        self.gyro = data.qvel[qvel_addr + 3:qvel_addr + 6]
        joints = [model.joint(name) for name in controller.joints]
        self.qpos_ids = np.array([joint.qposadr.item() for joint in joints])
        self.qvel_ids = np.array([joint.dofadr.item() for joint in joints])
        self.actuator_ids = np.array([model.actuator(joint.name).id for joint in joints])
        if not np.array_equal(model.actuator_trnid[self.actuator_ids, 0], [joint.id for joint in joints]):
            raise ValueError("MJCF actuators must drive the corresponding Bumi joints")
        if not np.all(model.actuator_biastype[self.actuator_ids] == mujoco.mjtBias.mjBIAS_AFFINE):
            raise ValueError("MJCF actuators must use affine bias for the deployed PD commands")

        with (ROOT / "config/bumi_ac.yaml").open() as file:
            stand = yaml.safe_load(file)["run"]["default_joint_pos"]
        data.qpos[self.qpos_ids] = stand
        mujoco.mj_forward(model, data)
        foot_z = min(self.foot_bottom(side) for side in ("l", "r"))
        data.qpos[qpos_addr + 2] += 0.0005 - foot_z
        mujoco.mj_forward(model, data)
        self.support_pose = self.base_pose.copy()
        self.supported = True

    def foot_bottom(self, side):
        geom = self.model.geom(f"{side}_ankle_roll_link_collision").id
        mesh = self.model.geom_dataid[geom]
        if self.model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
            raise ValueError("MJCF foot collision geoms must be meshes")
        start = self.model.mesh_vertadr[mesh]
        vertices = self.model.mesh_vert[start:start + self.model.mesh_vertnum[mesh]]
        return float(np.min(vertices @ self.data.geom_xmat[geom].reshape(3, 3)[2] +
                            self.data.geom_xpos[geom, 2]))

    def step(self, controller, tick, axes, buttons):
        data, model = self.data, self.model
        pos, vel, tau, kp, kd = controller.step(
            tick, data.qpos[self.qpos_ids], data.qvel[self.qvel_ids], self.quat, self.gyro, axes, buttons,
        )
        if not np.isfinite(controller.commands).all():
            raise RuntimeError("C++ produced a nonfinite motor command")
        ids = self.actuator_ids
        # MuJoCo's affine actuator evaluates kp*(pos-q) + kd*(vel-dq) + tau.
        data.ctrl[ids] = pos
        model.actuator_gainprm[ids, 0] = kp
        model.actuator_biasprm[ids, 0] = kd * vel + tau
        model.actuator_biasprm[ids, 1] = -kp
        model.actuator_biasprm[ids, 2] = -kd
        mujoco.mj_step(model, data)
        if self.supported:
            # Assist the standing sequence by holding the base until WALK takes over.
            self.supported = controller.status[0] != WALK
            if self.supported:
                self.base_pose[:] = self.support_pose
                self.base_velocity.fill(0)
                mujoco.mj_forward(model, data)


def scripted_remote(tick, period, mode, forward, yaw, axes, buttons):
    buttons.fill(0)
    if tick == 0:
        buttons[9] = 1
    elif tick == 1:
        buttons[[2, 10]] = 1
    elif tick == round(2.1 / period):
        buttons[[2, 5]] = 1
    elif mode == "mimic" and tick == round(3.0 / period):
        buttons[[2, 6]] = 1
    axes[:] = (yaw, forward) if mode == "walk" and tick > round(2.1 / period) else (0, 0)


def close_viewer(window):
    window.close()
    # Passive viewer close requests an exit on its background thread.
    viewer_ref = getattr(window, "_sim", None)
    if viewer_ref is not None:
        deadline = time.monotonic() + 2.0
        while viewer_ref() is not None and time.monotonic() < deadline:
            time.sleep(0.01)


def simulate(args):
    controller = PolicyController(args.library)
    if args.mode == "mimic" and not args.joystick and not controller.motion_ready:
        raise RuntimeError("The C++ controller could not load the PartyMimic policy and motion")
    physics = Physics(args.xml, controller)
    axes = np.zeros(2)
    buttons = np.zeros(14, dtype=np.intc)
    duration = args.duration
    if duration is None and not args.joystick:
        duration = 20.0 if args.mode == "mimic" else 8.0

    max_frame = 0
    selected_motion = controller.motion_name()
    reached_walk = finished_motion = saw_return_blend = False
    tick = 0
    next_render = 0.0
    with ExitStack() as contexts:
        joystick = window = None
        if args.joystick:
            joystick = contexts.enter_context(LinuxJoystick(
                args.joystick_device or Path("/dev/input/js0"),
                forward_axis=args.joystick_forward_axis,
                yaw_axis=args.joystick_yaw_axis,
                forward_sign=args.joystick_forward_sign,
                yaw_sign=args.joystick_yaw_sign,
                button_map=args.joystick_button_map,
                debug=args.joystick_debug,
            ))
        if not args.headless:
            from mujoco import viewer
            window = viewer.launch_passive(physics.model, physics.data)
            contexts.callback(close_viewer, window)
        if window is not None:
            with window.lock():
                window.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                window.cam.trackbodyid = physics.model.body("base_link").id
                window.cam.distance = 2.0
                window.opt.geomgroup[3] = 0
        last_debug_axes = axes.copy()
        start = time.monotonic()
        while duration is None or tick * controller.period < duration:
            if window is not None and not window.is_running():
                break
            if joystick is not None:
                joystick.read(axes, buttons)
                if args.joystick_debug and np.max(np.abs(axes - last_debug_axes)) >= 0.1:
                    print(f"remote axes: forward={axes[1]:+.2f}, yaw={axes[0]:+.2f}", flush=True)
                    last_debug_axes[:] = axes
            else:
                scripted_remote(tick, controller.period, args.mode, args.forward, args.yaw, axes, buttons)
            with (window.lock() if window is not None else nullcontext()):
                physics.step(controller, tick, axes, buttons)
                if not np.isfinite(physics.data.qpos).all():
                    raise RuntimeError("MuJoCo produced a nonfinite robot state")

            mode, _, active, frame, returning, frame_count = controller.status
            motion = controller.motion_name()
            if motion != selected_motion:
                selected_motion = motion
                max_frame = 0
                finished_motion = saw_return_blend = False
            reached_walk |= mode == WALK
            max_frame = max(max_frame, frame)
            if max_frame > 0 and not active and returning and max_frame == frame_count - 1:
                finished_motion = True
            saw_return_blend |= bool(returning)
            tick += 1
            sim_time = tick * controller.period
            if window is not None and sim_time >= next_render:
                window.sync()
                next_render += 1.0 / 60
            if window is not None or joystick is not None:
                delay = start + sim_time - time.monotonic()
                if delay > 0:
                    time.sleep(delay)

    sim_time = tick * controller.period
    elapsed = time.monotonic() - start
    mode_names = {STAND: "STAND", LIE: "LIE", WALK: "WALK", DEFAULT: "DEFAULT"}
    final_mode, _, _, _, returning, frame_count = controller.status
    print(f"MuJoCo {sim_time:.2f}s in {elapsed:.2f}s ({sim_time / elapsed:.2f}x), "
          f"mode={mode_names[final_mode]}, motion={selected_motion}, "
          f"PartyMimic steps={max_frame}/{max(0, frame_count - 1)}")
    if args.verify:
        if not reached_walk or final_mode != WALK:
            raise RuntimeError("The simulation did not reach and finish in WALK")
        if args.mode == "mimic" and (not finished_motion or not saw_return_blend or returning):
            raise RuntimeError("PartyMimic playback or the return to WALK did not finish")
        print("Simulation verification passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="run without the MuJoCo window")
    parser.add_argument("--mode", choices=("mimic", "walk"), default="mimic", help="scripted test to run")
    parser.add_argument("--duration", type=float, help="simulation time in seconds")
    parser.add_argument("--forward", "--vx", type=float, default=0.0, help="forward axis for scripted WALK")
    parser.add_argument("--yaw", type=float, default=0.0, help="yaw joystick axis for --mode walk")
    joystick_flags = parser.add_mutually_exclusive_group()
    joystick_flags.add_argument("--joystick", action="store_true", help="use a Linux joystick (default)")
    joystick_flags.add_argument("--no-joystick", dest="joystick", action="store_false", help="use scripted input")
    parser.set_defaults(joystick=None)
    parser.add_argument("--joystick-device", type=Path, help="Linux joystick device (default /dev/input/js0)")
    parser.add_argument("--joystick-forward-axis", type=int, default=1, help="physical forward axis number")
    parser.add_argument("--joystick-yaw-axis", type=int, default=3, help="physical yaw axis number")
    parser.add_argument("--joystick-forward-sign", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--joystick-yaw-sign", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--joystick-button-map", action="append", default=[], metavar="LOGICAL=PHYSICAL",
                        help="override a deployment button's physical number")
    parser.add_argument("--joystick-debug", action="store_true", help="show physical buttons and axes")
    parser.add_argument("--verify", action="store_true", help="fail if the scripted run does not finish")
    parser.add_argument("--xml", type=Path, default=SIM_DIR / "robot/mjcf/bumi3_4340.xml")
    parser.add_argument("--library", type=Path, default=ROOT / "build/simulation/libbumi_policy_sim.so")
    args = parser.parse_args()
    if args.joystick is None:
        args.joystick = not args.verify
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and positive")
    if not -1 <= args.forward <= 1 or not -1 <= args.yaw <= 1:
        parser.error("--forward and --yaw must be in [-1, 1]")
    if not 0 <= args.joystick_forward_axis < 256 or not 0 <= args.joystick_yaw_axis < 256:
        parser.error("joystick axis numbers must be in 0..255")
    try:
        args.joystick_button_map = dict(button_binding(binding) for binding in args.joystick_button_map)
    except ValueError as error:
        parser.error(str(error))
    if args.verify and args.joystick:
        parser.error("--verify is only available for scripted input")
    if not args.joystick and (args.joystick_device is not None or args.joystick_button_map or args.joystick_debug):
        parser.error("joystick device, button map and debug options require --joystick")
    try:
        simulate(args)
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"MuJoCo: {error}\n")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
