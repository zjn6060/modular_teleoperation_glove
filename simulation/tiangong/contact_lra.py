#!/usr/bin/env python3
"""在天宫 MuJoCo 三球场景中用 DOGlove 振动反馈手指接触。"""

import argparse
from contextlib import ExitStack
from pathlib import Path
import signal
from threading import Condition, Event, Thread
from time import monotonic, sleep
from xml.etree import ElementTree as ET

import glfw
import mujoco as mj
import mujoco.viewer as viewer
import numpy as np

from .lra_test import (
    CHANNELS,
    FRAME_GAP_SECONDS,
    PULSE_MS,
    REPLAY_MS,
    WAVE,
    interrupt,
    open_lra_port,
    send_frame,
    stop_all,
)


SCENE = Path(__file__).with_name("three_sphere_contact.xml")
FINGERS = ("thumb", "index", "middle", "ring", "little")
BALL_NAMES = ("contact_ball_05cm", "contact_ball_10cm", "contact_ball_15cm")
TRIGGER_FORCE_N = 0.05
RELEASE_FORCE_N = 0.02
REARM_SECONDS = 0.065


def load_model(robot_model):
    """Load the collision scene around the existing DOGlove Tiangong assets."""
    robot_model = robot_model.expanduser().resolve(strict=True)
    scene = ET.parse(SCENE).getroot()
    scene.find("include").set("file", str(robot_model))
    scene.find("compiler").set("meshdir", str(robot_model.parent / "meshes"))
    return mj.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))


class SphereContacts:
    def __init__(self, model, channels=CHANNELS):
        self.model = model
        self.balls = {model.geom(name).id for name in BALL_NAMES}
        channel_for_finger = dict(zip(FINGERS, channels, strict=True))
        self.hand_channels = {}
        for geom_id, kind in enumerate(model.geom_type):
            if kind != mj.mjtGeom.mjGEOM_MESH:
                continue
            mesh = model.mesh(int(model.geom_dataid[geom_id])).name
            # There is no palm motor. Use the middle-finger channel for palm contact.
            finger = "middle" if mesh == "palm" else mesh.split("_", 1)[0]
            if finger in channel_for_finger:
                self.hand_channels[geom_id] = channel_for_finger[finger]
        self.last_seen = {}
        self.force = np.zeros(6)

    def reset(self):
        self.last_seen.clear()

    def starts(self, data):
        """Return channels for new ball contacts with the right palm or fingers."""
        now = data.time
        self.last_seen = {
            pair: seen for pair, seen in self.last_seen.items()
            if now - seen < REARM_SECONDS
        }
        totals = {}
        for index, contact in enumerate(data.contact):
            if contact.efc_address < 0:
                continue
            ball, hand = map(int, contact.geom)
            if hand in self.balls:
                ball, hand = hand, ball
            if ball not in self.balls or hand not in self.hand_channels:
                continue
            pair = (ball, self.hand_channels[hand])
            mj.mj_contactForce(self.model, data, index, self.force)
            totals[pair] = totals.get(pair, 0.0) + max(0.0, self.force[0])

        channels = set()
        for pair, magnitude in totals.items():
            latched = pair in self.last_seen
            if magnitude >= (RELEASE_FORCE_N if latched else TRIGGER_FORCE_N):
                if not latched:
                    channels.add(pair[1])
                self.last_seen[pair] = now
        return channels


class ContactPulses:
    """Schedule serial writes and pulse stops independently of the viewer."""

    def __init__(self, fd):
        self.fd = fd
        self.condition = Condition()
        self.pending = set()
        self.closing = False
        self.failure = None
        self.thread = Thread(target=self._run, name="DOGlove LRA")

    def __enter__(self):
        stop_all(self.fd)
        self.thread.start()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        with self.condition:
            self.closing = True
            self.condition.notify()
        self.thread.join()
        if exc_type is None:
            self.check()

    def check(self):
        if self.failure is not None:
            raise OSError(f"LRA 输出中断：{self.failure}") from self.failure

    def trigger(self, channels):
        with self.condition:
            self.pending.update(channels)
            self.condition.notify()

    def _run(self):
        try:
            try:
                self._send_pending()
            finally:
                stop_all(self.fd)
        except OSError as error:
            self.failure = error

    def _send_pending(self):
        deadlines = {}
        while True:
            with self.condition:
                if self.closing:
                    return
                self.pending.difference_update(deadlines)
                due_channel = min(deadlines, key=deadlines.get, default=None)
                wait = None if due_channel is None else deadlines[due_channel] - monotonic()
                if wait is not None and wait <= 0:
                    channel, wave, repeat_ms = due_channel, 0, 0
                    del deadlines[channel]
                elif self.pending:
                    channel, wave, repeat_ms = min(self.pending), WAVE, REPLAY_MS
                    self.pending.remove(channel)
                else:
                    self.condition.wait(timeout=wait)
                    continue
            send_frame(self.fd, channel, wave, repeat_ms)
            if wave:
                deadlines[channel] = monotonic() + PULSE_MS / 1000
            sleep(FRAME_GAP_SECONDS)


def show_scene(model, data, contacts, pulses):
    reference = model.key("right_hand_horizontal").id
    paused = Event()
    reset_requested = Event()

    def reset_pose():
        mj.mj_resetDataKeyframe(model, data, reference)
        mj.mj_forward(model, data)
        contacts.reset()

    def keyboard(key):
        if key == glfw.KEY_SPACE:
            if paused.is_set():
                paused.clear()
            else:
                paused.set()
        if key == glfw.KEY_BACKSPACE:
            reset_requested.set()

    reset_pose()
    with viewer.launch_passive(model, data, key_callback=keyboard, show_left_ui=False) as handle:
        with handle.lock():
            mj.mjv_defaultFreeCamera(model, handle.cam)
            handle.opt.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = True
            handle.opt.flags[mj.mjtVisFlag.mjVIS_CONTACTFORCE] = True
        print("天宫三球接触窗口已打开。空格暂停，Backspace 回水平起始姿态。", flush=True)

        frame_period = 1 / 60
        substeps = round(frame_period / model.opt.timestep)
        while handle.is_running():
            frame_start = monotonic()
            if pulses is not None:
                pulses.check()
            handle.sync()
            started = set()
            with handle.lock():
                if reset_requested.is_set():
                    reset_requested.clear()
                    reset_pose()
                if not paused.is_set():
                    if pulses is None:
                        mj.mj_step(model, data, nstep=substeps)
                    else:
                        for _ in range(substeps):
                            mj.mj_step(model, data)
                            started.update(contacts.starts(data))
            if started:
                pulses.trigger(started)
                print(f"球体接触，点振 LRA 通道：{', '.join(map(str, sorted(started)))}", flush=True)
            sleep(max(0.0, frame_period - (monotonic() - frame_start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-model", type=Path, required=True,
                        help="DOGlove 的 assets/tg2_inspirehand/tg2_inspirehand.xml")
    parser.add_argument("--port", help="DOGlove 主板串口。省略时只打开仿真。")
    parser.add_argument("--channels", type=int, nargs=5, choices=CHANNELS, default=tuple(CHANNELS),
                        help="拇指到小指的 LRA 通道顺序，默认 0 1 2 3 4")
    args = parser.parse_args()

    try:
        model = load_model(args.robot_model)
    except (OSError, ValueError) as error:
        parser.exit(1, f"无法加载天宫模型：{error}\n")
    data = mj.MjData(model)
    contacts = SphereContacts(model, args.channels)
    try:
        with ExitStack() as stack:
            pulses = None
            if args.port:
                fd = stack.enter_context(open_lra_port(args.port))
                pulses = stack.enter_context(ContactPulses(fd))
                print(f"DOGlove 串口就绪：{args.port}。每次新接触点振 {PULSE_MS} ms。", flush=True)
            show_scene(model, data, contacts, pulses)
    except OSError as error:
        parser.exit(1, f"串口或振动输出失败：{error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\n接触测试结束。\n")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    main()
