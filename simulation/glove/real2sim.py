#!/usr/bin/env python3
"""Mirror TactiVector's ten encoder channels and calibrated XL330 feedback in MuJoCo."""

import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import struct
import sys
import time

import mujoco
import mujoco.viewer
import serial

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from driver import CommunicationError, DriverError, MotorConfig, SafetyError, XL330Driver
from simulation.glove import encoder_uart
from simulation.glove.view_glove import LATEST_REFERENCE_POSE, LATEST_SCENE_PATH, reset_pose, run


ENCODER_PORT = 5009
ENCODER_PACKET = struct.Struct("<10f")


@dataclass(frozen=True)
class EncoderChannel:
    joint: str
    zero_deg: float
    direction: int
    adc_channel: int | None = None

    def __post_init__(self):
        if not isinstance(self.joint, str) or not self.joint.strip():
            raise ValueError("An encoder channel must name a model joint.")
        if not math.isfinite(self.zero_deg) or self.direction not in (-1, 1):
            raise ValueError("Each encoder needs a finite zero in degrees and direction +1 or -1.")
        if self.adc_channel is not None and (
            type(self.adc_channel) != int or not 0 <= self.adc_channel < encoder_uart.ADC_CHANNELS
        ):
            raise ValueError("adc_channel must be an integer in 0..15.")

    def radians(self, reading):
        delta = (reading - self.zero_deg + 180.0) % 360.0 - 180.0
        return self.direction * math.radians(delta)

    def uart_index(self, slot):
        return slot if self.adc_channel is None else self.adc_channel


def load_calibration(path):
    with path.open(encoding="utf-8") as stream:
        config = json.load(stream)
    if config.get("reference_pose") != LATEST_REFERENCE_POSE:
        raise ValueError("Real2sim calibration must use the current model's cad_reference pose.")
    channels = config.get("encoder_channels", [None] * 10)
    if not isinstance(channels, list) or len(channels) != 10:
        raise ValueError("encoder_channels must have ten entries, including null for unused channels.")
    encoders = [EncoderChannel(**entry) if entry is not None else None for entry in channels]
    motors = [MotorConfig(entry["motor_id"], entry["joint"], entry["zero_position"], entry["direction"])
              for entry in config.get("servos", [])]
    if not any(encoders) and not motors:
        raise ValueError("Configure at least one encoder or XL330 motor.")
    for joints in ([channel.joint for channel in encoders if channel], [motor.name for motor in motors]):
        if len(set(joints)) != len(joints):
            raise ValueError("Each input source may map only one channel to a model joint.")
    return encoders, motors


def feedback_model(joints):
    spec = mujoco.MjSpec.from_file(str(LATEST_SCENE_PATH))
    actuator_names = {actuator.target: actuator.name for actuator in spec.actuators}
    for actuator in spec.actuators:
        # Enforce the tested motor envelope when a passive encoder backdrives a linkage.
        joint = spec.joint(actuator.target)
        joint.limited = True
        joint.range = actuator.ctrlrange

    for name in sorted(joints):
        joint = spec.joint(name)
        if joint is None or joint.type != mujoco.mjtJoint.mjJNT_HINGE:
            raise ValueError(f"No hinge named {name!r} in the current glove model. Use --list-joints.")
        if name not in actuator_names:
            actuator_name = f"feedback_{name}"
            bounds = joint.range if joint.range[0] < joint.range[1] else (-math.pi, math.pi)
            actuator = spec.add_actuator(
                name=actuator_name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                ctrllimited=True, ctrlrange=bounds, forcelimited=True, forcerange=(-0.03, 0.03),
            )
            actuator.set_to_position(kp=0.5, dampratio=1)
            actuator_names[name] = actuator_name

    model = spec.compile()
    controls = {}
    for joint, actuator in actuator_names.items():
        index = model.actuator(actuator).id
        if joint in joints:
            controls[joint] = index
        else:
            # Unmeasured native drives should let the measured linkage articulate freely.
            model.actuator_gainprm[index, :] = 0
            model.actuator_biasprm[index, :] = 0
    return model, controls


def open_udp(stack, port):
    receiver = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
    receiver.bind(("127.0.0.1", port))
    receiver.setblocking(False)
    return receiver


def read_udp_degrees(receiver):
    latest = None
    for _ in range(64):
        try:
            payload = receiver.recv(ENCODER_PACKET.size + 1)
        except BlockingIOError:
            break
        if len(payload) == ENCODER_PACKET.size:
            values = ENCODER_PACKET.unpack(payload)
            if all(math.isfinite(value) for value in values):
                latest = values
    return latest


def apply_targets(model, data, controls, targets):
    for joint, angle in targets.items():
        index = controls[joint]
        low, high = model.actuator_ctrlrange[index]
        data.ctrl[index] = min(high, max(low, angle))


def mirror_pose(model, controls, encoders, motors, read_encoders, driver, rate):
    data = mujoco.MjData(model)
    reset_pose(model, data, LATEST_REFERENCE_POSE)
    encoder_targets, servo_targets = {}, {}
    last_encoder = last_servo = None
    status = None
    steps = max(1, round(1 / rate / model.opt.timestep))

    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = model.stat.center
            viewer.cam.distance = 1.05 * model.stat.extent
            viewer.cam.azimuth = model.vis.global_.azimuth
            viewer.cam.elevation = model.vis.global_.elevation
        while viewer.is_running():
            started = time.monotonic()
            if read_encoders is not None:
                readings = read_encoders()
                if readings is not None:
                    encoder_targets = {channel.joint: channel.radians(reading)
                                       for channel, reading in zip(encoders, readings, strict=True) if channel}
                    last_encoder = started
            if driver is not None:
                try:
                    readings = driver.read_angles()
                except CommunicationError:
                    pass
                else:
                    servo_targets = {motor.name: readings[motor.motor_id] for motor in motors}
                    last_servo = started

            with viewer.lock():
                encoder_live = last_encoder is not None and started - last_encoder < 1.0
                # Fresh external measurements have priority on a shared joint. Keep
                # the last encoder target if there is no servo for that joint.
                targets = servo_targets | encoder_targets if encoder_live else encoder_targets | servo_targets
                apply_targets(model, data, controls, targets)
                mujoco.mj_step(model, data, nstep=steps)
            viewer.sync()

            current_status = tuple(
                "disabled" if source is None else "waiting" if last is None
                else "live" if started - last < 1.0 else "stale"
                for source, last in ((read_encoders, last_encoder), (driver, last_servo))
            )
            if current_status != status:
                print(f"Encoders {current_status[0]} | XL330 {current_status[1]}", flush=True)
                status = current_status
            time.sleep(max(0.0, 1.0 / rate - (time.monotonic() - started)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="current glove calibration JSON; omit for simulation preview")
    parser.add_argument("--list-joints", action="store_true", help="list current model hinge names and exit")
    parser.add_argument("--encoder-port", type=int, default=ENCODER_PORT, help="localhost UDP port for ten angles in degrees")
    parser.add_argument("--encoder-dev", help="DOGlove STM32 UART device at 921600 baud; otherwise use encoder UDP")
    parser.add_argument("--probe-encoder", type=int, metavar="ADC_CHANNEL",
                        help="sample one STM32 channel (0–15) for five seconds and exit")
    parser.add_argument("--dev", default="/dev/ttyUSB0", help="XL330 serial device")
    parser.add_argument("--baud", type=int, default=1_000_000, help="XL330 baud rate")
    parser.add_argument("--rate", type=float, default=60.0, help="viewer update rate in Hz")
    args = parser.parse_args(argv)
    if not math.isfinite(args.rate) or args.rate <= 0 or args.baud <= 0 or not 1 <= args.encoder_port <= 65535:
        parser.error("--rate and --baud must be positive, and --encoder-port must be in 1..65535")
    if args.probe_encoder is not None and (
        not args.encoder_dev or not 0 <= args.probe_encoder < encoder_uart.ADC_CHANNELS
    ):
        parser.error("--probe-encoder requires --encoder-dev and a channel in 0..15")

    try:
        if args.probe_encoder is not None:
            print(f"Reading ENC{args.probe_encoder} on {args.encoder_dev} for five seconds.", flush=True)
            with serial.Serial(args.encoder_dev, encoder_uart.BAUD_RATE, timeout=0.1) as port:
                received, angles = encoder_uart.probe(port, args.probe_encoder)
            print(f"Received {received} bytes, {len(angles)} valid frames.")
            if not angles:
                return 1
            print(f"ENC{args.probe_encoder}: {min(angles):.3f}° to {max(angles):.3f}° "
                  f"(span {max(angles) - min(angles):.3f}°)")
            return 0
        if args.list_joints:
            model = mujoco.MjModel.from_xml_path(str(LATEST_SCENE_PATH))
            for index in range(model.njnt):
                if model.jnt_type[index] == mujoco.mjtJoint.mjJNT_HINGE:
                    print(model.joint(index).name)
            return 0
        if args.config is None:
            if args.encoder_dev:
                parser.error("--encoder-dev requires --config for live feedback or --probe-encoder for diagnostics")
            run()
            return 0

        encoders, motors = load_calibration(args.config)
        joints = {channel.joint for channel in encoders if channel} | {motor.name for motor in motors}
        if args.encoder_dev and motors and Path(args.encoder_dev).resolve() == Path(args.dev).resolve():
            raise ValueError("The MCU UART and XL330 bus require separate serial devices.")
        model, controls = feedback_model(joints)
        with ExitStack() as stack:
            read_encoders = None
            if any(encoders) and args.encoder_dev:
                port = stack.enter_context(serial.Serial(args.encoder_dev, encoder_uart.BAUD_RATE, timeout=0))
                frames = encoder_uart.EncoderFrameReader()

                def read_encoders():
                    samples = frames.feed(port.read(min(port.in_waiting, 8192)))
                    if not samples:
                        return None
                    return tuple(samples[-1][channel.uart_index(slot)] if channel else 0.0
                                 for slot, channel in enumerate(encoders))
            elif any(encoders):
                receiver = open_udp(stack, args.encoder_port)

                def read_encoders():
                    return read_udp_degrees(receiver)
            driver = None
            if motors:
                driver = stack.enter_context(XL330Driver.from_serial(motors, device=args.dev, baudrate=args.baud))
                failures = driver.disable_torque()
                if failures:
                    raise SafetyError("Could not disable XL330 torque: " + ", ".join(failures))
            mirror_pose(model, controls, encoders, motors, read_encoders, driver, args.rate)
    except KeyboardInterrupt:
        return 0
    except (DriverError, OSError, ValueError, TypeError, KeyError) as exc:
        print(f"TactiVector real2sim: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
