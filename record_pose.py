"""Record a short RGB-D clip with read-only G1 waist telemetry using onboard Python 3.8."""

import argparse
import json
from pathlib import Path
import subprocess
import threading
import time


def record(args):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    ChannelFactoryInitialize(0)
    samples = []
    condition = threading.Condition()

    def receive(msg):
        now_ms = time.time_ns() / 1_000_000
        with condition:
            if samples and now_ms - samples[-1]["read_unix_ms"] < 25:
                return
            samples.append({
                "read_unix_ms": now_ms,
                "mode_machine": int(msg.mode_machine),
                "mode_pr": int(msg.mode_pr),
                "waist_rad": [float(msg.motor_state[i].q) for i in (12, 13, 14)],
            })
            condition.notify_all()

    subscriber = ChannelSubscriber("rt/lf/lowstate", LowState_)
    subscriber.Init(receive, 1)
    try:
        with condition:
            if not condition.wait_for(lambda: bool(samples), timeout=5):
                raise RuntimeError("Не получена телеметрия пояса")
            if samples[-1]["mode_machine"] != 5 or samples[-1]["mode_pr"] != 0:
                raise RuntimeError("Нужен G1 mode_machine=5 с углами пояса в режиме PR")

        with args.output.open("xb") as frames:
            command = [str(args.capture), str(args.frames)]
            if args.serial:
                command.append(args.serial)
            with subprocess.Popen(command, stdout=frames) as capture:
                try:
                    result = capture.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    capture.terminate()
                    try:
                        capture.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        capture.kill()
                        capture.wait()
                    raise
                if result:
                    raise subprocess.CalledProcessError(result, command)

        ended_ms = time.time_ns() / 1_000_000
        with condition:
            if not condition.wait_for(lambda: samples[-1]["read_unix_ms"] > ended_ms, timeout=2):
                raise RuntimeError("Телеметрия пропала до завершения записи")
            recording = {"samples": samples.copy()}
        with args.output.with_suffix(".waist.json").open("x", encoding="utf-8") as output:
            json.dump(recording, output, allow_nan=False)
            output.write("\n")
    finally:
        subscriber.Close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", required=True, type=Path)
    parser.add_argument("--serial", help="Серийный номер из librealsense при нескольких камерах")
    parser.add_argument("--frames", type=int, choices=range(1, 41), default=30,
                        metavar="1–40")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.capture = args.capture.resolve(strict=True)
    if args.output.suffix != ".rgbd":
        parser.error("Файл записи должен иметь расширение .rgbd")
    if args.output.with_suffix(".waist.json").exists():
        parser.error("Файл телеметрии уже существует")
    try:
        record(args)
    except (ImportError, OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, f"G1 RGB-D: {error}\n")


if __name__ == "__main__":
    main()
