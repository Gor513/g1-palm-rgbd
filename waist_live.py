"""Receive G1 waist state over DDS without publishing robot commands."""

import json
from pathlib import Path
import sys
import time


def main(path):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    current = None

    def receive(msg):
        nonlocal current
        joints = [msg.motor_state[i] for i in (12, 13, 14)]
        current = {
            "read_unix_ms": time.time_ns() / 1_000_000,
            "mode_machine": int(msg.mode_machine),
            "mode_pr": int(msg.mode_pr),
            "waist_rad": [float(joint.q) for joint in joints],
            "waist_speed_rad_s": [float(joint.dq) for joint in joints],
        }

    ChannelFactoryInitialize(0)
    sub = ChannelSubscriber("rt/lf/lowstate", LowState_)
    sub.Init(receive, 1)
    staged = path.with_suffix(".tmp")
    previous = None
    try:
        while True:
            latest = current
            if latest is not None and latest is not previous:
                staged.write_text(json.dumps(latest, allow_nan=False), encoding="utf-8")
                staged.replace(path)
                previous = latest
            time.sleep(0.04)
    finally:
        sub.Close()


if __name__ == "__main__":
    main(Path(sys.argv[1]))
