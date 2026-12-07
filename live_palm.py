"""Low-latency RGB-D palm measurements with a single replaceable frame slot."""

import argparse
import json
import os
from pathlib import Path
import sys
from threading import Condition, Thread
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from g1_geometry import g1_camera_matrix
from palm import FRAME, Stream, detect_frame, emit, hand_detector, vector


def latest_frames(stream):
    ready = Condition()
    pending = None
    ended = False
    error = None

    def receive():
        nonlocal pending, ended, error
        try:
            for frame in stream:
                with ready:
                    pending = frame
                    ready.notify()
        except (OSError, ValueError, RuntimeError) as exc:
            error = exc
        finally:
            with ready:
                ended = True
                ready.notify()

    Thread(target=receive, daemon=True).start()
    while True:
        with ready:
            if not ready.wait_for(lambda: pending is not None or ended, timeout=3):
                raise RuntimeError("Камера перестала присылать RGB-D кадры")
            frame = pending
            pending = None
            if frame is None:
                if error is not None:
                    raise error
                return
        yield frame


def run(args):
    cv2.setNumThreads(1)
    robot = ET.parse(args.urdf).getroot()
    if robot.get("name") != "g1_29dof_rev_1_0_with_inspire_hand_FTP":
        raise ValueError("URDF не соответствует проверенной модели G1")
    low, high = vector(args.zone_min), vector(args.zone_max)
    if np.any(low >= high) or low[0] <= 0:
        raise ValueError("Некорректные границы рабочей зоны")
    source = os.fdopen(os.dup(sys.stdin.fileno()), "rb", buffering=0)
    stream = Stream(source)
    if "D435I" not in stream.profile["model"].upper():
        raise ValueError("Ожидалась встроенная D435i")

    with hand_detector(args.model, confidence=0.35) as detector:
        for index, frame in enumerate(latest_frames(stream)):
            now_ms = time.time_ns() / 1_000_000
            pose = json.loads(args.waist.read_text(encoding="utf-8"))
            if now_ms - pose["read_unix_ms"] > 2000:
                raise RuntimeError("Телеметрия пояса прервалась")
            if pose["mode_machine"] != 5 or pose["mode_pr"] != 0:
                raise RuntimeError("Изменился режим телеметрии G1")
            row = {"frame_id": FRAME, "timestamp_ms": frame.timestamp_ms,
                   "transform_source": "urdf_nominal"}
            if not 0 <= now_ms - frame.timestamp_ms <= 350:
                emit(dict(row, status="stale_frame"))
                continue
            if abs(pose["read_unix_ms"] - frame.timestamp_ms) > 250:
                emit(dict(row, status="stale_pose"))
                continue
            if np.any(np.abs(vector(pose["waist_speed_rad_s"])) > 0.08):
                emit(dict(row, status="waist_moving"))
                continue
            matrix = g1_camera_matrix(robot, vector(pose["waist_rad"]),
                                      stream.profile["depth_to_color"])
            status, found = detect_frame(
                detector, frame, (matrix, low, high), args,
                deadline=time.monotonic() + 0.15, search_phase=index * 3,
            )
            age_ms = time.time_ns() / 1_000_000 - frame.timestamp_ms
            row["age_ms"] = round(age_ms)
            if age_ms > 350:
                status = "stale_frame"
            elif len(found) == 1:
                uv, point = found[0]
                status = "detected"
                row.update(xyz_m=point.tolist(), pixel=uv.tolist())
            elif found:
                status = "multiple_palms"
            emit(dict(row, status=status))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("model", "urdf", "waist"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--zone-min", type=float, nargs=3, required=True)
    parser.add_argument("--zone-max", type=float, nargs=3, required=True)
    args = parser.parse_args()
    args.roi, args.min_depth_m, args.max_depth_m = None, 0.25, 2.0
    try:
        run(args)
    except (OSError, ValueError, KeyError, RuntimeError, ImportError) as error:
        parser.exit(1, f"G1 live: {error}\n")
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
