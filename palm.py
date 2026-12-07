"""Passive G1 RGB-D palm localization and calibration."""
import argparse
from collections import deque
from contextlib import nullcontext
from dataclasses import dataclass
import json
from pathlib import Path
import struct
import sys
import time

import numpy as np


PALM = [0, 5, 9, 13, 17]
FINGERS = [(5, 6, 7, 8), (9, 10, 11, 12), (13, 14, 15, 16), (17, 18, 19, 20)]
FRAME = "base_link"
COLOR_FRAME = "camera_color_optical_frame"
DEFAULT_MODEL = Path(__file__).resolve().parent / "models" / "hand_landmarker.task"


def emit(data):
    print(json.dumps(data, ensure_ascii=False, allow_nan=False), flush=True)


def read_exact(source, size):
    data = source.read(size)
    if len(data) == size:
        return data
    chunks = [data]
    remaining = size - len(data)
    while remaining:
        data = source.read(remaining)
        if not data:
            raise ValueError("Оборванный поток RGB-D")
        chunks.append(data)
        remaining -= len(data)
    return b"".join(chunks)


@dataclass
class Frame:
    timestamp_ms: float
    rgb: np.ndarray
    vertices: np.ndarray
    pixels: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray

    def surface(self, uv, radius, min_depth_m, max_depth_m):
        """Find the front surface locally, rejecting sparse and mixed depth."""
        mask = (np.abs(self.pixels[:, 0] - uv[0]) <= radius)
        mask &= np.abs(self.pixels[:, 1] - uv[1]) <= radius
        points = self.vertices[mask]
        points = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
        points = points @ self.rotation.T + self.translation
        if len(points) < 5:
            return None

        # A foreground mode can coexist with a few samples of the background.
        depths = points[:, 2]
        near = np.percentile(depths, 20)
        surface = points[np.abs(depths - near) <= 0.025]
        if len(surface) < max(5, 0.55 * len(points)):
            return None
        point = np.median(surface, axis=0)
        if not min_depth_m <= point[2] <= max_depth_m:
            return None
        return point


class Stream:
    def __init__(self, source):
        self.source = source
        if read_exact(source, 8) != b"G1RGBD01":
            raise ValueError("Неизвестный формат потока RGB-D")
        self.width, self.height, depth_width, depth_height = struct.unpack(
            "<4I", read_exact(source, 16)
        )
        if not all(0 < dimension <= 4096 for dimension in (
            self.width, self.height, depth_width, depth_height
        )):
            raise ValueError("Некорректные размеры кадров")
        self.count = depth_width * depth_height
        self.profile = {
            "model": self.read_label(),
            "serial": self.read_label(),
            "rgb_size": [self.width, self.height],
            "depth_size": [depth_width, depth_height],
        }
        extrinsics = np.frombuffer(read_exact(source, 48), dtype="<f4")
        self.rotation = extrinsics[:9].reshape((3, 3), order="F")
        self.translation = extrinsics[9:]
        self.profile["depth_to_color"] = extrinsics.tolist()

    def read_label(self):
        size, = struct.unpack("<I", read_exact(self.source, 4))
        if not 0 < size <= 256:
            raise ValueError("Некорректный заголовок потока RGB-D")
        return read_exact(self.source, size).decode()

    def __iter__(self):
        while timestamp := self.source.read(8):
            if len(timestamp) < 8:
                timestamp += read_exact(self.source, 8 - len(timestamp))
            timestamp_ms, = struct.unpack("<d", timestamp)
            rgb = np.frombuffer(
                read_exact(self.source, self.width * self.height * 3), dtype=np.uint8
            ).reshape((self.height, self.width, 3))
            vertices = np.frombuffer(
                read_exact(self.source, self.count * 12), dtype="<f4"
            ).reshape((-1, 3))
            texcoords = np.frombuffer(
                read_exact(self.source, self.count * 8), dtype="<f4"
            ).reshape((-1, 2))
            pixels = texcoords * np.array([self.width, self.height], dtype=np.float32)
            yield Frame(timestamp_ms, rgb, vertices, pixels, self.rotation, self.translation)


def vector(value):
    point = np.asarray(value, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError("Ожидались три конечные координаты в метрах")
    return point


def apply(transform, points):
    return points @ transform[:3, :3].T + transform[:3, 3]


def rigid_fit(source, target):
    source_center, target_center = source.mean(axis=0), target.mean(axis=0)
    offsets = source - source_center
    target_offsets = target - target_center
    for points in (offsets, target_offsets):
        spread = np.linalg.svd(points, compute_uv=False) / np.sqrt(len(points))
        if spread[1] < 0.02:
            raise ValueError("Калибровочные точки должны быть разнесены в двух направлениях")
    u, _, v = np.linalg.svd(offsets.T @ target_offsets)
    correction = np.diag([1, 1, np.linalg.det(v.T @ u.T)])
    rotation = v.T @ correction @ u.T
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = target_center - rotation @ source_center
    return transform


def calibrate(args):
    records = read_records(args.samples)
    if not records or any(row["profile"] != records[0]["profile"] for row in records):
        raise ValueError("Нужны отсчёты одной камеры с одинаковым профилем")
    if any(row["group"] not in ("fit", "check") for row in records):
        raise ValueError("Группа отсчёта должна быть fit или check")
    points = {}
    for group, minimum in (("fit", 6), ("check", 3)):
        batch = [row for row in records if row["group"] == group]
        base = np.array([vector(row["base_xyz_m"]) for row in batch])
        if len(np.unique(base, axis=0)) < minimum:
            raise ValueError(f"Нужно минимум {minimum} разных точек в группе {group}")
        points[group] = np.array([vector(row["color_xyz_m"]) for row in batch]), base
    check_distances = np.linalg.norm(
        points["check"][1][:, None, :] - points["fit"][1][None, :, :], axis=2
    )
    if np.any(check_distances < 0.02):
        raise ValueError("Контрольные точки должны отличаться от точек подгонки хотя бы на 2 см")
    low, high = vector(args.zone_min), vector(args.zone_max)
    if np.any(low >= high) or low[0] <= 0:
        raise ValueError("Нужны упорядоченные границы области перед базой (x > 0)")
    transform = rigid_fit(*points["fit"])
    metrics = {}
    for group, (camera, base) in points.items():
        if group == "check" and not np.all((base >= low) & (base <= high)):
            raise ValueError("Контрольные точки должны лежать внутри рабочей зоны")
        errors = np.linalg.norm(apply(transform, camera) - base, axis=1)
        metrics[group] = {
            "n": len(errors), "rmse_m": float(np.sqrt(np.mean(errors ** 2))),
            "max_m": float(errors.max()),
        }
    if any(metrics[group]["max_m"] > args.max_error_m for group in metrics):
        raise ValueError(f"Превышен допуск {args.max_error_m:.3f} м. Ошибки {metrics}")
    config = {
        "frame_id": FRAME, "profile": records[0]["profile"], "pose": args.pose,
        "T_base_color_optical": transform.tolist(),
        "zone_min_m": low.tolist(), "zone_max_m": high.tolist(), "calibration": metrics,
        "transform_source": "measured",
    }
    save_config(args.output, config)
    emit(metrics)


def save_config(path, config):
    with open(path, "x", encoding="utf-8") as output:
        json.dump(config, output, indent=2, ensure_ascii=False)
        output.write("\n")


def recording_pose(samples, first_ms, last_ms):
    times = np.array([sample["read_unix_ms"] for sample in samples], dtype=float)
    if len(times) < 2 or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Отсчёты пояса должны иметь возрастающие метки времени")
    first = np.searchsorted(times, first_ms, side="right") - 1
    last = np.searchsorted(times, last_ms)
    if first < 0 or last >= len(times) or np.max(np.diff(times[first:last + 1]), initial=0) > 150:
        raise ValueError("Телеметрия пояса не покрывает время записи RGB-D")
    covered = samples[first:last + 1]
    if any(sample["mode_machine"] != 5 or sample["mode_pr"] != 0 for sample in covered):
        raise ValueError("Для записи нужен G1 mode_machine=5 в режиме PR")
    angles = np.array([vector(sample["waist_rad"]) for sample in covered])
    span = np.ptp(angles, axis=0)
    if np.any(span > 0.02):
        raise ValueError("Во время записи изменились углы пояса. Нужен неподвижный корпус")
    return {
        "mode_machine": 5, "mode_pr": 0, "waist_rad": np.median(angles, axis=0).tolist(),
        "waist_span_rad": span.tolist(), "read_unix_ms": float(np.median(times[first:last + 1])),
        "samples": len(covered),
    }


def nominal_config(args):
    from g1_geometry import g1_camera_transform

    telemetry = json.loads(args.telemetry.read_text(encoding="utf-8"))
    with args.input.open("rb") as source:
        stream = Stream(source)
        timestamps = [frame.timestamp_ms for frame in stream]
    if not timestamps or "D435I" not in stream.profile["model"].upper():
        raise ValueError("Нужна запись RGB-D со встроенной D435i")
    if not np.isfinite(timestamps).all() or np.any(np.diff(timestamps) <= 0):
        raise ValueError("Время RGB-D кадров должно возрастать")
    if "samples" in telemetry:
        pose = recording_pose(telemetry["samples"], timestamps[0], timestamps[-1])
        pose_sync = "recorded"
    else:
        pose = telemetry
        if pose["mode_machine"] != 5 or pose["mode_pr"] != 0:
            raise ValueError("Профиль рассчитан для G1 mode_machine=5 с углами в режиме PR")
        if np.any(np.abs(vector(pose["waist_speed_rad_s"])) > 0.03):
            raise ValueError("Пояс двигался при считывании телеметрии")
        pose_sync = "snapshot"
    waist = vector(pose["waist_rad"])
    robot, matrix = g1_camera_transform(args.urdf, waist, stream.profile["depth_to_color"])
    if robot != "g1_29dof_rev_1_0_with_inspire_hand_FTP":
        raise ValueError("URDF не соответствует модели G1 с кистями Inspire FTP")
    low, high = vector(args.zone_min), vector(args.zone_max)
    if np.any(low >= high) or low[0] <= 0:
        raise ValueError("Нужны упорядоченные границы области перед базой (x > 0)")
    config = {
        "frame_id": FRAME, "base_urdf_link": "pelvis", "profile": stream.profile,
        "T_base_color_optical": matrix.tolist(), "zone_min_m": low.tolist(),
        "zone_max_m": high.tolist(), "transform_source": "urdf_nominal",
        "pose": pose, "pose_sync": pose_sync, "urdf_model": robot,
        "first_frame_timestamp_ms": timestamps[0], "last_frame_timestamp_ms": timestamps[-1],
    }
    save_config(args.output, config)
    emit(config)


def sample(args, stream):
    import cv2

    frame = next(iter(stream), None)
    if frame is None:
        raise ValueError("Нет кадров RGB-D")
    if args.pixel is None:
        xy = []
        window = "Click the center of the measured target"
        cv2.imshow(window, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR))

        def click(event, x, y, flags, userdata):
            if event == cv2.EVENT_LBUTTONDOWN:
                xy[:] = [x, y]

        cv2.setMouseCallback(window, click)
        try:
            while not xy:
                if cv2.waitKey(25) & 255 in (27, ord("q")) or (
                    cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1
                ):
                    return
        finally:
            cv2.destroyWindow(window)
    else:
        xy = args.pixel
    if not (0 <= xy[0] < stream.width and 0 <= xy[1] < stream.height):
        raise ValueError("Пиксель мишени вне кадра")
    point = frame.surface(xy, 5, args.min_depth_m, args.max_depth_m)
    if point is None:
        raise ValueError("В центре мишени нет устойчивой глубины")
    emit({
        "profile": stream.profile, "group": args.group,
        "base_xyz_m": vector(args.base).tolist(), "color_xyz_m": point.tolist(),
        "pixel": xy,
    })


def open_hand(world):
    points = np.array([(p.x, p.y, p.z) for p in world])
    if points.shape != (21, 3) or not np.isfinite(points).all():
        return False
    extended = 0
    for chain in FINGERS:
        finger = points[list(chain)]
        length = np.linalg.norm(np.diff(finger, axis=0), axis=1).sum()
        if length > 0 and np.linalg.norm(finger[-1] - finger[0]) >= 0.78 * length:
            extended += 1
    return extended >= 3


def palm_pixels(landmarks, width, height):
    return np.array([(landmarks[i].x * width, landmarks[i].y * height) for i in PALM])


def palm_center(frame, contour, min_depth, max_depth):
    height, width = frame.rgb.shape[:2]
    uv = contour.mean(axis=0)
    if not np.isfinite(contour).all() or np.any(contour < 0) or np.any(
        contour >= [width, height]
    ):
        return None, uv
    span = np.linalg.norm(contour[2] - contour[0])
    radius = float(np.clip(span * 0.11, 2, 7))
    center = frame.surface(uv, radius, min_depth, max_depth)
    # Use inward samples on both sides of the palm axis to confirm the center depth.
    anchors = []
    for anchor in contour:
        point = frame.surface(uv + 0.60 * (anchor - uv), max(2, 0.75 * radius),
                              min_depth, max_depth)
        if point is not None:
            anchors.append(point)
    if center is not None and sum(abs(point[2] - center[2]) < 0.04 for point in anchors) >= 2:
        return center, uv
    if len(anchors) >= 3:
        points = np.asarray(anchors)
        depth = points[:, 2]
        consistent = points[np.abs(depth - np.median(depth)) <= 0.025]
        if len(consistent) >= max(3, len(anchors) - 1):
            return np.median(consistent, axis=0), uv
    return None, uv


def hand_detector(model, confidence=0.50):
    import mediapipe as mp

    if not model.is_file():
        raise ValueError(f"Файл модели не найден: {model}")
    options = mp.tasks.vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(model)),
        num_hands=2,
        min_hand_detection_confidence=confidence,
        min_hand_presence_confidence=confidence,
    )
    return mp.tasks.vision.HandLandmarker.create_from_options(options)


def rgb_observations(detector, bgr):
    import cv2
    import mediapipe as mp

    height, width = bgr.shape[:2]
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    result = detector.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))
    hands = []
    for landmarks, world, handedness in zip(
        result.hand_landmarks, result.hand_world_landmarks, result.handedness
    ):
        contour = palm_pixels(landmarks, width, height)
        if not np.isfinite(contour).all() or np.any(contour < 0) or np.any(
            contour >= [width, height]
        ):
            continue
        hands.append({
            "pixel": contour.mean(axis=0).tolist(),
            "handedness": handedness[0].category_name if handedness else None,
            "open_hand": open_hand(world),
        })
    return hands


def show_rgb(frame, hands):
    import cv2

    window = "G1 Palm | RGB preview"
    for hand in hands:
        x, y = np.rint(hand["pixel"]).astype(int)
        color = (65, 220, 90) if hand["open_hand"] else (20, 190, 255)
        cv2.circle(frame, (x, y), 7, color, -1)
        label = "open palm" if hand["open_hand"] else "hand"
        cv2.putText(frame, label, (max(0, x - 40), max(20, y - 16)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    cv2.imshow(window, frame)
    return window


def detect_rgb(args):
    import cv2

    if args.frames is not None and args.frames < 1:
        raise ValueError("--frames должен быть положительным")
    if args.images and args.frames is not None:
        raise ValueError("--frames применяется только к камере или видео")
    capture = None
    try:
        if args.images:
            def images():
                for path in args.images:
                    frame = cv2.imread(str(path))
                    if frame is None:
                        raise ValueError(f"Не удалось прочитать изображение: {path}")
                    yield str(path), frame
            frames = images()
        else:
            source = str(args.video) if args.video else args.camera
            capture = cv2.VideoCapture(source)
            if not capture.isOpened():
                raise ValueError(f"Не удалось открыть RGB-источник: {source}")
            if args.camera is not None:
                capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

            def video_frames():
                index = 0
                while args.frames is None or index < args.frames:
                    ok, frame = capture.read()
                    if not ok:
                        if args.camera is not None or index == 0:
                            raise ValueError(f"Не удалось получить RGB-кадр: {source}")
                        break
                    index += 1
                    yield index, frame
            frames = video_frames()

        with hand_detector(args.model) as detector:
            for name, frame in frames:
                hands = rgb_observations(detector, frame)
                emit({"mode": "rgb", "frame": name, "hands": hands})
                if args.preview:
                    window = show_rgb(frame, hands)
                    while True:
                        key = cv2.waitKey(25 if args.images else 1) & 255
                        if key in (27, ord("q")) or cv2.getWindowProperty(
                            window, cv2.WND_PROP_VISIBLE
                        ) < 1:
                            return
                        if not args.images or key in (13, 32):
                            break
    finally:
        if capture is not None:
            capture.release()
        if args.preview:
            cv2.destroyAllWindows()


def load_zone(path, profile):
    config = json.loads(path.read_text(encoding="utf-8"))
    if config["profile"] != profile or config["frame_id"] != FRAME:
        raise ValueError("Калибровка относится к другому профилю камеры или фрейму")
    transform = np.asarray(config["T_base_color_optical"], dtype=float)
    low, high = vector(config["zone_min_m"]), vector(config["zone_max_m"])
    if transform.shape != (4, 4) or not np.isfinite(transform).all() or not (
        np.allclose(transform[3], [0, 0, 0, 1]) and
        np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5) and
        np.isclose(np.linalg.det(transform[:3, :3]), 1) and
        np.all(low < high) and low[0] > 0
    ):
        raise ValueError("Некорректное преобразование или границы рабочей зоны")
    return (transform, low, high), config.get("transform_source", "measured")


def zone_roi(frame, zone):
    transform, low, high = zone
    height, width = frame.rgb.shape[:2]
    points, pixels = frame.vertices[::8], frame.pixels[::8]
    valid = (points[:, 2] > 0) & np.all(pixels >= 0, axis=1)
    valid &= np.all(pixels < [width, height], axis=1) & np.any(pixels > 0, axis=1)
    camera = points[valid] @ frame.rotation.T + frame.translation
    base = apply(transform, camera)
    pixels = pixels[valid][np.all((base >= low) & (base <= high), axis=1)]
    if not len(pixels):
        return None
    start, stop = pixels.min(axis=0), pixels.max(axis=0)
    span = float((stop - start).max())
    # The region can intersect only the palm surface. Keep context for fingers and wrist.
    side = int(np.ceil(max(0.5 * min(width, height), span + max(80, 0.5 * span))))
    size = np.minimum(side, [width, height])
    origin = np.clip(np.floor((start + stop - size) / 2), 0, [width, height] - size)
    return tuple(int(value) for value in np.r_[origin, size])


def locate_palms(detector, frame, image, zone, args, offset=(0, 0), inverse=None):
    import mediapipe as mp

    height, width = image.shape[:2]
    result = detector.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=image))
    status = "no_hand"
    found = []
    for landmarks, world in zip(result.hand_landmarks, result.hand_world_landmarks):
        if not open_hand(world):
            if status == "no_hand":
                status = "hand_not_open"
            continue
        contour = palm_pixels(landmarks, width, height)
        if inverse is not None:
            contour = contour @ inverse[:, :2].T + inverse[:, 2]
        camera, uv = palm_center(frame, contour + offset, args.min_depth_m, args.max_depth_m)
        if camera is None:
            if status in ("no_hand", "hand_not_open"):
                status = "no_depth"
            continue
        if zone is None:
            found.append((uv, camera))
            continue
        transform, low, high = zone
        base = apply(transform, camera)
        if np.any(base < low) or np.any(base > high):
            status = "outside_zone"
            continue
        found.append((uv, base))
    return status, found


def detect_frame(detector, frame, zone, args, deadline=None, search_phase=0):
    import cv2

    status, found = ("no_hand", [])
    if args.roi is None:
        status, found = locate_palms(detector, frame, frame.rgb, zone, args)
        if found or zone is None:
            return status, found
    height, width = frame.rgb.shape[:2]
    roi = args.roi if args.roi is not None else zone_roi(frame, zone)
    if roi is not None:
        x, y, width, height = roi
        crop = np.ascontiguousarray(frame.rgb[y:y + height, x:x + width])
    else:
        x, y, crop = 0, 0, frame.rgb
    variants = [(crop, (x, y), False, angle) for angle in (0, 180, 90, -90)]
    if args.roi is None:
        lab = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2LAB)
        lab[:, :, 0] = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(lab[:, :, 0])
        contrast = cv2.cvtColor(lab, cv2.COLOR_LAB2RGB)
        lut = np.rint((np.arange(256) / 255.0) ** 1.65 * 255.0).astype(np.uint8)
        darker = cv2.LUT(frame.rgb, lut)
        variants.extend((image, (0, 0), mirror, angle) for image, mirror, angle in (
            (darker, False, 0), (contrast, False, -150), (frame.rgb, True, 60),
            (frame.rgb, True, -150), (contrast, False, 30), (contrast, True, 90),
            (darker, False, -30), (frame.rgb, False, 180),
        ))
    statuses = ("no_hand", "hand_not_open", "no_depth", "outside_zone")
    if deadline is not None:
        # Retry different views over successive frames without delaying the next RGB-D pair.
        offset = search_phase % len(variants)
        variants = variants[offset:] + variants[:offset]
    for image, offset, mirror, angle in variants:
        if deadline is not None and time.monotonic() >= deadline:
            break
        height, width = image.shape[:2]
        scale = 0.83 if offset == (0, 0) else min(0.9, width / height, height / width)
        if angle == 180:
            scale = 0.82
        rotation = cv2.getRotationMatrix2D((width / 2, height / 2), angle, scale)
        if mirror:
            image = cv2.flip(image, 1)
        image = cv2.warpAffine(image, rotation, (width, height), borderValue=(128, 128, 128))
        inverse = cv2.invertAffineTransform(rotation)
        if mirror:
            inverse[0] *= -1
            inverse[0, 2] += width - 1
        candidate_status, found = locate_palms(
            detector, frame, image, zone, args, offset=offset, inverse=inverse
        )
        if found:
            return candidate_status, found
        if statuses.index(candidate_status) > statuses.index(status):
            status = candidate_status
    return status, found


def detect(args, stream):
    zone, source = load_zone(args.calibration, stream.profile) if args.calibration else (None, None)
    frame_id = FRAME if zone is not None else COLOR_FRAME
    if args.roi is not None:
        x, y, width, height = args.roi
        if x < 0 or y < 0 or width < 32 or height < 32 or (
            x + width > stream.width or y + height > stream.height
        ):
            raise ValueError("ROI должна помещаться в RGB-кадр и быть не меньше 32×32 пикселей")
    if args.preview:
        import cv2
    recent = deque(maxlen=3)
    last_detection_ms = None
    try:
        with hand_detector(args.model, confidence=0.35) as detector:
            for frame in stream:
                status, found = detect_frame(detector, frame, zone, args)
                row = {"frame_id": frame_id, "timestamp_ms": frame.timestamp_ms}
                if source is not None:
                    row["transform_source"] = source
                if len(found) == 1:
                    uv, point = found[0]
                    status = "detected"
                    if last_detection_ms is not None and (
                        not 0 < frame.timestamp_ms - last_detection_ms <= 750 or
                        np.linalg.norm(point - recent[-1]) > 0.10
                    ):
                        recent.clear()
                    last_detection_ms = frame.timestamp_ms
                    recent.append(point)
                    row["xyz_raw_m"] = point.tolist()
                    point = np.median(np.asarray(recent), axis=0)
                    row["xyz_m"] = point.tolist()
                    row["pixel"] = uv.tolist()
                elif found:
                    status = "multiple_palms"
                    last_detection_ms = None
                    recent.clear()
                emit(dict(row, status=status))

                if args.preview:
                    display = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
                    label = status
                    if len(found) == 1:
                        cv2.circle(display, tuple(np.rint(uv).astype(int)), 6, (0, 255, 0), -1)
                        label = frame_id + "  " + "  ".join(f"{v:+.3f}" for v in point) + " m"
                    cv2.putText(display, label, (12, 30), cv2.FONT_HERSHEY_SIMPLEX,
                                0.65, (0, 255, 0), 2)
                    cv2.imshow("G1 palm", display)
                    if cv2.waitKey(1) & 255 in (27, ord("q")) or (
                        cv2.getWindowProperty("G1 palm", cv2.WND_PROP_VISIBLE) < 1
                    ):
                        break
    finally:
        if args.preview:
            cv2.destroyAllWindows()


def read_records(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def check(args):
    centers = []
    passed = True
    for path in args.logs:
        frames = read_records(path)
        stamps = [row["timestamp_ms"] for row in frames]
        if any(row["frame_id"] != FRAME for row in frames) or len(set(stamps)) != len(stamps):
            raise ValueError(f"{path}: другой фрейм или повторные RGB-кадры")
        detected = [vector(row["xyz_m"]) for row in frames if row["status"] == "detected"]
        ratio = len(detected) / max(1, len(frames))
        center = np.median(detected, axis=0) if detected else None
        jitter = float(np.percentile(np.linalg.norm(detected - center, axis=1), 95)
                       ) if center is not None else None
        accepted = len(frames) >= 20 and ratio >= 0.70 and jitter is not None and jitter <= 0.04
        emit({"pose_log": str(path), "frames": len(frames), "detected": len(detected),
              "median_xyz_m": center.tolist() if center is not None else None,
              "jitter_p95_m": jitter, "passed": accepted})
        passed &= accepted
        if center is not None:
            centers.append(center)
    separation = min((float(np.linalg.norm(a - b)) for i, a in enumerate(centers)
                      for b in centers[i + 1:]), default=None)
    passed = passed and separation is not None and separation >= 0.05
    emit({"passed": passed, "min_pose_separation_m": separation})
    return 0 if passed else 1


def positive(value):
    number = float(value)
    if not np.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("ожидается конечное положительное число")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    probe = sub.add_parser("probe", help="проверить наличие RGB-D кадров и глубины")
    picker = sub.add_parser("sample", help="снять соответствие точки в оптике и базе")
    picker.add_argument("--base", nargs=3, required=True, type=float, metavar=("X", "Y", "Z"))
    picker.add_argument("--group", choices=("fit", "check"), required=True)
    picker.add_argument("--pixel", type=int, nargs=2, metavar=("U", "V"))
    fit = sub.add_parser("calibrate", help="вычислить и проверить T_base_color_optical")
    fit.add_argument("samples", type=Path)
    fit.add_argument("output", type=Path)
    fit.add_argument("--zone-min", type=float, nargs=3, required=True)
    fit.add_argument("--zone-max", type=float, nargs=3, required=True)
    fit.add_argument("--pose", required=True)
    fit.add_argument("--max-error-m", type=positive, default=0.035)
    nominal = sub.add_parser("nominal", help="рассчитать приближённую привязку из URDF G1")
    nominal.add_argument("--input", type=Path, required=True)
    nominal.add_argument("--urdf", type=Path, required=True)
    nominal.add_argument("--telemetry", type=Path, required=True)
    nominal.add_argument("--zone-min", type=float, nargs=3, required=True)
    nominal.add_argument("--zone-max", type=float, nargs=3, required=True)
    nominal.add_argument("output", type=Path)
    run = sub.add_parser("detect", help="выводить JSONL с координатами ладони")
    reference = run.add_mutually_exclusive_group(required=True)
    reference.add_argument("--calibration", type=Path)
    reference.add_argument("--camera-frame", action="store_true",
                           help="диагностика в оптических координатах RGB-камеры")
    run.add_argument("--roi", type=int, nargs=4, metavar=("X", "Y", "WIDTH", "HEIGHT"),
                     help="ограничить поиск областью RGB-кадра")
    run.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    run.add_argument("--preview", action="store_true")
    rgb = sub.add_parser("rgb", help="локальная проверка детекции по RGB")
    rgb_source = rgb.add_mutually_exclusive_group(required=True)
    rgb_source.add_argument("--images", type=Path, nargs="+")
    rgb_source.add_argument("--video", type=Path)
    rgb_source.add_argument("--camera", type=int)
    rgb.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    rgb.add_argument("--preview", action="store_true")
    rgb.add_argument("--frames", type=int)
    verify = sub.add_parser("check", help="проверить три отдельных записи положений ладони")
    verify.add_argument("logs", type=Path, nargs=3)
    for command in (probe, picker, run):
        command.add_argument("--input", type=Path, help="RGB-D запись вместо stdin")
    for command in (picker, run):
        command.add_argument("--min-depth-m", type=positive, default=0.25)
        command.add_argument("--max-depth-m", type=positive, default=2.0)

    args = parser.parse_args()
    try:
        if args.command == "calibrate":
            calibrate(args)
        elif args.command == "nominal":
            nominal_config(args)
        elif args.command == "check":
            return check(args)
        elif args.command == "rgb":
            detect_rgb(args)
        else:
            if args.command in ("sample", "detect") and args.min_depth_m >= args.max_depth_m:
                raise ValueError("Минимальная глубина должна быть меньше максимальной")
            with args.input.open("rb") if args.input else nullcontext(sys.stdin.buffer) as source:
                stream = Stream(source)
                if args.command == "detect":
                    detect(args, stream)
                elif args.command == "sample":
                    sample(args, stream)
                else:
                    counts = [int(np.count_nonzero(f.vertices[:, 2] > 0)) for f in stream]
                    emit({"profile": stream.profile, "frames": len(counts),
                          "valid_depth_points": counts})
                    return 0 if counts and all(counts) else 1
    except (KeyError, ValueError, OSError, RuntimeError, ImportError, struct.error) as error:
        print(f"G1 palm: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
