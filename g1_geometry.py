"""Forward kinematics for the camera mount in a G1 URDF."""

import xml.etree.ElementTree as ET

import numpy as np


COLOR_OPTICAL_IN_BODY = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
WAIST_JOINTS = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")


def rotation_about(axis, angle):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if not np.isfinite(norm) or norm <= 0:
        raise ValueError("Некорректная ось сустава в URDF")
    axis = axis / norm
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return (np.cos(angle) * np.eye(3) +
            (1 - np.cos(angle)) * np.outer(axis, axis) + np.sin(angle) * cross)


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def urdf_path(robot, root, tip, positions):
    """Return T_root_tip for an explicit set of articulated joint positions."""
    by_child = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
    chain = []
    seen = set()
    while tip != root:
        if tip in seen or tip not in by_child:
            raise ValueError(f"В URDF нет цепочки от {root} к {tip}")
        seen.add(tip)
        joint = by_child[tip]
        chain.append(joint)
        tip = joint.find("parent").get("link")

    matrix = np.eye(4)
    for joint in reversed(chain):
        origin = joint.find("origin")
        attrs = {} if origin is None else origin.attrib
        xyz = [float(v) for v in attrs.get("xyz", "0 0 0").split()]
        roll, pitch, yaw = [float(v) for v in attrs.get("rpy", "0 0 0").split()]
        rotation = (rotation_about([0, 0, 1], yaw) @ rotation_about([0, 1, 0], pitch)
                    @ rotation_about([1, 0, 0], roll))
        matrix = matrix @ transform(rotation, xyz)
        if joint.get("type") == "fixed":
            continue
        name = joint.get("name")
        if joint.get("type") not in ("revolute", "continuous") or name not in positions:
            raise ValueError(f"Нужна измеренная позиция поворотного сустава {name}")
        angle = positions[name]
        limit = joint.find("limit")
        if not np.isfinite(angle) or (limit is not None and
                                     not float(limit.get("lower", "-inf")) <= angle <=
                                     float(limit.get("upper", "inf"))):
            raise ValueError(f"Положение {name} вне пределов URDF")
        axis = joint.find("axis")
        axis_xyz = "1 0 0" if axis is None else axis.get("xyz")
        matrix = matrix @ transform(rotation_about([float(v) for v in axis_xyz.split()], angle),
                                    [0, 0, 0])
    return matrix


def g1_camera_transform(urdf, waist, depth_to_color):
    robot = ET.parse(urdf).getroot()
    return robot.get("name"), g1_camera_matrix(robot, waist, depth_to_color)


def g1_camera_matrix(robot, waist, depth_to_color):
    joints = dict(zip(WAIST_JOINTS, waist))
    if len(joints) != 3:
        raise ValueError("Ожидались три угла пояса G1")
    mount = urdf_path(robot, "pelvis", "d435_link", joints)
    extrinsics = np.asarray(depth_to_color, dtype=float)
    if extrinsics.shape != (12,) or not np.isfinite(extrinsics).all():
        raise ValueError("В профиле камеры нет заводского преобразования глубина–RGB")
    depth_in_mount = transform(COLOR_OPTICAL_IN_BODY, [0, 0, 0])
    color_from_depth = transform(extrinsics[:9].reshape((3, 3), order="F"), extrinsics[9:])
    # The nominal URDF mount is used as the depth origin. Physical offsets require a check.
    return mount @ depth_in_mount @ np.linalg.inv(color_from_depth)
