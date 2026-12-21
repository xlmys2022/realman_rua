"""腕部 D435 与历史录像共用同一条像素到 Base 的计算链。"""

import json
import time
from dataclasses import dataclass
from uuid import uuid4

import cv2
import numpy as np


class FrameUnavailable(Exception):
    """流仍在更新，但这次配对或深度不可用。"""
    code = "FRAME_UNAVAILABLE"


def rotation(rpy):
    """RealMan 固定轴 XYZ 欧拉角，Rz @ Ry @ Rx。"""
    a, b, c = np.cos(rpy)
    x, y, z = np.sin(rpy)
    return np.array([[c*b, c*y*x-z*a, c*y*a+z*x],
                     [z*b, z*y*x+c*a, z*y*a-c*x],
                     [-y, b*x, b*a]])


def angle(r, s):
    """旋转距离（度），不受欧拉角跨 ±π 影响。"""
    return float(np.degrees(np.arccos(np.clip((np.trace(r.T @ s) - 1) / 2, -1, 1))))


def wrist(rpy, reference):
    """相对 Yaw、去掉 Yaw 后的偏差和工具 Y 在 Base XY 的实际方位，单位度。"""
    r = rotation(rpy)
    delta = np.arctan2(r[1, 0], r[0, 0]) - np.arctan2(reference[1, 0], reference[0, 0])
    yaw = float((np.degrees(delta) + 180) % 360 - 180)
    return dict(yaw_deg=yaw, tilt_error_deg=angle(r, rotation([0, 0, delta]) @ reference),
                grip_axis_deg=float(np.degrees(np.arctan2(r[1, 1], r[0, 1]))))


def transform(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1])
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1)):
        raise ValueError("外参不是有效的刚体变换")
    return t


@dataclass
class Observation:
    rgb: np.ndarray
    depth: np.ndarray
    K: np.ndarray
    pose: list
    stamp: float
    camera: dict
    state: dict | None = None  # 真机拍摄时的臂爪反馈，供授权复核起点

    def expired(self):
        return time.monotonic() >= self.expires_at

    def __post_init__(self):
        if (self.rgb.shape != (480, 640, 3) or self.rgb.dtype != np.uint8
                or self.depth.shape != (480, 640) or self.K.shape != (3, 3)
                or not np.isfinite(self.K).all() or min(self.K[0, 0], self.K[1, 1]) <= 0
                or len(self.pose) != 6 or not np.isfinite(self.pose).all() or not np.isfinite(self.stamp)):
            raise ValueError("图像、内参或拍摄位姿无效")
        self.id = uuid4().hex
        self.expires_at = self.stamp + 90
        # 控制器回读的是 Grip_plus，不再叠加 256 mm 工具偏移。
        tcp = np.eye(4)
        tcp[:3, :3] = rotation(self.pose[3:])
        tcp[:3, 3] = self.pose[:3]
        self.optical = tcp @ transform(self.camera["T_tcp_color"])
        self.leveling = transform(self.camera["base_leveling"])
        if type(self.camera["apply_leveling"]) is not bool:
            raise ValueError("必须明确选择视觉水平校正开关")

    def png(self):
        ok, buf = cv2.imencode(".png", cv2.cvtColor(self.rgb, cv2.COLOR_RGB2BGR))
        if not ok:
            raise ValueError("RGB 编码失败")
        return buf.tobytes()

    def point(self, u, v):
        if type(u) is not int or type(v) is not int or not (0 <= u < 640 and 0 <= v < 480):
            raise ValueError("必须使用原图整数像素，u=0..639，v=0..479")
        # 必须有中心点的真实深度，拒绝空洞和跨越不同表面的邻域。
        z = float(self.depth[v, u])
        patch = self.depth[max(0, v-2):v+3, max(0, u-2):u+3]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if not np.isfinite(z) or z <= 0 or valid.size < 0.7 * patch.size:
            raise ValueError("无有效深度，请另选像素或重新观察")
        median = float(np.median(valid))
        if np.ptp(valid) > 0.008 or abs(z - median) > 0.004:
            raise ValueError("局部深度不连续，请选表面内部的像素")
        ray = np.linalg.solve(self.K, [u, v, 1])
        raw = self.optical @ np.r_[ray * z, 1]
        leveled = self.leveling @ raw
        if not np.isfinite(leveled).all():
            raise ValueError("坐标转换无效")
        corrected = self.camera["apply_leveling"]
        return dict(observation_id=self.id, pixel=[u, v], depth_m=z, median_depth_m=median,
                    xyz_base_m=(leveled if corrected else raw)[:3].tolist(),
                    raw_base_m=raw[:3].tolist(), leveled_base_m=leveled[:3].tolist(),
                    leveling_applied=corrected)


def replay(path, index, config):
    """只读导入旧项目已对齐的 RGB-D 数据，不启动任何 SDK。"""
    with np.load(path, allow_pickle=False) as data:
        meta = json.loads(data["metadata"].item())
        cam, arm = config["camera"], config["arm"]
        frames = meta["active_frames"]
        if (meta["camera"]["serial"] != cam["serial"]
                or meta["calibration_sha256"] != cam["source_sha256"]
                or frames["work"]["name"] != "Base" or not np.allclose(frames["work"]["pose"], 0)
                or frames["tool"]["name"] != arm["tool"]
                or not np.allclose(frames["tool"]["pose"], arm["tool_pose"])
                or not np.allclose(data["K"], meta["camera"]["intrinsics"])):
            raise ValueError("录像与标定、内参或活动坐标系不匹配")
        return Observation(data["rgb"][index], data["depth_m"][index], data["K"],
                           data["controller_pose_m_rad"][index].tolist(),
                           float(data["host_received_s"][index]), cam)


class Camera:
    def __init__(self, config):
        self.config = config
        self.pipeline = None
        self.last = (-1, -1)
        self.last_seen = 0.

    def start(self):
        import pyrealsense2 as rs

        cfg = rs.config()
        cfg.enable_device(self.config["serial"])
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
        cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        pipeline = rs.pipeline()
        profile = pipeline.start(cfg)
        self.pipeline = pipeline
        self.align = rs.align(rs.stream.color)
        color = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color.get_intrinsics()
        # 本机 640×480 彩色流实测畸变系数为零。更换相机或流参数须重新核验。
        if (profile.get_device().get_info(rs.camera_info.serial_number) != self.config["serial"]
                or any(intr.coeffs) or (intr.width, intr.height) != (640, 480)):
            raise RuntimeError("相机序列号、分辨率或畸变参数不匹配")
        self.K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1.]])
        # align 只重排 Z16 像素，仍需将深度相机光轴 Z 转为彩色光轴 Z。
        ext = color.get_extrinsics_to(profile.get_stream(rs.stream.depth))
        r = np.array(ext.rotation).reshape(3, 3, order="F")
        v, u = np.indices((480, 640), dtype=np.float32)
        self.offset = ext.translation[2]
        self.factor = (r[2, 0] * (u-intr.ppx)/intr.fx
                       + r[2, 1] * (v-intr.ppy)/intr.fy + r[2, 2])
        if (not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or not np.isfinite(self.offset)
                or not np.isfinite(self.factor).all() or self.factor.min() <= 0):
            raise RuntimeError("深度流外参异常")
        for _ in range(120):
            pipeline.wait_for_frames(2000)
        self.last_seen = time.monotonic()

    def _fresh(self, frames):
        if not frames:
            return
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if color and depth:
            numbers = color.get_frame_number(), depth.get_frame_number()
            if all(a > b for a, b in zip(numbers, self.last)):
                # 帧号推进即有流活性，时间配对、曝光和深度只决定能否定位。
                self.last, self.last_seen = numbers, time.monotonic()
                return color, depth

    def heartbeat(self, *, idle=False):
        """运动期间不等帧。未授权的检查可能相隔很久。"""
        if self._fresh(self.pipeline.poll_for_frames()) or time.monotonic() - self.last_seen <= 0.6:
            return
        if idle:
            ok, frames = self.pipeline.try_wait_for_frames(200)
            if ok and self._fresh(frames):
                return
        raise RuntimeError("RGB-D 流超过 600 ms 未更新")

    def close(self):
        if self.pipeline is not None:
            self.pipeline.stop()
            self.pipeline = None

    def observe(self, before, deadline):
        start = time.monotonic()
        self._fresh(self.pipeline.poll_for_frames())  # 丢弃已排队的旧帧
        while (remaining_ms := int((deadline - time.monotonic()) * 1000)) > 0:
            ok, frames = self.pipeline.try_wait_for_frames(min(200, remaining_ms))
            if not ok or not (pair := self._fresh(frames)):
                continue
            received = self.last_seen
            if received > deadline:
                break
            wall = time.time()
            clocks = [f.get_frame_timestamp_domain().name for f in pair]
            stamps = np.array([f.get_timestamp() for f in pair]) / 1000
            if clocks[0] != clocks[1] or not np.isfinite(stamps).all() or np.ptp(stamps) > 0.038:
                continue
            if clocks[0] in ("global_time", "system_time"):
                exposure = stamps - wall + received
                if exposure.min() < start or exposure.max() > received + 0.005:
                    continue
            elif received - start < 0.07:  # 硬件时钟不能与主机直接比较，等待两个帧周期
                continue
            color, depth = pair
            return self._decode(frames, color, depth, received, before)
        raise FrameUnavailable("500 ms 内未取得配对的新帧，请重新观察")

    def _decode(self, frames, color, depth, received, before):
        rgb = np.asanyarray(color.get_data()).copy()
        aligned = self.align.process(frames).get_depth_frame()
        z16 = np.asanyarray(aligned.get_data())
        scale = depth.get_units()
        if not np.isfinite(scale) or scale <= 0 or z16.dtype != np.uint16 or z16.shape != (480, 640):
            raise ValueError("深度比例或格式异常")
        z = (z16.astype(np.float32) * scale - self.offset) / self.factor
        z[(z16 == 0) | (z <= 0)] = 0
        if not np.any(np.isfinite(z) & (z > 0)) or np.ptp(rgb) == 0:
            raise FrameUnavailable("整帧无有效深度或彩色图像无变化")
        return Observation(rgb, z, self.K, before["pose_m_rad"], received, self.config, before)
