"""RealMan 单连接。只有经过现场使能的受检动作可以写控制器。"""

import os
import pwd
import secrets
import sys
import time
from contextlib import contextmanager
from ctypes import byref
from threading import Event, RLock, Thread

import numpy as np

from camera import rotation


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def checked(operation, code):
    check(code == 0, f"{operation} 失败，SDK 返回 {code}")


def vector(values, size=6):
    a = np.asarray(values, dtype=float)
    check(a.shape == (size,) and np.isfinite(a).all(), "向量长度错误或有非有限值")
    return a


def angle(r, s):
    """比较真实旋转角，避免欧拉角在 ±π 附近跳变。"""
    return np.degrees(np.arccos(np.clip((np.trace(r.T @ s) - 1) / 2, -1, 1)))


class Robot:
    def __init__(self, config):
        self.config = config
        self.arm = config["arm"]
        self.jaw = config["gripper"]
        self.space = config["workspace"]
        self.client = None
        self.lock = RLock()
        self.shutdown = Event()
        self.enabled = False
        self.fault = None
        self.ticket = None
        self.monitor = None
        self.expected_hold = None

    def connect(self):
        from Robotic_Arm import rm_robot_interface as sdk

        self.sdk = sdk
        checked("初始化", sdk.rm_init(sdk.rm_thread_mode_e.RM_SINGLE_MODE_E))
        client = sdk.RoboticArm()
        client.rm_set_timeout(self.arm["timeout_ms"])
        handle = client.rm_create_robot_arm(self.arm["ip"], self.arm["port"])
        check(handle.id > 0, "连接 RealMan 失败")
        self.client = client
        info = sdk.rm_robot_info_t()
        checked("读取型号", sdk.rm_get_robot_info(client.handle, byref(info)))
        check((info.arm_model, info.force_type, info.arm_dof, info.robot_controller_version)
              == (3, 3, 6, 3), "要求 RML63II-6FB、三代控制器")
        self._frames()

    def close(self):
        self.shutdown.set()
        if self.monitor:
            self.monitor.join()
        with self.lock:
            self.enabled = False
            if self.client is not None:
                checked("断开连接", self.client.rm_delete_robot_arm())
                self.client = None

    def _read(self, name, *args):
        code, value = getattr(self.client, name)(*args)
        checked(name, code)
        return value

    def _frames(self):
        work = self._read("rm_get_current_work_frame")
        tool = self._read("rm_get_current_tool_frame")
        check(work["name"] == "Base" and np.allclose(vector(work["pose"]), 0, atol=1e-6),
              "必须使用原点为零的 Base")
        check(tool["name"] == self.arm["tool"] == "Grip_plus"
              and np.allclose(vector(tool["pose"]), self.arm["tool_pose"], atol=1e-6)
              and abs(tool["payload"] - self.arm["payload_kg"]) < 0.001,
              "Grip_plus 工具或负载不符")

    def _feedback(self):
        began = time.monotonic()
        raw = self._read("rm_get_current_arm_state")
        pose, q = vector(raw["pose"]), vector(raw["joint"])
        errors = [int(x) for x in raw["err"]["err"]]
        check(len(errors) == raw["err"]["err_len"], "机械臂错误码回包无效")
        g = self._read("rm_get_gripper_state")
        pos = g["actpos"]
        axis = self.jaw["feedback_raw"]
        gap = None
        if axis[0] <= pos <= axis[-1]:
            gap = round(float(np.interp(pos, axis, self.jaw["gap_mm"])), 2)
        trajectory = self.client.rm_get_arm_current_trajectory()
        checked("轨迹查询", trajectory["return_code"])
        stage = self._read("rm_get_collision_stage")
        check(time.monotonic() - began <= 0.35, "臂爪状态回读超时")
        return dict(pose_m_rad=pose.tolist(), joint_deg=q.tolist(), errors=errors,
                    trajectory=trajectory["trajectory_type"],
                    collision_stage=stage,
                    gripper=dict(online=g["status"], enabled=g["enable_state"], mode=g["mode"],
                                 error=g["error"], opening_raw=pos, gap_mm_estimate=gap,
                                 force_g=g["current_force"]))

    def _holding(self, g):
        lo, hi = self.jaw["held_raw"]
        low_force, high_force = self.jaw["held_force_g"]
        return (g["mode"] == 6 and lo <= g["opening_raw"] <= hi
                and low_force <= g["force_g"] <= high_force)

    @staticmethod
    def _open(g):
        return g["mode"] == 1 and 999 <= g["opening_raw"] <= 1001

    def _inside(self, p):
        return np.all(self.low <= p) and np.all(p <= self.high)

    def _safe(self, s, *, moving=False, changing_jaw=False):
        g = s["gripper"]
        check(not any(s["errors"]) and s["trajectory"] in ((0, 2) if moving else (0,)),
              "机械臂报警或非预期轨迹")
        check(g["online"] == g["enabled"] == 1 and g["error"] == 0
              and g["mode"] in range(1, 7), "夹爪离线、报警或模式异常")
        check(changing_jaw or self._open(g) or self._holding(g), "夹持不确定或开爪未到位")
        if not changing_jaw and self.expected_hold is not None:
            check(self._holding(g) == self.expected_hold, "未发出开合指令但夹持状态发生变化")
        check(s["collision_stage"] == self.arm["collision_stage"] > 0, "碰撞防护等级不符")
        q = vector(s["joint_deg"])
        check(np.all(self.qmin <= q) and np.all(q <= self.qmax), "关节超限")
        pose = s["pose_m_rad"]
        check(self._inside(pose[:3]), "实测 TCP 超出验收区")
        check(angle(rotation(pose[3:]), self.reference) <= 3, "超出验收腕姿")

    def _interlocks(self):
        self._frames()
        check(self._read("rm_get_arm_run_mode") == 1, "控制器不在真实模式")
        check(self._read("rm_get_self_collision_enable") is True, "控制器自碰撞保护未启用")
        check(all(x == 1 for x in vector(self._read("rm_get_joint_en_state"))), "关节未全部使能")
        self.qmin = vector(self._read("rm_get_joint_min_pos")) + 1
        self.qmax = vector(self._read("rm_get_joint_max_pos")) - 1
        check(np.all(self.qmin < self.qmax), "关节限位无效")

    def _configure(self):
        accepted = self.space["accepted"]
        check(isinstance(accepted, dict), "未填写现场验收内区，禁止使能")
        self.low, self.high = (vector(p, 3) for p in accepted["box_m"])
        lo, hi = self.space["candidate_m"]
        check(np.all(self.low >= lo) and np.all(self.high <= hi) and np.all(self.low < self.high),
              "验收区必须在候选范围内")
        self.floor, self.ceiling = vector(self.space["supported_z_m"], 2)
        self.clearance = float(self.space["lateral_min_z_m"])
        check(self.space["table_z_m"] < self.floor < self.ceiling < self.clearance
              and self.low[2] >= self.space["table_z_m"] + 0.012 - 1e-9, "桌面净空参数错误")
        check(accepted["profile"] in ("trial", "normal"), "未知验收档位")
        self.limits = self.config["limits"][accepted["profile"]]
        for band in ("free", "cautious"):
            speed, pct, step = self.limits[band]
            cap = (10, 3, 25) if band == "cautious" else (25, 8, 80)
            if accepted["profile"] == "trial":
                cap = (4, 1, 10)
            check(type(pct) is int and all(0 < x <= y for x, y in zip((speed, pct, step), cap)),
                  "限速或步长设置越界")
        check(self.jaw["speed"] == 100 and self.jaw["force"] == 50, "夹爪参数未经验证")
        self.reference = rotation(self.space["reference_rpy_rad"])

    def check_site(self):
        self._configure()
        check(pwd.getpwuid(os.geteuid()).pw_name == "rua-service", "仅限独立现场服务账户")
        check(sys.stdin.isatty() and not self.enabled and self.fault is None, "需要现场终端和新会话")

    def enable(self):
        self.check_site()
        self._interlocks()
        initial = self._feedback()
        self._safe(initial)
        self._path(initial, np.array(initial["pose_m_rad"][:3]))
        print("验收范围和限值", self.space["accepted"], self.limits, flush=True)
        check(input("确认物理急停、人员隔离和扫掠净空有效。输入 ENABLE 允许本次会话自主运动 > ")
              == "ENABLE", "未使能")
        self._interlocks()
        current = self._feedback()
        self._safe(current)
        check(np.max(abs(np.subtract(initial["joint_deg"], current["joint_deg"]))) <= 0.05
              and initial["gripper"]["mode"] == current["gripper"]["mode"], "确认期间设备状态变化")
        self.expected_hold = self._holding(current["gripper"])
        self.enabled = True
        self.monitor = Thread(target=self._watch, daemon=True)
        self.monitor.start()

    def _trip(self, reason):
        """先锁定，再尽力停止机械臂。绝不自动松爪或恢复运动。"""
        self.enabled = False
        self.ticket = None
        self.fault = str(reason) or type(reason).__name__
        try:
            checked("受控停止", self.client.rm_set_arm_stop())
            previous = None
            for _ in range(5):
                s = self._feedback()
                q = vector(s["joint_deg"])
                if s["trajectory"] == 0 and previous is not None and np.max(abs(q-previous)) < 0.02:
                    break
                previous = q if s["trajectory"] == 0 else None
                time.sleep(0.04)
            else:
                raise RuntimeError("未能确认轨迹结束和关节停稳")
        except Exception as stop_error:
            self.fault += f"；停止未确认，立即使用现场急停！{stop_error}"
        print("故障锁定，现场核查机械臂、夹爪和工件", self.fault, file=sys.stderr, flush=True)

    @contextmanager
    def _guard(self):
        with self.lock:
            try:
                yield
            except BaseException as exc:
                if self.enabled:
                    self._trip(exc)
                raise

    def _watch(self):
        # Codex 思考期间仍需检查反馈。动作期间由动作线程持锁连续监测。
        while not self.shutdown.wait(0.2):
            try:
                with self._guard():
                    if not self.enabled:
                        return
                    self._safe(self._feedback())
            except Exception:
                return

    def state(self):
        with self._guard():
            check(not self.shutdown.is_set() or not self.enabled, "服务已中止，请现场核查")
            self._frames()
            s = self._feedback()
            if self.enabled:
                self._safe(s)
                key = secrets.token_hex(12)
                self.ticket = (key, time.monotonic(), s)
                s["state_id"] = key
                s["limits"] = self.limits
            return dict(s, mode="live", motion_enabled=self.enabled,
                        fault_latched=self.fault, accepted=self.space["accepted"],
                        lateral_target_min_z_m=self.space["lateral_min_z_m"] + 0.001,
                        supported_z_m=self.space["supported_z_m"])

    def observe(self, camera):
        # 拍摄期间禁止下发动作。设备通信异常时锁定，单个像素无深度不影响会话。
        with self._guard():
            return camera.observe(self.state)

    def _start(self, key):
        check(self.enabled and not self.shutdown.is_set(), "运动未使能或已锁定")
        check(self.ticket is not None and key == self.ticket[0], "请先获取新的 state_id")
        _, stamp, previous = self.ticket
        self.ticket = None
        check(time.monotonic() - stamp <= 30, "状态已过期")
        with self._guard():
            self._interlocks()
            s = self._feedback()
            self._safe(s)
            check(np.max(np.abs(np.subtract(previous["joint_deg"], s["joint_deg"]))) <= 0.05
                  and previous["gripper"]["mode"] == s["gripper"]["mode"], "请求起点已变化")
            return s

    def _path(self, s, goal):
        """以实测关节为种子沿直线做厂商 IK、自碰撞、FK 闭合检查。"""
        pose = s["pose_m_rad"]
        start = vector(pose[:3], 3)
        q = s["joint_deg"]
        count = max(1, int(np.ceil(np.linalg.norm(goal - start) / 0.002)))
        for p in np.linspace(start, goal, count + 1):
            params = self.sdk.rm_inverse_kinematics_params_t(q, [*p, *pose[3:]], 1)
            code, joints = self.client.rm_algo_inverse_kinematics(params)
            check(code == 0, "路径逆解失败")
            angles = vector(joints)
            check(np.max(np.abs(angles - q)) <= 4 and np.all(self.qmin <= angles)
                  and np.all(angles <= self.qmax), "路径关节跳变或限位不足")
            check(self.client.rm_algo_safety_robot_self_collision_detection(joints) == 0,
                  "路径自碰撞或超限")
            fk = vector(self.client.rm_algo_forward_kinematics(joints))
            check(np.linalg.norm(fk[:3] - p) <= 0.0005
                  and angle(rotation(fk[3:]), rotation(pose[3:])) < 0.1, "厂商 FK 与 TCP 不符")
            q = joints

    def move_to(self, key, xyz):
        with self.lock:
            target = vector(xyz, 3)
            s = self._start(key)
            pose = s["pose_m_rad"]
            start = np.array(pose[:3])
            check(self._inside(target), "目标在验收区外")
            low = min(start[2], target[2]) < self.clearance + 0.001
            if low:
                # 吸收两次读回的量化误差，实际指令始终使用当前 XY。
                check(np.linalg.norm(target[:2] - start[:2]) <= 0.0001, "低位只允许垂直移动")
                target[:2] = start[:2]
            delta = target - start
            distance = np.linalg.norm(delta)
            held = self._holding(s["gripper"])
            speed, pct, step = self.limits["cautious" if low or held else "free"]
            check(0.0005 < distance <= step / 1000 + 1e-9, "位移太小或超过当前单步上限")
            self._path(s, target)
            with self._guard():
                vmax = self._read("rm_get_arm_max_line_speed")
                check(np.isfinite(vmax) and vmax > 0, "控制器线速度上限无效")
                pct = min(pct, int(speed / (10 * vmax) + 1e-9))
                check(pct >= 1, "SDK 最低速度已超过当前限速")
                before = self._feedback()
                self._safe(before)
                check(np.max(np.abs(np.subtract(before["joint_deg"], s["joint_deg"]))) <= 0.05
                      and np.linalg.norm(before["pose_m_rad"][:3] - start) <= 0.0001
                      and held == self._holding(before["gripper"]), "预检时起点发生变化")
                check(not self.shutdown.is_set(), "现场中止")
                prev_time = time.monotonic()
                deadline = prev_time + min(30, 3 + 2 * distance / (vmax * pct / 100))
                # 一旦发出就可能已执行。任何不明确的回执均锁定，禁止重发。
                checked("MoveL", self.client.rm_movel([*target.tolist(), *pose[3:]], pct, 0, 0, 0))
                prev, prev_q = start, np.array(s["joint_deg"])
                anchor, anchor_time = start, prev_time
                settled = 0
                while not self.shutdown.wait(0.03):
                    began = time.monotonic()
                    actual = self._feedback()
                    self._safe(actual, moving=True)
                    check(held == self._holding(actual["gripper"]), "运动中夹持状态改变")
                    p = np.array(actual["pose_m_rad"][:3])
                    q = np.array(actual["joint_deg"])
                    span = time.monotonic() - prev_time
                    offset = np.clip((p - start) @ delta / distance**2, 0, 1)
                    check(np.linalg.norm(p - start - offset*delta) <= 0.001, "偏离直线路径")
                    check(angle(rotation(actual["pose_m_rad"][3:]), rotation(pose[3:])) <= 0.3,
                          "腕姿发生变化")
                    check(low or p[2] >= self.clearance, "横移净空不足")
                    # 除相邻读回外，还检查较长时间窗，避免量化容差掩盖持续超速。
                    window = time.monotonic() - anchor_time
                    if window >= 0.15:
                        check(np.linalg.norm(p-anchor) <= speed * window / 1000 + 0.0001,
                              "持续超速")
                        anchor, anchor_time = p, began
                    travel = np.linalg.norm(p - prev)
                    check(span <= 0.35 and travel <= speed * span / 1000 + 0.0001
                          and np.max(np.abs(q - prev_q)) <= 12 * span + 0.03, "反馈超时或实测速率超限")
                    check(time.monotonic() <= deadline, "MoveL 超时")
                    arrived = (actual["trajectory"] == 0 and np.linalg.norm(p-target) <= 0.0005
                               and travel <= 0.0001)
                    settled = settled + 1 if arrived else 0
                    if settled >= 2:
                        self._interlocks()
                        return actual
                    prev, prev_q, prev_time = p, q, began
                raise RuntimeError("现场中止")

    def set_gripper(self, key, action):
        with self.lock:
            check(action in ("open", "close"), "只允许 open 或 close")
            s = self._start(key)
            g = s["gripper"]
            opening = action == "open"
            if (opening and self._open(g)) or (not opening and self._holding(g)):
                return s
            check(self.floor <= s["pose_m_rad"][2] <= self.ceiling, "仅能在验收支撑高度开合")
            with self._guard():
                check(not self.shutdown.is_set(), "现场中止")
                speed = self.jaw["speed"]
                if opening:
                    code = self.client.rm_set_gripper_release(speed, False, 1)
                else:
                    code = self.client.rm_set_gripper_pick_on(speed, self.jaw["force"], False, 1)
                checked("夹爪指令", code)
                deadline = time.monotonic() + 12
                settled = 0
                while not self.shutdown.wait(0.04):
                    actual = self._feedback()
                    self._safe(actual, changing_jaw=True)
                    check(np.max(np.abs(np.subtract(actual["joint_deg"], s["joint_deg"]))) <= 0.05,
                          "开合过程中机械臂移动")
                    check(self.floor <= actual["pose_m_rad"][2] <= self.ceiling, "夹爪离开支撑范围")
                    jaw = actual["gripper"]
                    check(jaw["force_g"] <= self.jaw["held_force_g"][1], "夹爪力反馈超出验收范围")
                    check(time.monotonic() <= deadline, "夹爪动作超时")
                    reached = self._open(jaw) if opening else self._holding(jaw)
                    check(opening or jaw["mode"] != 2, "空夹")
                    settled = settled + 1 if reached else 0
                    if settled >= 2:
                        self.expected_hold = not opening
                        return actual
                raise RuntimeError("现场中止")
