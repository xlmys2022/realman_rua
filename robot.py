"""RealMan 单连接。仅在现场确认的任务范围内执行动作。"""

import math
import os
import secrets
import select
import sys
import termios
import time
from contextlib import contextmanager
from ctypes import byref
from dataclasses import dataclass
from threading import Event, RLock, Thread

import numpy as np

from camera import FrameUnavailable, angle, rotation, wrist

STILL_JOINT_DEG = 1.0
STILL_ANGLE_DEG = 5.0
STILL_MM = 5.0
SETTLE_S = 0.2  # 覆盖一个后台监测周期
STATE_TTL_S = 30
MOVEL_TIMEOUT_SPEED_RATIO = 0.40  # 示教器全局调速的固定参考值，仅用于估算 MoveL 超时。
PATH_ANGLE_DEG = 0.3  # 仅用于路径投影，独立于姿态保护阈值。


@dataclass
class Task:
    id: str
    scope: dict
    deadline: float
    last_use: float
    remaining: int


class Rejected(Exception):
    """明确未下发。只有信息或规划问题才允许重试。"""
    def __init__(self, message, code="PLAN_REJECTED", recoverable=True):
        super().__init__(message)
        self.code, self.recoverable = code, recoverable


def require(condition, message):
    if not condition:
        raise Rejected(message)


class CheckFailed(RuntimeError):
    def __init__(self, message, code):
        super().__init__(message)
        self.code = code


def error_code(exc):
    if isinstance(exc, (CheckFailed, Rejected, FrameUnavailable)):
        return exc.code
    return "DEVICE_ERROR" if isinstance(exc, (RuntimeError, OSError)) else "DATA_ERROR"


def check(condition, message, code="SAFETY_FAULT"):
    if not condition:
        raise CheckFailed(message, code)


def checked(operation, code):
    check(code == 0, f"{operation} 失败，SDK 返回 {code}", "DEVICE_ERROR")


def vector(values, size=6):
    a = np.asarray(values, dtype=float)
    check(a.shape == (size,) and np.isfinite(a).all(), "向量长度错误或有非有限值", "DATA_ERROR")
    return a


@contextmanager
def device_check():
    """只有设备联锁或反馈缺失才使安全状态不明。"""
    try:
        yield
    except CheckFailed:
        raise
    except Exception as exc:
        raise CheckFailed(f"设备状态无法确认：{exc}", "DEVICE_ERROR") from exc


def changes(a, b):
    p, q = a["pose_m_rad"], b["pose_m_rad"]
    return (np.max(np.abs(np.subtract(a["joint_deg"], b["joint_deg"]))),
            np.linalg.norm(np.subtract(p[:3], q[:3])) * 1000,
            angle(rotation(p[3:]), rotation(q[3:])))


def still(joint_deg, mm, angle_deg):
    # 消除恰好在容差边界时浮点相减产生的尾差，单位为 mm 和度。
    return (round(joint_deg, 9) <= STILL_JOINT_DEG and round(mm, 9) <= STILL_MM
            and round(angle_deg, 9) <= STILL_ANGLE_DEG)


def same_scene(a, b):
    return a["gripper"]["mode"] == b["gripper"]["mode"] and still(*changes(a, b))


def within_goal(delta, yaw_error):
    """普通对准分开验收 XY、Z 和 Yaw，组合动作省略已到位的分量。"""
    return (round(math.hypot(*delta[:2]) * 1000, 9) <= 5,
            round(abs(delta[2]) * 1000, 9) <= 5, round(abs(yaw_error), 9) <= 5)


def at_goal(delta, yaw_error):
    return all(within_goal(delta, yaw_error))


def check_speed(mm, deg, seconds, motion):
    linear, angular = float(mm / seconds), deg / seconds
    # 只在位移差上计一次量化余量，窗口内不按采样次数累加。RPY 一格约 0.0573°。
    if not (mm <= motion["limit_mm_s"] * seconds + 0.1
            and deg <= motion["limit_deg_s"] * seconds + math.degrees(0.001)):
        motion.update(interval_s=seconds, travel_mm=float(mm), swing_deg=deg,
                      measured_mm_s=linear, measured_deg_s=angular)
        raise CheckFailed(f"测速超限，{seconds:.4f} s 内 {mm:.4f} mm、{deg:.4f}°，"
                          f"估算 {linear:.2f} mm/s、{angular:.2f}°/s", "SAFETY_FAULT")
    return linear, angular


class Robot:
    def __init__(self, config, camera, allow_tasks=False):
        self.arm = config["arm"]
        self.jaw = config["gripper"]
        self.space = config["workspace"]
        self.limits = config["motion"]
        self.policy = config["task"]
        self.camera = camera
        self.allow_tasks = allow_tasks
        self.startup_errors = {}
        self.client = None
        self.lock = RLock()
        self.shutdown = Event()
        self.closing = Event()  # 服务退出与客户端中止都停止动作，只有后者可在现场复位。
        self.task = None
        self.in_flight = False
        self.fault = None
        self.reset_at = 0.
        self._reset_prompted = False
        self.action_info = {}
        self.ticket = None
        self.monitor = None
        self.expected_hold = False  # 仅本次任务内验证过的闭合才可作为持物依据
        self.initial_state = None
        self.reference = rotation(vector(self.space["reference_rpy_rad"], 3))
        self.clearance = float(self.space["lateral_min_z_m"])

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
        self.initial_state = self._read_state()
        print("启动实测 TCP (m, rad)", self.initial_state["pose_m_rad"],
              "夹爪", self.initial_state["gripper"], flush=True)

    def request_shutdown(self):
        self.closing.set()
        self.shutdown.set()

    def close(self):
        self.request_shutdown()
        if self.monitor:
            self.monitor.join()
        with self.lock:
            self._revoke()
            if self.client is not None:
                checked("断开连接", self.client.rm_delete_robot_arm())
                self.client = None

    def _read(self, name):
        code, value = getattr(self.client, name)()
        checked(name, code)
        return value

    @device_check()
    def _frames(self):
        check(self.client is not None, "机械臂未连接", "DEVICE_ERROR")
        work = self._read("rm_get_current_work_frame")
        tool = self._read("rm_get_current_tool_frame")
        check(work["name"] == "Base" and np.allclose(vector(work["pose"]), 0, atol=1e-6),
              "必须使用原点为零的 Base")
        check(tool["name"] == self.arm["tool"] == "Grip_plus"
              and np.allclose(vector(tool["pose"]), self.arm["tool_pose"], atol=1e-6)
              and abs(tool["payload"] - self.arm["payload_kg"]) < 0.001,
              "Grip_plus 工具或负载不符")

    def _gripper_feedback(self):
        g = self._read("rm_get_gripper_state")
        pos = g["actpos"]
        check(np.isfinite([pos, g["current_force"]]).all(), "夹爪反馈无效", "DATA_ERROR")
        axis = self.jaw["feedback_raw"]
        gap = None
        if axis[0] <= pos <= axis[-1]:
            gap = round(float(np.interp(pos, axis, self.jaw["gap_mm"])), 2)
        return dict(online=g["status"], enabled=g["enable_state"], mode=g["mode"],
                    error=g["error"], opening_raw=pos, gap_mm_estimate=gap,
                    force_g=g["current_force"])

    def _feedback(self):
        began = time.monotonic()
        raw = self._read("rm_get_current_arm_state")
        received = time.monotonic()
        pose, q = vector(raw["pose"]), vector(raw["joint"])
        errors = [int(x) for x in raw["err"]["err"]]
        check(len(errors) == raw["err"]["err_len"], "机械臂错误码回包无效", "DATA_ERROR")
        g = self._gripper_feedback()
        trajectory = self.client.rm_get_arm_current_trajectory()
        checked("轨迹查询", trajectory["return_code"])
        stage = self._read("rm_get_collision_stage")
        check(time.monotonic() - began <= 0.35, "臂爪状态回读超过 350 ms", "DEVICE_ERROR")
        return dict(sample_s=(began + received) / 2, query_s=received - began,
                    pose_m_rad=pose.tolist(), **wrist(pose[3:], self.reference),
                    joint_deg=q.tolist(), errors=errors,
                    trajectory=trajectory["trajectory_type"],
                    collision_stage=stage, gripper=g)

    def _holding(self, g):
        low, high = self.jaw["held_force_g"]
        return g["mode"] == 6 and low <= g["force_g"] <= high

    def _open(self, g):
        # 模式 1 表示已张满。用开向标定末段核对开口，避免把一两个计数当成未完成。
        lo, hi = self.jaw["open_raw"]
        return g["mode"] == 1 and lo <= g["opening_raw"] <= hi

    def _inside(self, p, yaw, scope=None):
        if scope is None and self.task:
            scope = self.task.scope
        box = scope["workspace"] if scope else self.space["accepted"]
        left, right = scope["yaw_range_deg"] if scope else self.limits["yaw_range_deg"]
        return (np.all(np.asarray(box[0]) <= p) and np.all(np.asarray(box[1]) >= p)
                and left <= yaw <= right)

    def _check_gripper(self, g):
        check(g["online"] == 1, "夹爪离线", "DEVICE_ERROR")
        check(g["enabled"] == 1 and g["error"] == 0 and g["mode"] in range(1, 7),
              f"夹爪异常，使能 {g['enabled']}，报警 {g['error']}，模式 {g['mode']}")
        check(g["force_g"] <= self.jaw["held_force_g"][1], f"夹爪力反馈超出验收范围 {g}")

    @device_check()
    def _recheck_force(self, s, deadline):
        record = dict(sample_s=s["sample_s"], first=s["gripper"])
        self.action_info["motion"].setdefault("force_rechecks", []).append(record)
        # 单连接持锁期间只缩短本次读取的超时，复查与首次反馈共用时限。
        self._expire()
        normal = self.arm["timeout_ms"]
        now = time.monotonic()
        remaining = int((deadline - now) * 1000)
        check(remaining > 0, "夹持力复查超时", "DEVICE_ERROR")
        try:
            if remaining < normal:
                self.client.rm_set_timeout(remaining)
            record["second"] = self._gripper_feedback()
        finally:
            if remaining < normal:
                self.client.rm_set_timeout(normal)
        check(time.monotonic() <= min(deadline, now + normal / 1000), "夹持力复查超时", "DEVICE_ERROR")
        self._check_gripper(record["second"])
        s["gripper"] = record["second"]

    def _safe(self, s, *, moving=False, changing_jaw=False, deadline=None):
        check(not any(s["errors"]), f"机械臂报警 {s['errors']}")
        check(s["trajectory"] in ((0, 2) if moving else (0,)),
              f"非预期轨迹类型 {s['trajectory']}",
              "SAFETY_FAULT" if moving else "NOT_STATIONARY")
        g = s["gripper"]
        self._check_gripper(g)
        check(s["collision_stage"] == self.arm["collision_stage"] > 0, "碰撞防护等级不符")
        q = vector(s["joint_deg"])
        check(np.all(self.qmin <= q) and np.all(q <= self.qmax), "关节超限")
        collision = self.client.rm_algo_safety_robot_self_collision_detection(s["joint_deg"])
        check(collision != 1, "实测关节自碰撞或超限")
        checked("实测自碰撞检查", collision)
        pose = s["pose_m_rad"]
        check(self._inside(pose[:3], s["yaw_deg"]), "实测 TCP 或 Yaw 超出允许范围")
        check(s["tilt_error_deg"] <= 3, "俯视姿态偏差超过 3°")
        if not changing_jaw:
            if self.task and self.expected_hold:
                if moving and g["mode"] == 6 and g["force_g"] < self.jaw["held_force_g"][0]:
                    self._recheck_force(s, deadline)
                    g = s["gripper"]
                check(self._holding(g), f"持物反馈异常 {g}")
            elif self.task and self.rest["gripper"]["mode"] in (2, 6):
                check(g["mode"] == self.rest["gripper"]["mode"], f"夹爪模式异常变化 {g}")
            else:
                check(self._open(g), f"空爪未张满或开口反馈不符 {g}")

    @device_check()
    def _arm_status(self):
        enabled = all(x == 1 for x in vector(self._read("rm_get_joint_en_state")))
        vmax = self._read("rm_get_arm_max_line_speed") * 1000
        wmax = math.degrees(self._read("rm_get_arm_max_angular_speed"))
        check(math.isfinite(vmax) and math.isfinite(wmax), "控制器速度反馈无效", "DATA_ERROR")
        return dict(enabled=enabled, max_mm_s=vmax, max_deg_s=wmax)

    @device_check()
    def _interlocks(self):
        self._frames()
        check(self._read("rm_get_arm_run_mode") == 1, "控制器不在真实模式")
        check(self._read("rm_get_self_collision_enable") is True, "控制器自碰撞保护未启用")
        arm = self._arm_status()
        check(arm["enabled"], "关节未全部使能")
        self.qmin = vector(self._read("rm_get_joint_min_pos")) + 1
        self.qmax = vector(self._read("rm_get_joint_max_pos")) - 1
        check(np.all(self.qmin < self.qmax), "关节限位无效")
        self.vmax, self.wmax = arm["max_mm_s"], arm["max_deg_s"]
        check(self.vmax > 0 and self.wmax > 0, "控制器速度上限无效")
        return arm

    def check_site(self):
        box = self.space.get("accepted")
        check(isinstance(box, list) and len(box) == 2 and all(
            isinstance(p, list) and len(p) == 3 and all(type(x) in (int, float) for x in p)
            for p in box), "未填写有效的现场验收区，禁止运动授权")
        self.low, self.high = (vector(p, 3) for p in box)
        check(np.all(self.low < self.high), "验收区各轴下界必须小于上界")
        check(self.space["table_z_m"] < self.clearance
              and self.low[2] >= self.space["table_z_m"] + 0.012 - 1e-9, "桌面净空参数错误")
        check(self.jaw["speed"] == 100 and self.jaw["force"] == 50, "夹爪参数未经验证")
        left, right = vector(self.limits["yaw_range_deg"], 2)
        check(-90 < left <= 0 <= right < 90, "Yaw 范围无效")
        check(all(type(n) is int and n > 0 for n in self.policy.values()), "任务上限无效")
        check(all(type(n) in (int, float) and math.isfinite(n) and n > 0
                  for k, n in self.limits.items() if k != "yaw_range_deg"), "运动上限无效")

    def _revoke(self):
        self.task = self.ticket = None

    def _trip(self, reason):
        """先锁定，再尽力停止机械臂。绝不自动松爪或恢复运动。"""
        self._revoke()
        self.fault_info = dict(cause_code=error_code(reason), fault_action_sent=self.in_flight,
                               motion_authorized=False, **self.action_info)
        self.in_flight = False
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
                self._expire()
                yield
            except BaseException as exc:
                if self.task and (self.in_flight or isinstance(exc, CheckFailed)):
                    self._trip(exc)
                raise

    def _expire(self):
        if not self.task:
            return
        now = time.monotonic()
        if self.shutdown.is_set():
            if not self.in_flight and not self.expected_hold:
                self._revoke()
                raise Rejected("任务已取消，授权已撤销", "CANCELLED", False)
            raise CheckFailed("现场中止或客户端取消", "CANCELLED")
        expired = now >= self.task.deadline
        if self.in_flight:
            check(not expired, "动作中任务到期")
        elif (expired or self.task.remaining <= 0
              or now - self.task.last_use >= self.policy["idle_timeout_s"]):
            check(not self.expected_hold, "授权到期时仍在持物，请现场处理")
            self._revoke()
            print("任务到期或次数用尽，授权已撤销", flush=True)

    def _reset_from_terminal(self):
        """仅由持锁的监测线程轮询。检查期间保留原故障。"""
        if not self.fault or not sys.stdin or not sys.stdin.isatty():
            return
        if not self._reset_prompted:
            termios.tcflush(sys.stdin, termios.TCIFLUSH)  # 丢弃提示前输入的命令
            print("终端 A：现场确认故障原因已排除、机械臂停稳、设备正常、空爪张满、"
                  "工件已安全支撑后，输入 RESET 解除 RUA 软件锁存。", flush=True)
            self._reset_prompted = True
        if not select.select([sys.stdin], [], [], 0)[0]:
            return
        self._reset_prompted = False
        # 只读已就绪的输入，避免残缺行阻塞持锁的监测线程。
        if os.read(sys.stdin.fileno(), 4096) != b"RESET\n":
            return

        check(not self.task and not self.in_flight, "当前状态不能复位")
        check(not self.startup_errors, f"设备初始化失败 {self.startup_errors}", "DEVICE_ERROR")
        self._interlocks()
        first = self._stationary()  # 旧授权已撤销，按空爪张满检查。
        self._heartbeat()
        check(not self.closing.wait(SETTLE_S), "服务正在退出")
        self._interlocks()
        last = self._stationary()
        delta = changes(first, last)
        check(still(*delta) and delta[0] < 0.02, "未确认机械臂停稳", "NOT_STATIONARY")
        self._heartbeat()
        # 仅撤销客户端中止信号。终端退出信号优先，且不允许继续授权。
        self.shutdown.clear()
        if self.closing.is_set():
            self.shutdown.set()
            raise Rejected("服务正在退出", "CANCELLED", False)
        self._revoke()
        self.expected_hold = False
        self.rest = None
        self.action_info = {}
        self.reset_at = time.monotonic()
        self.fault = None
        self.fault_info = {}
        print("RUA 软件锁存已解除，无运动授权。请重新观察并申请新任务。", flush=True)

    def _watch(self):
        # 故障后继续监听现场终端。与授权确认共用锁，不能同时读取输入。
        while True:
            (self.closing if self.fault else self.shutdown).wait(SETTLE_S)
            try:
                with self._guard(), device_check():
                    if self.closing.is_set():
                        return
                    if self.fault:
                        try:
                            self._reset_from_terminal()
                        except Exception as exc:
                            print("复位未通过，保持锁存", exc, file=sys.stderr, flush=True)
                        continue
                    if self.shutdown.is_set():
                        return
                    if self.task:
                        self._stationary()
                        self._heartbeat()
            except (CheckFailed, Rejected):
                continue

    @device_check()
    def _heartbeat(self):
        self.camera.heartbeat(idle=self.task is None)

    @device_check()
    def _stationary(self):
        s = self._feedback()
        self._safe(s)
        if self.task:
            self._same_start(self.rest, s)
        return s

    @staticmethod
    def _same_start(a, b):
        joint, mm, deg = changes(a, b)
        if not still(joint, mm, deg):
            raise CheckFailed(f"静止变化量/上限：关节 {joint:.4f}/{STILL_JOINT_DEG}°，"
                              f"TCP {mm:.4f}/{STILL_MM} mm，姿态 {deg:.4f}/{STILL_ANGLE_DEG}°",
                              "NOT_STATIONARY")

    def _read_state(self):
        self._frames()
        return self._stationary() if self.task else self._feedback()

    def _inspect(self, *, motion):
        """空闲预检只读。申请授权和任务期间始终检查运动联锁。"""
        self.ticket = None
        check(not self.startup_errors, f"设备初始化失败 {self.startup_errors}", "DEVICE_ERROR")
        check(not self.fault, self.fault, "FAULT_LATCHED")
        check(not self.shutdown.is_set(), "服务已中止", "CANCELLED")
        if motion or self.task:
            arm = self._interlocks()
            s = self._stationary()
        else:
            s = self._read_state()
            arm = self._arm_status()
        self._heartbeat()
        return dict(s, **arm)

    def ready(self):
        report = dict(mode="live", ready=False, task_mode=self.allow_tasks,
                      arm={"connected": False if self.client is None else None},
                      gripper={"online": None}, camera={"stream_alive": None},
                      accepted=self.space.get("accepted"), limits=self.limits, policy=self.policy)
        try:
            with self._guard():
                arm = dict(connected=True, **self._inspect(motion=False))
                report.update(ready=True, issues=[], gripper=arm.pop("gripper"), arm=arm,
                              camera=dict(connected=True, stream_alive=True))
        except Exception as exc:
            report.update(code=error_code(exc), message=str(exc), issues=[str(exc)],
                          recoverable=False, action_sent=False)
            if self.fault:
                report.update(code="FAULT_LATCHED", issues=[self.fault], message=self.fault, **self.fault_info)
        return dict(report, ok=report["ready"], fault_latched=self.fault,
                    motion_authorized=self.task is not None)

    def _confirm(self, description, scope, end):
        # 随机尾码避免下一次任务误用上次超时后才到达的输入。只从现场 TTY 读取。
        answer = "AUTHORIZE " + secrets.token_hex(2)
        print("\n任务", description, "\nBase TCP 范围 (m)、Yaw (°)、动作及次数", scope,
              "\n任务上限", self.policy, "\n运动限制", self.limits,
              f"\n核实急停、隔离、支撑及整段扫掠净空。剩余 {max(0, end-time.monotonic()):.1f} 秒，输入",
              answer, "确认本次任务，其他输入取消。",
              flush=True)
        while time.monotonic() < end and not self.shutdown.is_set():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                if sys.stdin.readline().strip() == answer:
                    return
                break
        raise Rejected("现场取消或确认超时，禁止自动再次申请", "CANCELLED", False)

    def authorize(self, description, scope, frame):
        with self._guard():
            if (not self.allow_tasks or self.task or self.fault or self.shutdown.is_set()
                    or not sys.stdin.isatty()):
                raise Rejected("需要空闲、未锁定的 --enable 现场终端", "NOT_AVAILABLE", False)
            require(description.strip() and description.isprintable() and len(description) <= 240,
                    "任务描述必须为 1～240 个可打印字符")
            self.check_site()
            lo, hi = np.asarray(scope["workspace"])
            left, right = scope["yaw_range_deg"]
            require(np.all(self.low <= lo) and np.all(lo < hi) and np.all(hi <= self.high)
                    and self.limits["yaw_range_deg"][0] <= left < right <= self.limits["yaw_range_deg"][1]
                    and scope["actions"] and 0 < scope["max_actions"] <= self.policy["max_actions"],
                    "任务范围、动作或次数无效")
            if frame is None or frame.state is None or frame.expired() or frame.stamp <= self.reset_at:
                raise Rejected("申请任务需要有效的真机观测，请重新观察", "STALE_FRAME")
            initial = self._inspect(motion=True)
            if not same_scene(frame.state, initial):
                raise Rejected("观测后起点或夹爪变化，请重新观察", "STALE_FRAME")
            require(self._inside(initial["pose_m_rad"][:3], initial["yaw_deg"], scope),
                    "任务范围须包含实测起点和 Yaw")
            self._confirm(description, scope, frame.expires_at)
            s = self._inspect(motion=True)
            if not still(*changes(initial, s)) or not still(*changes(frame.state, s)):
                raise Rejected("确认期间起点变化，未授权", "NOT_STATIONARY", False)
            if frame.expired():
                raise Rejected("现场确认期间观测已过期，未授权", "STALE_FRAME", False)
            require(self._inside(s["pose_m_rad"][:3], s["yaw_deg"], scope), "起点已离开任务范围")
            check(not self.shutdown.is_set(), "申请已取消", "CANCELLED")
            if self.monitor is None or not self.monitor.is_alive():
                monitor = Thread(target=self._watch, daemon=True)
                monitor.start()
                self.monitor = monitor
            now = time.monotonic()
            self.rest = s
            self.task = Task(secrets.token_hex(16), scope, now + self.policy["timeout_s"],
                             now, scope["max_actions"])
            return dict(ok=True, motion_authorized=True, task_id=self.task.id,
                        scope=scope, **self._budget())

    def _owner(self, task_id):
        if not self.task or self.task.id != task_id:
            raise Rejected("任务无效、已结束或已过期，禁止自动续期", "NO_TASK", False)

    def finish(self, task_id):
        with self._guard():
            self._owner(task_id)
            self._stationary()
            check(not self.expected_hold, "任务结束时仍在持物，请现场处理")
            self._revoke()
            return dict(ok=True, motion_authorized=False)

    def _budget(self):
        if not self.task:
            return {}
        return dict(remaining_actions=self.task.remaining,
                    remaining_s=max(0, int(self.task.deadline - time.monotonic())))

    def state(self, task_id=None):
        with self._guard():
            self.ticket = None
            if task_id is not None:
                self._owner(task_id)
            s = self._read_state()
            if task_id is not None:
                self._expire()
                self._owner(task_id)
                self.task.last_use = time.monotonic()
                key = secrets.token_hex(16)
                self.ticket = (key, task_id, self.task.last_use)
                s = dict(s, state_id=key, scope=self.task.scope, **self._budget())
            return dict(s, ok=True, mode="live", motion_enabled=self.task is not None,
                        fault_latched=self.fault, accepted=self.space.get("accepted"), limits=self.limits,
                        lateral_target_min_z_m=self.clearance + 0.001)

    def _observation_state(self):
        s = self._read_state()
        check(s["trajectory"] == 0, "拍摄时机械臂轨迹未结束", "NOT_STATIONARY")
        return s

    def observe(self):
        with self._guard():
            self.ticket = None
            check(not self.startup_errors, f"设备初始化失败 {self.startup_errors}", "DEVICE_ERROR")
            before = self._observation_state()
            try:
                frame = self.camera.observe(before, time.monotonic() + 0.5)
            except Exception as exc:
                self._heartbeat()  # 无可用图像与流中断分别处理
                if self.task:
                    self._stationary()
                if isinstance(exc, FrameUnavailable):
                    raise
                raise Rejected(str(exc), "DATA_ERROR") from exc
            after = self._observation_state()
            if not same_scene(before, after):
                raise FrameUnavailable("拍摄期间位姿或夹爪变化，请重新观察")
            self._expire()
            if self.task:
                self.task.last_use = time.monotonic()
            return frame

    def locate(self, frame, u, v):
        with self._guard():
            if frame.expired() or frame.stamp <= self.reset_at:
                raise Rejected("观测已失效，请重新 observe", "STALE_FRAME")
            point = frame.point(u, v)
            if self.task:
                self.task.last_use = time.monotonic()
            return point

    def _start(self, key):
        if not self.task:
            raise Rejected("没有有效任务授权", "NO_TASK", False)
        ticket, self.ticket = self.ticket, None
        if not ticket or key != ticket[0] or time.monotonic() - ticket[2] >= STATE_TTL_S:
            raise Rejected("请用当前任务重新获取 state_id", "STALE_STATE")
        self._owner(ticket[1])
        self._interlocks()
        return self._stationary()  # 取号和用号均与同一停稳位置比较，动作会使旧编号失效。

    def _dispatch(self, timeout, *, reserve_release, **info):
        # 调用 SDK 前最后一次校验。此后任何不明确的结果都必须锁定。
        self._heartbeat()
        self._expire()
        if not self.task:
            raise Rejected("授权已结束", "NO_TASK", False)
        now = time.monotonic()
        if reserve_release:
            require("open" in self.task.scope["actions"] and self.task.remaining > 1, "须预留释放权限和次数")
        require(timeout <= 150 and now + timeout + (12 if reserve_release else 0) < self.task.deadline,
                "动作超时预算不足")
        self.task.remaining -= 1
        self.action_info = info
        self.in_flight = True
        return now + timeout

    def _poll(self, deadline, *, sample_deadline=math.inf, **flags):
        self._expire()
        self._heartbeat()
        feedback_deadline = min(deadline, self.task.deadline, sample_deadline, time.monotonic() + 0.35)
        s = self._feedback()
        if flags.get("changing_jaw"):
            self.action_info["gripper"] = s["gripper"]
        self._safe(s, deadline=feedback_deadline, **flags)
        self._expire()
        check(time.monotonic() <= deadline, "动作超时，结果未确认")
        return s

    def _done(self, actual):
        self._interlocks()
        self._expire()
        # 开合不改变机械臂的停稳基准，避免多次开合掩盖累计漂移。
        if "motion" in self.action_info:
            self.rest = actual
        else:
            self.rest["gripper"] = actual["gripper"]
        self.in_flight = False
        self.action_info = {}
        self.task.last_use = time.monotonic()
        self._expire()
        return dict(actual, ok=True, action_sent=True, motion_authorized=self.task is not None,
                    **self._budget())

    def _path(self, s, target, turn):
        """只采样，不下发。SDK 检查机械臂自碰撞，无法判断工位障碍物。"""
        pose = s["pose_m_rad"]
        start = np.array(pose[:3])
        q = s["joint_deg"]
        steps = max(1, math.ceil(np.linalg.norm(target - start) * 1000 / self.limits["sample_mm"]),
                    math.ceil(abs(turn) / self.limits["sample_deg"]))
        for t in np.linspace(0., 1., steps + 1):
            p = start + t * (target - start)
            # 固定轴 XYZ 下，末项增加角度即绕 Base Z 左乘，保留实测俯视倾角。
            rpy = [pose[3], pose[4], pose[5] + math.radians(t * turn)]
            require(self._inside(p, s["yaw_deg"] + t * turn), "路径越出允许范围")
            params = self.sdk.rm_inverse_kinematics_params_t(q, [*p, *rpy], 1)
            code, joints = self.client.rm_algo_inverse_kinematics(params)
            require(code == 0, f"路径逆解失败，SDK 返回 {code}")
            angles = vector(joints)
            require(np.max(np.abs(angles - q)) <= 4 and np.all(self.qmin <= angles)
                    and np.all(angles <= self.qmax), "路径关节跳变或限位不足")
            collision = self.client.rm_algo_safety_robot_self_collision_detection(joints)
            require(collision == 0, f"路径自碰撞检查未通过，SDK 返回 {collision}")
            fk = vector(self.client.rm_algo_forward_kinematics(joints))
            require(np.linalg.norm(fk[:3] - p) <= 0.0005
                    and angle(rotation(fk[3:]), rotation(rpy)) <= 0.1, "预测 FK 与 TCP 不符，请重规划")
            q = joints
        return rpy

    def _speed(self, distance_mm, turn, low):
        name = "low_mm_s" if low else "held_mm_s" if self.expected_hold else "empty_mm_s"
        speed, angular = self.limits[name], self.limits["angular_deg_s"]
        # 调试目标与实测保护上限分开。组合 MoveL 取较小的整数比例。
        ratios = [1.]
        if distance_mm:
            ratios.append(min(speed, 7.5 if low else 15.) / self.vmax)
        if turn:
            ratios.append(min(angular, 6.) / self.wmax)
        pct = math.floor(100 * min(ratios) + 1e-6)
        require(pct >= 1, "SDK 最低 1% 已超过规划速度，禁止下发")
        nominal_s = max(distance_mm / self.vmax, abs(turn) / self.wmax) * 100 / pct
        estimated_s = nominal_s / MOVEL_TIMEOUT_SPEED_RATIO
        return speed, angular, pct, 3 + 2 * estimated_s

    def move_to(self, key, xyz, yaw_deg=None):
        with self._guard():
            s = self._start(key)
            if not self.expected_hold and not self._open(s["gripper"]):
                raise Rejected("夹爪未张开且夹持未确认，禁止移动", "GRIP_NOT_READY", False)
            translate = any(v is not None for v in xyz)
            require(translate or yaw_deg is not None, "缺少运动目标")
            actions = self.task.scope["actions"]
            require((not translate or "move" in actions) and (yaw_deg is None or "rotate" in actions),
                    "该任务未授权对应平移或旋转")
            pose = s["pose_m_rad"]
            start = np.array(pose[:3])
            target = np.array([a if b is None else b for a, b in zip(start, xyz)], dtype=float)
            yaw = s["yaw_deg"] if yaw_deg is None else yaw_deg
            require(self._inside(target, yaw), "目标 XYZ 或 Yaw 越出任务范围")
            turn = yaw - s["yaw_deg"]
            xy_ok, z_ok, yaw_ok = within_goal(target - start, turn)
            if xy_ok and z_ok and yaw_ok:
                return dict(s, ok=True, action_sent=False, message="已在目标容差内", **self._budget())
            low = min(start[2], target[2]) < self.clearance + 0.001
            if low:
                require(xyz[0] is None and xyz[1] is None and yaw_deg is None,
                        "低位垂直升降只传 z_m，保持实测 XY 和姿态")
            requested = target.copy()
            require(np.linalg.norm(requested - start) * 1000 <= self.limits["max_target_mm"] + 1e-8,
                    "目标距离超限，请分段规划")
            if xy_ok:
                target[:2] = start[:2]
            if z_ok:
                target[2] = start[2]
            if yaw_ok:
                turn = 0.
            distance = float(np.linalg.norm(target - start) * 1000)
            speed, angular, pct, timeout = self._speed(distance, turn, low)
            try:
                rpy = self._path(s, target, turn)
            except Rejected:
                raise
            except Exception as exc:
                raise Rejected(f"路径预检失败：{exc}", "DATA_ERROR") from exc
            # 垂直段只用同一组实测 XY、姿态做预检和下发，不能在预检后改写路径。
            before = s if low else self._stationary()
            require(time.monotonic() - before["sample_s"] < 0.35, "起点反馈过期，请刷新状态")
            if not low:
                require(still(*changes(s, before)), "规划期间起点变化，请重新获取状态")
                require(before["pose_m_rad"][2] >= self.clearance + 0.001, "下发前净空余量不足")
            motion = dict(sdk_percent=pct, limit_mm_s=speed, limit_deg_s=angular,
                          peak_mm_s=None, peak_deg_s=None)
            deadline = self._dispatch(timeout, reserve_release=self.expected_hold, motion=motion)
            began = time.monotonic()
            try:
                checked("MoveL", self.client.rm_movel([*target.tolist(), *rpy], pct, 0, 0, 0))
                actual = self._track(s, before, target, turn, motion, deadline)
            finally:
                motion["elapsed_s"] = round(time.monotonic() - began, 3)
            reply = dict(self._done(actual), motion=motion)
            if not at_goal(np.subtract(actual["pose_m_rad"][:3], requested), actual["yaw_deg"] - yaw):
                reply.update(ok=False, code="TARGET_MISSED", recoverable=False,
                             message="轨迹已结束且停稳，未到目标，禁止重发")
            return reply

    def _track(self, s, before, target, turn, motion, deadline):
        pose = s["pose_m_rad"]
        start = np.array(pose[:3])
        delta = target - start
        high = min(start[2], target[2]) >= self.clearance + 0.001
        initial = rotation(pose[3:])
        # 轨迹以规划起点为准。首段测速必须用下发前最后一组匹配的位置和时间。
        prev_q = np.array(before["joint_deg"])
        last = before["pose_m_rad"]
        prev_s = before["sample_s"]
        anchor = (np.array(last[:3]), rotation(last[3:]), prev_s)
        started = False
        stopped = quiet = None
        # 按 1 mm 和 0.3° 的固定尺度投影，纯旋转时也有非零分母。
        path = np.r_[delta * 1000, turn / PATH_ANGLE_DEG]
        while not self.shutdown.wait(0.03):
            actual = self._poll(deadline, moving=True, sample_deadline=prev_s + 0.35)
            stamp = actual["sample_s"]
            p = np.array(actual["pose_m_rad"][:3])
            r = rotation(actual["pose_m_rad"][3:])
            q = np.array(actual["joint_deg"])
            change = actual["yaw_deg"] - s["yaw_deg"]
            arrived = actual["trajectory"] == 0 and at_goal(p - target, change - turn)
            if arrived:
                # 终点 Yaw 用任务容差，仍保护原俯视倾角。
                expected = rotation([0, 0, math.radians(change)]) @ initial
            else:
                offset = np.r_[(p - start) * 1000, change / PATH_ANGLE_DEG]
                t = np.clip((path @ offset) / (path @ path), 0., 1.)
                expected = rotation([0, 0, math.radians(t * turn)]) @ initial
                check(np.linalg.norm(p - start - t * delta) <= 0.005, "规划直线路径偏差超过 5 mm")
            check(angle(r, expected) <= 3, "规划姿态偏差超过 3°")
            if not delta.any():
                check(np.linalg.norm(p - start) <= 0.003, "纯旋转 TCP 漂移超过 3 mm")
            check(not high or p[2] >= self.clearance, "横移或旋转净空不足")
            span = stamp - prev_s
            motion.update(query_s=actual["query_s"], sample_interval_s=span)
            joint = np.max(np.abs(q - prev_q))
            check(0 < span <= 0.35, f"测速无法确认，反馈间隔 {span:.4f} s", "DEVICE_ERROR")
            check(joint <= 12 * span + 0.03, "关节超速")
            window = stamp - anchor[2]
            if window >= 0.15:
                length = float(np.linalg.norm(p - anchor[0]) * 1000)
                arc = angle(r, anchor[1])
                linear, angular = check_speed(length, arc, window, motion)
                motion["peak_mm_s"] = max(motion["peak_mm_s"] or 0., linear)
                motion["peak_deg_s"] = max(motion["peak_deg_s"] or 0., angular)
                anchor = (p, r, stamp)
            if actual["trajectory"]:
                check(stopped is None, "轨迹结束后再次运动")
                started = True
            elif started or arrived or stopped is not None:
                # 不能把非阻塞下发后尚未开始的空闲回包当作完成。
                if stopped is None:
                    stopped = stamp
                    deadline = min(deadline, stamp + 1.)
                # 只在限时内重新计静止区间。整段与区间首样本比较，不能只看相邻差。
                if quiet is None or not still(*changes(quiet, actual)):
                    quiet = actual
                elif stamp - quiet["sample_s"] >= SETTLE_S:
                    motion["settle_s"] = round(stamp - stopped, 3)
                    return actual
            prev_s, prev_q = stamp, q
        raise CheckFailed("现场中止", "CANCELLED")

    def set_gripper(self, key, action):
        with self._guard():
            s = self._start(key)
            require(action in ("open", "close") and action in self.task.scope["actions"],
                    "未授权该夹爪动作")
            opening = action == "open"
            if (opening and self._open(s["gripper"])) or (not opening and self.expected_hold):
                return dict(s, ok=True, action_sent=False, **self._budget())
            if not self.expected_hold and s["gripper"]["mode"] == 6:
                raise Rejected("夹持未确认，保持支撑，禁止自动开合", "GRIP_UNCONFIRMED", False)
            if not opening:
                require(self._open(s["gripper"]), "闭合前须确认夹爪已张开")
            deadline = self._dispatch(12, reserve_release=not opening)
            speed = self.jaw["speed"]
            if opening:
                code = self.client.rm_set_gripper_release(speed, False, 1)
            else:
                code = self.client.rm_set_gripper_pick_on(speed, self.jaw["force"], False, 1)
            checked("夹爪指令", code)
            previous = None
            while not self.shutdown.wait(0.04):
                actual = self._poll(deadline, changing_jaw=True)
                self._same_start(self.rest, actual)
                jaw = actual["gripper"]
                # 以连续两次 SDK 结束模式为准。接触初期允许力反馈建立，未验证不得搬运。
                last, previous = previous, jaw
                if last is None or last["mode"] != jaw["mode"]:
                    since = actual["sample_s"]
                    continue
                if opening:
                    if not (self._open(last) and self._open(jaw)):
                        continue
                    self.expected_hold = False
                    return self._done(actual)
                empty = jaw["mode"] == 2
                if jaw["mode"] == 6:
                    if self._holding(last) and self._holding(jaw):
                        self.expected_hold = True
                        return self._done(actual)
                    if actual["sample_s"] - since < SETTLE_S:
                        continue
                elif not empty:
                    continue
                reply = self._done(actual)
                return dict(reply, ok=False, code="EMPTY_GRASP" if empty else "GRIP_UNCONFIRMED",
                            recoverable=empty and self.task is not None,
                            message="空夹，保持支撑并重新观察" if empty else "夹持读数未验证，保持支撑，禁止搬运")
            raise CheckFailed("现场中止", "CANCELLED")
