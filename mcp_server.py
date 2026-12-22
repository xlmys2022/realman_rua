"""本地 MCP 服务。录像回放和真机互斥，运动开关只在服务端。"""

import argparse
import asyncio
import json
import os
import secrets
from dataclasses import replace
from functools import wraps
from pathlib import Path
from threading import Lock
from typing import Annotated, Literal

import uvicorn
import yaml
from mcp.server.auth.provider import AccessToken
from mcp.server.auth.settings import AuthSettings
from mcp.server.fastmcp import FastMCP, Image
from pydantic import BaseModel, ConfigDict, Field, StrictFloat, StrictInt

from camera import Camera, FrameUnavailable, replay, rotation, wrist
from robot import Rejected, Robot, error_code

LIVE_PORT = 8766
URL = f"http://127.0.0.1:{LIVE_PORT}"
Point = Annotated[list[StrictFloat], Field(min_length=3, max_length=3)]


class Scope(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    workspace: list[Point] = Field(min_length=2, max_length=2)
    yaw_range_deg: list[StrictFloat] = Field(min_length=2, max_length=2)
    actions: list[Literal["move", "rotate", "open", "close"]]
    max_actions: StrictInt


def error(code, message, recoverable=False, sent=False):
    return dict(ok=False, code=code, message=str(message), recoverable=recoverable, action_sent=sent)


class Bearer:
    def __init__(self, secret):
        self.secret = secret

    async def verify_token(self, token):
        if token.isascii() and secrets.compare_digest(token, self.secret):
            return AccessToken(token=token, client_id="rua", scopes=[], resource=URL + "/mcp")
        return None


def make_server(robot=None, recording=None, reference=None):
    auth = {}
    if robot is not None:
        reference = robot.reference
        secret = os.environ.get("RUA_TOKEN", "")
        if len(secret) < 32 or not secret.isascii():
            raise ValueError("真机服务需要至少 32 个 ASCII 字符的随机 RUA_TOKEN")
        auth = dict(token_verifier=Bearer(secret), auth=AuthSettings(
            issuer_url=URL, resource_server_url=URL + "/mcp", validate_token_resource=True))
    mcp = FastMCP("realman_rua", host="127.0.0.1", port=LIVE_PORT if robot else 8765,
                  stateless_http=True, json_response=True, **auth)
    frame = None
    lock = Lock()

    def tool(fn):
        # 不让并发调用排成动作队列。耗时 SDK 调用不阻塞 HTTP 事件循环。
        writing = fn.__name__ in ("move_to", "set_gripper")

        @wraps(fn)
        async def invoke(**kwargs):
            nonlocal frame
            applying = fn.__name__ == "task_control" and kwargs.get("task") is not None
            if writing or applying:
                if robot is None:
                    return error("READ_ONLY", "回放禁止授权或动作")
                request = mcp.get_context().request_context.request
                if await request.is_disconnected():
                    return error("CANCELLED", "客户端已断开，取消请求")
            if not lock.acquire(blocking=False):
                return error("BUSY", "设备正忙，先确认在途请求结果")
            if writing or fn.__name__ == "observe":
                frame = None

            def run():
                was_latched = robot and robot.fault
                try:
                    return fn(**kwargs)
                except Exception as exc:
                    if robot and robot.fault:
                        sent = writing and not was_latched and robot.fault_info["fault_action_sent"]
                        return dict(error("FAULT_LATCHED", robot.fault, sent=sent), **robot.fault_info)
                    retry = exc.recoverable if isinstance(exc, Rejected) else isinstance(exc, FrameUnavailable)
                    return dict(error(error_code(exc), exc, retry,
                                      sent=None if writing and not isinstance(exc, Rejected) else False),
                                motion_authorized=bool(robot and robot.task))
                finally:
                    lock.release()
            work = asyncio.create_task(asyncio.to_thread(run))
            if not (writing or applying):
                return await asyncio.shield(work)
            # HTTP 断开或工具取消时通知执行线程，不能只取消等待 SDK 的协程。
            try:
                while not work.done():
                    await asyncio.wait([work], timeout=0.05)
                    if not work.done() and await request.is_disconnected():
                        robot.shutdown.set()
                return work.result()
            except asyncio.CancelledError:
                robot.shutdown.set()
                raise

        mcp.tool(structured_output=False)(invoke)
        return invoke

    @tool
    def task_control(task: str | None = None, scope: Scope | None = None,
                     finish_task_id: str | None = None):
        """无参只读检查，ready 表示状态和相机流可读。task 与 scope 一起申请运动授权，范围含 Base 米坐标上下界、相对 Yaw 度数范围、动作和次数。仅传 finish_task_id 撤销。"""
        nonlocal frame
        current, frame = frame, None  # 授权只消费最近一次成功观测，检查、取消后也不复用
        if robot is None:
            if any(x is not None for x in (task, scope, finish_task_id)):
                return error("READ_ONLY", "回放没有任务授权")
            return dict(ok=True, mode="replay", ready=False, motion_authorized=False, task_mode=False,
                        issues=["仅有历史观测，无实时设备"])
        if task is None and scope is None:
            return robot.ready() if finish_task_id is None else robot.finish(finish_task_id)
        if task is None or scope is None or finish_task_id is not None:
            return error("INVALID_REQUEST", "请单独检查、申请或结束任务", True)
        return robot.authorize(task, scope.model_dump(), current)

    @tool
    def get_state(task_id: str | None = None):
        """读取 TCP、相对 Yaw、夹紧轴方位、关节和夹爪。仅传入当前 task_id 才返回一次性 state_id。"""
        if robot is None:
            return dict(ok=True, mode="replay", motion_enabled=False, pose_m_rad=recording.pose,
                        note="只含录像拍摄位姿，无实时关节或夹爪状态")
        return robot.state(task_id)

    @tool
    def observe():
        """获取一张未缩放的腕部 RGB 图和拍摄信息。新观测替换上一帧。"""
        nonlocal frame
        current = replace(recording) if robot is None else robot.observe()
        try:
            info = dict(ok=True, mode="replay" if robot is None else "live",
                        observation_id=current.id, width=640, height=480,
                        pixel="左上(0,0)，u向右，v向下", K=current.K.tolist(),
                        host_received_s=current.stamp, pose_m_rad=current.pose,
                        **wrist(current.pose[3:], reference),
                        gripper=current.state["gripper"] if current.state else None,
                        leveling=current.camera["apply_leveling"])
            image = Image(data=current.png(), format="png")
            metadata = json.dumps(info, ensure_ascii=False, allow_nan=False)
        except Exception as exc:
            raise Rejected(str(exc), "DATA_ERROR") from exc
        frame = current
        return [image, metadata]

    @tool
    def pixels_to_world(observation_id: str, pixels: list):
        """同帧原图整数像素 [[u,v], ...] 转 Base 表面点（m），单点也传列表。按序检查 results 各项的 ok，表面点不能直接用作 TCP 目标。"""
        if frame is None or frame.id != observation_id:
            return error("STALE_FRAME", "观测已失效，请重新 observe", True)
        if not pixels:
            return error("INVALID_REQUEST", "pixels 至少需要一个像素", True)
        results = []
        for pixel in pixels:
            # 格式错误也走原有的帧时效和整数像素检查，避免整批预校验失败。
            u, v = pixel if isinstance(pixel, list) and len(pixel) == 2 else (None, None)
            try:
                point = robot.locate(frame, u, v) if robot else frame.point(u, v)
                del point["observation_id"]
                results.append(dict(ok=True, **point))
            except ValueError as exc:
                results.append(dict(pixel=pixel, **error("INVALID_POINT", exc, True)))
        return dict(ok=True, observation_id=frame.id, results=results)

    @tool
    def move_to(state_id: str, x_m: StrictFloat | None = None, y_m: StrictFloat | None = None,
                z_m: StrictFloat | None = None, yaw_deg: StrictFloat | None = None):
        """连续 MoveL。Base 绝对 TCP 米坐标，Yaw 相对参考姿态绕 Base +Z 的绝对度数。省略项保持实测值，低位只传 Z。"""
        return robot.move_to(state_id, [x_m, y_m, z_m], yaw_deg)

    @tool
    def set_gripper(state_id: str, action: Literal["open", "close"]):
        """开爪或持续力控闭合，返回实际反馈。使用 get_state 的新 state_id。"""
        return robot.set_gripper(state_id, action)

    return mcp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--replay", type=Path, help="原项目的已标定 NPZ 录像")
    mode.add_argument("--live", action="store_true", help="连接设备，默认只读")
    parser.add_argument("--frame", type=int, default=0)
    parser.add_argument("--enable", action="store_true", help="允许现场逐任务确认，启动时无动作授权")
    args = parser.parse_args()
    config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text(encoding="utf-8"))
    if args.replay:
        if args.enable:
            parser.error("录像禁止使能")
        frame = replay(args.replay, args.frame, config)
        reference = rotation(config["workspace"]["reference_rpy_rad"])
        make_server(recording=frame, reference=reference).run(transport="streamable-http")
        return

    camera = Camera(config["camera"])
    robot = Robot(config, camera, allow_tasks=args.enable)
    server = make_server(robot)

    class LocalServer(uvicorn.Server):
        def handle_exit(self, sig, frame):
            robot.request_shutdown()  # 运动轮询中也响应终端中断
            super().handle_exit(sig, frame)

    try:
        for name, start in (("arm", robot.connect), ("camera", camera.start)):
            try:
                start()
            except Exception as exc:
                robot.startup_errors[name] = str(exc)
                print(name, "初始化失败，仅供诊断", exc, flush=True)
        app = server.streamable_http_app()
        LocalServer(uvicorn.Config(app, host="127.0.0.1", port=LIVE_PORT)).run()
    finally:
        try:
            robot.close()
        finally:
            camera.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
