"""本地 MCP 服务。录像回放和真机互斥，运动开关只在服务端。"""

import argparse
import asyncio
import json
import os
import secrets
import time
from dataclasses import replace
from functools import wraps
from pathlib import Path
from threading import Lock
from typing import Literal

import uvicorn
import yaml
from mcp.server.auth.provider import AccessToken
from mcp.server.auth.settings import AuthSettings
from mcp.server.fastmcp import FastMCP, Image
from pydantic import StrictFloat, StrictInt

from camera import Camera, replay

LIVE_PORT = 8766
URL = f"http://127.0.0.1:{LIVE_PORT}"


class Bearer:
    def __init__(self, secret):
        self.secret = secret

    async def verify_token(self, token):
        if token.isascii() and secrets.compare_digest(token, self.secret):
            return AccessToken(token=token, client_id="rua", scopes=[], resource=URL + "/mcp")
        return None


def make_server(robot=None, camera=None, recording=None):
    auth = {}
    if robot is not None:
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
        @wraps(fn)
        async def invoke(**kwargs):
            writing = robot is not None and fn.__name__ in ("move_to", "set_gripper")
            if writing:
                request = mcp.get_context().request_context.request
                if await request.is_disconnected():
                    raise RuntimeError("客户端已断开，取消请求")
            if not lock.acquire(blocking=False):
                raise RuntimeError("设备正忙，请等待当前请求确认后再读取状态")

            def run():
                try:
                    return fn(**kwargs)
                finally:
                    lock.release()
            work = asyncio.create_task(asyncio.to_thread(run))
            if not writing:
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
    def get_state():
        """读取实测 TCP (m/rad)、关节 (deg)、夹爪和安全状态。state_id 只可用一次。"""
        if robot is None:
            return dict(mode="replay", motion_enabled=False, pose_m_rad=recording.pose,
                        note="只含录像拍摄位姿，无实时关节或夹爪状态")
        return robot.state()

    @tool
    def observe():
        """获取一张未缩放的腕部 RGB 图和拍摄信息。新观测替换上一帧。"""
        nonlocal frame
        frame = None
        if robot is None:
            current = replace(recording)  # 每次请求产生新的观测编号
        else:
            current = robot.observe(camera)
        info = dict(mode="replay" if robot is None else "live",
                    observation_id=current.id, width=640, height=480,
                    pixel="左上(0,0)，u向右，v向下", K=current.K.tolist(),
                    host_received_s=current.stamp, pose_m_rad=current.pose,
                    gripper=current.gripper, leveling=current.camera["apply_leveling"])
        image = Image(data=current.png(), format="png")
        frame = current
        return [image, json.dumps(info, ensure_ascii=False)]

    @tool
    def pixel_to_world(observation_id: str, u: StrictInt, v: StrictInt):
        """将本次观测的整数像素投影到 Base，单位 m。结果是表面点，非目标 TCP。"""
        if frame is None or frame.id != observation_id:
            raise ValueError("观测已失效，请重新 observe")
        if robot is not None and time.monotonic() - frame.created > 90:
            raise ValueError("观测超时，请重新 observe")
        return frame.point(u, v)

    @tool
    def move_to(state_id: str, x_m: StrictFloat, y_m: StrictFloat, z_m: StrictFloat):
        """单段 MoveL 到 Base 下绝对 TCP XYZ，固定当前俯视姿态。使用 get_state 的新 state_id。"""
        nonlocal frame
        if robot is None:
            raise RuntimeError("录像模式禁止运动")
        frame = None
        return robot.move_to(state_id, [x_m, y_m, z_m])

    @tool
    def set_gripper(state_id: str, action: Literal["open", "close"]):
        """开爪或持续力控闭合，返回实际反馈。使用 get_state 的新 state_id。"""
        nonlocal frame
        if robot is None:
            raise RuntimeError("录像模式禁止夹爪动作")
        frame = None
        return robot.set_gripper(state_id, action)

    return mcp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--replay", type=Path, help="原项目的已标定 NPZ 录像")
    mode.add_argument("--live", action="store_true", help="连接设备，默认只读")
    parser.add_argument("--frame", type=int, default=0)
    parser.add_argument("--enable", action="store_true", help="申请在本次真机会话中使能")
    args = parser.parse_args()
    config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text(encoding="utf-8"))
    if args.replay:
        if args.enable:
            parser.error("录像禁止使能")
        frame = replay(args.replay, args.frame, config)
        make_server(recording=frame).run(transport="streamable-http")
        return

    from robot import Robot

    robot = Robot(config)
    if args.enable:
        robot.check_site()
    camera = Camera(config["camera"])
    server = make_server(robot, camera)

    class LocalServer(uvicorn.Server):
        def handle_exit(self, sig, frame):
            robot.shutdown.set()  # 运动轮询中也响应终端中断
            super().handle_exit(sig, frame)

    try:
        robot.connect()
        camera.start()
        robot.observe(camera)
        if args.enable:
            robot.enable()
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
