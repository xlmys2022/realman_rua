# RealMan RUA

本地监护式抓放实验。Codex CLI 通过 MCP 使用 RML63II-6FB、EG2-4C2 和腕部 D435。默认只读，未验收禁止运动。

## 第一次使用

使用当前用户的 Bash、Python 3.11 Conda 环境和 Codex CLI。当前用户需能访问控制器和相机。已装好依赖并登录可跳过。

```bash
cd "$HOME/Documents/robot/realman_rua"
conda activate realman_rua
python -I -m pip install -r requirements.txt
python -I -m pip check
codex login status || codex login
```

## 终端 A · 启动只读服务

```bash
cd "$HOME/Documents/robot/realman_rua" && (
  set -e
  source "$(conda info --base)/etc/profile.d/conda.sh"
  conda activate realman_rua
  RUA_TOKEN=$(openssl rand -hex 32)
  export RUA_TOKEN
  printf '仅供终端 B 输入：%s\n' "$RUA_TOKEN"
  python -EsB mcp_server.py --live
)
```

等待服务监听 `127.0.0.1:8766`。每次重启换令牌。仅在可信本机使用，不要把令牌放入聊天、配置或仓库。持有令牌的其他客户端也能调用服务，逐次审批仅由下面的 CLI 执行。

## 终端 B · 运行 Codex

确认现场图像可以交给模型处理。运行下段，在隐藏提示处输入 A 显示的令牌。无需另行注册 MCP。

```bash
cd "$HOME/Documents/robot/realman_rua" && (
  set -e
  read -rs -p 'RUA_TOKEN ' RUA_TOKEN
  printf '\n'
  [[ "$RUA_TOKEN" =~ ^[0-9a-f]{64}$ ]]
  export RUA_TOKEN
  codex --sandbox read-only --disable shell_tool -a on-request \
    -c 'approvals_reviewer="user"' \
    -c 'mcp_servers.rua.url="http://127.0.0.1:8766/mcp"' \
    -c 'mcp_servers.rua.bearer_token_env_var="RUA_TOKEN"' \
    -c 'mcp_servers.rua.tools.get_state.approval_mode="approve"' \
    -c 'mcp_servers.rua.tools.observe.approval_mode="approve"' \
    -c 'mcp_servers.rua.tools.pixel_to_world.approval_mode="approve"' \
    -c 'mcp_servers.rua.tools.move_to.approval_mode="prompt"' \
    -c 'mcp_servers.rua.tools.set_gripper.approval_mode="prompt"'
)
```

用 `/mcp` 核对 rua 的五个工具。先要求“只读取状态并观察桌面，报告 TCP、夹爪和方块位置”。只读应返回 `motion_enabled=false`。三个读取工具自动通过，`move_to` 和 `set_gripper` 每次都应弹出[工具审批](https://developers.openai.com/codex/config-reference/)。逐次核实参数再允许，未弹窗就停止实验。状态编号有效期 30 秒，超时须刷新并重新审批。

## 现场验收与抓放

1. 核对独立物理急停、人员隔离、碰撞保护、Base、Grip_plus、负载和相机标定。用独立基准点在中心、边界和不同高度复核定位误差，确认低位支撑和整段扫掠净空。
2. 扣除定位误差、停止距离、夹指、相机、线缆和持物余量后，由现场人员在 `config.yaml` 将 `workspace.accepted` 从 `null` 改为 `[[xmin,ymin,zmin],[xmax,ymax,zmax]]`。填写 Base 系 TCP 实测验收边界，单位米。起点须在区内，空爪张满，腕姿相对参考旋转角差 ≤3°。
3. 停止只读会话，重跑 A，仅将最后的 Python 命令换成 `python -EsB mcp_server.py --live --enable`。在 A 核对范围和限值，现场输入一次 `ENABLE`，然后用新令牌重启 B。服务不会自动回零。
4. 先由监护人员验证空载、停止和支撑条件，再尝试抓放。全程上限为 4 mm/s、SDK 1%、单步 10 mm。横移起终点 Z 均须 ≥61 mm，低位只允许垂直移动。仅在确认支撑且 Z 为 −27～−25 mm 时开合。

正常结束先核实现场，退出 B，再在 A 按 Ctrl+C。人员进入、意外运动或停止未确认时立即使用物理急停。Ctrl+C 仅请求软件中止，[轨迹停止仍保持动力](https://develop.realman-robotics.com/robot/apipython/classes/motionControl/)，不保证夹爪停止。故障锁定后先现场核查，禁止盲目重发。

离线回放可用 `python -EsB mcp_server.py --replay /path/to/recording.npz --frame 0`。回放监听 8765，只读历史帧，不连接设备。将 B 的端口换为 8765，省略令牌输入、校验、导出及 `bearer_token_env_var`。
