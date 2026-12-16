# RealMan RUA

Codex CLI 通过五个 MCP 工具操作 RML63II-6FB、EG2-4C2 和腕部 D435。Codex 看原图，自主选择像素、观察位置、动作和验收方式。Python 负责设备读写、几何计算与安全检查。

**当前默认禁止运动。** 回放服务不连接硬件。真机服务默认只读。配置中的 `workspace.accepted` 为空，使能请求会在连接前被拒绝。严禁直接将规划范围填成验收区。

## 1. 开发环境

在项目根目录使用 Bash。已创建过环境时从 `conda activate` 开始。

```bash
source "$(conda info --base)/etc/profile.d/conda.sh"
conda create -n realman_rua python=3.11 pip -y
conda env config vars set -n realman_rua PYTHONPATH= PYTHONNOUSERSITE=1
conda activate realman_rua
python -I -m pip install -r requirements.txt
python -I -m pip check
python -EsB mcp_server.py --help
```

本机已安装 Codex CLI。新主机可按 [Codex CLI 安装指南](https://developers.openai.com/codex/cli/) 安装。下面的安装命令仅用于未安装的 Linux 主机。

```bash
curl -fsSL https://chatgpt.com/codex/install.sh | sh
codex --version
```

使用可接收图片的 Codex 模型。真实模型会话会把工具返回的图像交给模型处理，请先检查现场图像是否可以用于该会话。纯本地回放测试无需模型登录。

## 2. 先验证回放

终端 A 启动单帧回放。只读使用旧项目的录像，正式服务不依赖旧项目。

```bash
conda activate realman_rua
D=../realman_rl_simtoreal/outputs/validation/realman_ppo_deployment
python -EsB mcp_server.py --replay "$D/placement_check.npz" --frame 0
```

终端 B 在项目根目录中用独立的开发配置注册一次。不要把真机凭据放入这里。

```bash
export CODEX_HOME="$HOME/.codex-rua-replay"
mkdir -p "$CODEX_HOME"
codex login
codex mcp add rua --url http://127.0.0.1:8765/mcp
codex mcp get rua
```

以后只需启动回放服务并运行下面的命令。可在 Codex 中用 `/mcp` 检查工具。

```bash
CODEX_HOME="$HOME/.codex-rua-replay" codex --sandbox read-only --disable shell_tool \
  "只用 rua 读取图像。指出方块颜色、顶面中心像素、相邻桌面像素，分别查询三维坐标并估算高度差。"
```

用 Ctrl+C 结束回放。换成 `pregrasp_handoff.npz` 可以检查另一个拍摄位置。回放不更新硬件状态，两个运动工具始终拒绝执行。

### 无需启动服务的离线复查

在已激活的开发环境执行。以下代码检查原始帧与返回 PNG 是否逐像素一致，并对比已选像素的深度与坐标。

```bash
python -EsB - <<'PY'
from pathlib import Path
import cv2, numpy as np, yaml
from camera import replay
from robot import Robot
cfg = yaml.safe_load(Path("config.yaml").read_text())
assert not Robot(cfg).enabled
root = Path("../realman_rl_simtoreal/outputs/validation/realman_ppo_deployment")
for name, n, u, v in [("placement_check", 5, 375, 346), ("pregrasp_handoff", 8, 413, 404)]:
    z = []
    for i in range(n):
        frame = replay(root / (name + ".npz"), i, cfg)
        bgr = cv2.imdecode(np.frombuffer(frame.png(), np.uint8), cv2.IMREAD_COLOR)
        assert np.array_equal(bgr[:, :, ::-1], frame.rgb)
        top, table = [frame.point(x, v) for x in (u, u + 46)]
        z.append([top["xyz_base_m"][2], table["xyz_base_m"][2], table["raw_base_m"][2]])
    a, b, raw = np.median(z, axis=0) * 1000
    print(name, "顶面、桌面、未校正桌面、相对高度 (mm)", np.round([a, b, raw, a-b], 2))
    assert abs(a - b - 20) < 2 and abs(b + 40) < abs(raw + 40)
PY
```

## 3. 接口与坐标

| 工具 | 输入和反馈 |
|---|---|
| `observe()` | 原尺寸 PNG、观测编号、内参 K、收包时间、拍摄时 TCP 位姿。真机另有夹爪反馈 |
| `pixel_to_world(observation_id,u,v)` | 同一帧整数像素对应的表面点，返回原始与校正后 Base XYZ、中心深度和邻域深度中位数 |
| `get_state()` | 实测机械臂、轨迹、夹爪、故障和权限。使能时同时返回一次性 state_id |
| `move_to(state_id,x_m,y_m,z_m)` | Base 系绝对 TCP 位置。单段 MoveL，保持当前俯视姿态。可自主移动腕部相机观察 |
| `set_gripper(state_id,action)` | open 张满，close 持续力控闭合。以实际模式、开口和力确认 |

每次动作前获取新状态编号，30 秒内使用一次。新状态或真机拍摄会替换编号。新观测、动作请求或 90 秒超时使旧真机观测失效。忙时拒绝并发请求。协议中没有使能、解锁、速度覆盖或任意 SDK 调用。

- RGB 左上角为 (0,0)，u 向右，v 向下。深度与 RGB 同为 640 × 480。使用设备的实际内参、深度比例和流间外参，修正对齐后的光轴深度。当前只接受现场已知的零畸变系数。
- 先预热 120 帧。拍摄前后读回关节和位姿，要求静止、配对时间窗不超过 250 ms。硬件时钟无法与主机直接比较时，等待新帧并核查两路时间差。像素无深度或邻域跨越明显边界时拒绝求点。
- `p_raw = T_base_tcp @ T_tcp_color @ [Z * inv(K) @ [u,v,1], 1]`。TCP 已包含工具偏移。控制器位置单位 m，固定轴 XYZ 欧拉角单位 rad，关节单位 deg。
- `p_leveled = base_leveling @ p_raw`。只在视觉测量中校正一次。`xyz_base_m` 默认取校正值。SDK 位姿和 MoveL 目标均保持原 Base，不能再次旋转。校正开关由现场配置控制。
- 标定源自原项目 2026-11-27 的手眼、TCP 和基座校正，以及 EG2-4C2 的现场开口曲线。开向毫米数沿用闭向曲线，超范围时只报告原始值。方块顶面、几何中心和夹持 TCP 高度各有不同。

### 已做的离线视觉核对

两组首帧均通过 Codex CLI 0.177.4 的本地 MCP 客户端复核，返回的 PNG 与录像 RGB 逐像素一致。当前 Codex 会话读图选点，其余帧沿用同组像素检查重复性。没有启动第二个联网模型任务。

| 回放 | 顶面 / 桌面像素 | 顶面 Z 中位数 | 桌面 Z 中位数 | 未校正桌面 Z | 高度差 |
|---|---|---:|---:|---:|---:|
| placement_check，5 帧 | (375,346) / (421,346) | −18.52 | −38.04 | −28.57 | 19.52 |
| pregrasp_handoff，8 帧 | (413,404) / (459,404) | −18.27 | −37.72 | −28.22 | 19.45 |

表中长度单位为 mm。现场名义桌面 Z 为 −40 mm。校正使这两组桌面高度更接近参考值，仍有约 2 mm 残差。两次采集没有独立实测的三维基准，无法据此证明全工作区 XY、Z 绝对精度。禁止直接把这些样例像素或偏差当成现场目标。

## 4. 工位规划与现场验收

Base 中的候选 TCP 范围为 X 150～650、Y −250～250、Z −28～180 mm。XY 按 500 × 500 mm 规划。Z 下边界离名义桌面 12 mm，这只是 TCP 高度，夹指净空须另测。横移要求实测 Z 至少 60 mm，指令预留 1 mm。低位只允许垂直移动。开合限于有实物支撑的 −27～−25 mm 高度带。

厂商独立 Algo 在名义 RML63II、6FB、256 mm 工具、参考俯视姿态下，以历史观察位关节为种子，按 25 mm 网格每层抽查 441 点。检查单次逆解、关节限位余量 1°、自碰撞与位置正解误差 0.5 mm。

| Z (mm) | −26.05 | 60 | 100 | 140 | 180 |
|---|---:|---:|---:|---:|---:|
| 通过点数 | 441 | 441 | 438 | 435 | 418 |

这里只验证了离散点。实际连通路径、支撑面、相机、线缆、夹爪和持物扫掠空间仍须现场确认。服务按不超过 2 mm 的间隔预检直线，使用厂家算法逐点核对关节连续性、自碰撞和正解。未设置动态避障，工位必须隔离人员，移除干涉物。

| 档位 | 监测上限 mm/s | SDK 比例上限 | 单步 mm |
|---|---:|---:|---:|
| trial 首次验收 | 4 | 1% | 10 |
| normal 低位或持物 | 10 | 3% | 25 |
| normal 高位空爪 | 25 | 8% | 80 |

这些是待验证的设计上限。实际速度比例按现场读回的最大线速向下取整。若控制器仍为 0.25 m/s，对应指令上限为 2.5、7.5、20 mm/s。最低比例仍超限时拒绝执行。持物和低位以整段中更保守的条件为准。

### 现场确认顺序

1. 先完成下面的权限隔离。由现场负责人核查物理急停、控制器保护和人员隔离。核对型号、真实模式、Base / Grip_plus、负载及重心、夹爪安装和相机序列号。
2. 使用只读服务，在工作区中心、边缘、不同距离及高度检查独立测得的 Base XYZ 标志点。由现场操作员安排停稳位置。比较校正前后残差及跨视角一致性，复核图像像素、遮挡和夹持高度。任一位置超出工位允许误差时重新标定或缩小范围。
3. 通过示教器和现场测量先确定小范围无碰撞的试验内区，包含起点并扣除定位误差、停止距离及全部外设净空。确认整块内区内的低位都有平整桌面支撑。把审核后的范围和 `trial` 填入受保护副本的 `workspace.accepted`。应用需从该内区的已核实俯视姿态、空爪张满状态启动，不自动回零。
4. 现场监护下先核对空载小位移、速度、路径、夹爪反馈、通信中断与停止。另验收持物、落点支撑、动态净空及停止距离。逐步扩区，只有对应速度也通过验收后才将档位改为 `normal` 并重启。无法确认的区域保持禁用。

## 5. 真机隔离与启动

运行环境使用独立 Linux 账户。管理员将已审核的七个文件部署至 `/opt/realman_rua`，用只读的独立 Python 3.11 环境运行受保护副本。下面约定部署环境前缀为 `/opt/conda/envs/realman_rua`。这是现场部署示例，本次开发没有创建系统账户或修改防火墙。

- `rua-service` 由现场人员使用，独占控制器网络、相机设备和交互终端。只允许该账户访问控制器。服务代码、配置和解释器由管理员维护，禁止从开发者可写目录加载 Python。
- `rua-agent` 只读访问包含 AGENTS.md 的工作目录。禁止 sudo、访问控制器网段、相机设备、服务终端和修改服务进程。用主机防火墙或网络隔离实际验证，包括直接访问控制器的尝试应被拦截。开发账户也不得持有现场操作凭据。
- 真机服务只监听 127.0.0.1:8766。每次现场会话使用独立的随机 Bearer 令牌，安全传给两个操作终端。令牌允许调用已使能服务的全部五个工具，勿写入仓库、提示词或聊天。不要共用开发版 Codex 配置。

管理员可在已准备好上述目录和账户的现场主机部署。下列命令从已审核的项目目录执行，管理员的 Conda 需可用。

```bash
install -d -m 0755 /opt/realman_rua
install -m 0644 robot.py camera.py mcp_server.py config.yaml AGENTS.md requirements.txt README.md /opt/realman_rua/
conda create -p /opt/conda/envs/realman_rua python=3.11 pip -y
/opt/conda/envs/realman_rua/bin/python -I -m pip install -r /opt/realman_rua/requirements.txt
```

首次在 `rua-agent` 的独立账户下注册。按 [Codex MCP 配置](https://developers.openai.com/codex/mcp/) 使用环境变量传递令牌。

```bash
cd /opt/realman_rua
codex login
codex mcp add rua --url http://127.0.0.1:8766/mcp --bearer-token-env-var RUA_TOKEN
codex mcp get rua
```

### 日常只需要两个终端

终端 A（rua-service）在本地生成一次随机令牌，例如用 `openssl rand -hex 32`，通过现场安全渠道同步。以下命令使用隐藏输入。只读验收时执行

```bash
cd /opt/realman_rua
read -rs -p 'RUA_TOKEN ' RUA_TOKEN && export RUA_TOKEN
/opt/conda/envs/realman_rua/bin/python -EsB mcp_server.py --live
```

验收配置已填写、现场具备启动条件时，将最后一行换为

```bash
/opt/conda/envs/realman_rua/bin/python -EsB mcp_server.py --live --enable
```

现场人员核对终端显示的内区、限速及急停条件，输入一次 `ENABLE`。授权持续到本服务退出或锁定。服务运行时保持现场监护。

终端 B（rua-agent）使用同一令牌启动 Codex。通过 [Codex 配置项](https://developers.openai.com/codex/config-reference/) 仅对 rua 服务预先批准工具，保持只读沙箱并禁用 Shell。组织策略如有额外限制，先在只读服务验证。

```bash
cd /opt/realman_rua
read -rs -p 'RUA_TOKEN ' RUA_TOKEN && export RUA_TOKEN
codex --sandbox read-only --disable shell_tool -a never \
  -c 'mcp_servers.rua.default_tools_approval_mode="approve"'
```

在同一会话直接输入自然语言任务，例如“观察桌面，将绿色方块移到蓝色标记内，最后核实位置”。服务无需逐动作或逐任务确认。画面有歧义、工具拒绝或未能验证时应如实报告。

### 中止和故障

- 紧急情况使用现场独立物理急停。终端 A 的 Ctrl+C 只请求软件中止。第三代控制器不支持 SDK 的 `rm_set_arm_emergency_stop`。[`rm_set_arm_stop` 是保持动力的轨迹停止](https://develop.realman-robotics.com/robot/apipython/classes/motionControl/)，通信中断或进程崩溃时可能无法送达，且不保证停止夹爪。
- 服务监测控制器反馈、轨迹偏差、速度、碰撞等级和夹持状态。动作中检测到请求断开、取消、超时或异常时，尝试止停并锁定。回执不明的写命令绝不自动重发。不会自动复位、松爪或回零。现场核查后重新启动并使能。
- 结束 Codex 会话不会自动关闭独立服务。结束使用后现场确认设备与工件状态，关闭服务并在两个终端执行 `unset RUA_TOKEN`。
