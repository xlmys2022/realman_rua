# RealMan RUA

本机双终端，Codex CLI 通过 MCP 串行操作 RML63II-6FB、EG2-4C2 和腕部 D435。继续使用 RealMan SDK、Base、Grip_plus、现有手眼外参和工作空间。默认只读。现场人员负责物理急停、人员隔离和实际扫掠净空。仅在可信本机运行，先确认现场图像可以交给模型处理。

## 双终端启动

使用已有 Python 3.11 Conda 环境 realman_rua 和已登录的 Codex CLI。第一次安装依赖可在项目目录激活环境后运行 `python -I -m pip install -r requirements.txt` 和 `python -I -m pip check`。无需额外依赖或注册全局 MCP。

### 终端 A · 现场服务

```bash
cd "$HOME/Documents/robot/realman_rua" && (
  set -e
  source "$(conda info --base)/etc/profile.d/conda.sh"
  conda activate realman_rua
  RUA_TOKEN=$(openssl rand -hex 32)
  export RUA_TOKEN
  printf '仅供终端 B 输入：%s\n' "$RUA_TOKEN"
  python -EsB mcp_server.py --live --enable
)
```

等待 A 监听 127.0.0.1:8766。连接后记录实测 TCP 位姿、关节和夹爪反馈，终端显示位姿和夹爪状态。无需预先张满或回到指定姿态。启动不回零、不开合夹爪、不使能关节、不清除报警。每次重启换令牌，不要将令牌放入聊天、仓库或配置。

默认只读，`--enable` 仅允许申请运动授权。夹爪未张满、位姿超出运动范围或未填写验收区时，仍可读取状态、静止拍摄。新任务授权仍要求空爪张满，启动时的接触读数不作为持物确认。初始化失败会报告具体设备并禁止授权。

### 终端 B · Codex

```bash
cd "$HOME/Documents/robot/realman_rua" && (
  set -e
  read -rs -p 'RUA_TOKEN ' RUA_TOKEN
  printf '\n'
  [[ "$RUA_TOKEN" =~ ^[0-9a-f]{64}$ ]]
  export RUA_TOKEN
  codex --sandbox read-only --disable shell_tool -a on-request \
    -c 'mcp_servers.rua.url="http://127.0.0.1:8766/mcp"' \
    -c 'mcp_servers.rua.bearer_token_env_var="RUA_TOKEN"' \
    -c 'mcp_servers.rua.tool_timeout_sec=180' \
    -c 'mcp_servers.rua.enabled_tools=["task_control","get_state","observe","pixel_to_world","move_to","set_gripper"]' \
    -c 'mcp_servers.rua.default_tools_approval_mode="approve"'
)
```

在 B 输入 `/mcp` 核对 rua 的六个工具。[CLI 工具设置](https://developers.openai.com/codex/mcp/)仅对这个服务自动通过调用。真正的动作授权由 A 执行。若本机管理策略另有审批要求，应遵守现场策略。

### 一次任务

1. 在 B 下达自然语言任务。无参 `task_control()` 的 `ready` 表示可回读状态且相机流有活性，`task_mode` 表示允许申请任务，`motion_authorized` 表示已获运动授权。用 `get_state()` 查看实时反馈，用 `observe()` 获取定位和申请所需的新帧。
2. 先规划，再用新鲜观测复核。A 显示任务、Base TCP 边界、Yaw、动作、次数和该帧剩余有效时间。核对目标、急停、人员隔离、支撑面和整段扫掠净空，在剩余时间内输入 A 此次显示的完整 `AUTHORIZE xxxx`。其他输入取消。确认前后复查联锁和起点，真机帧从接收时起有效 90 秒，人工确认共用这段时间。
3. Codex 在每次写入前凭 task_id 获取一次性状态编号，完成视觉验证后主动结束授权。总限时 600 秒，空闲 120 秒，最多 40 次实际下发。带任务编号的有效取状态、任务中成功观测、有效选点和动作完成刷新空闲时间，不延长总时间。
4. 正常退出前确认已撤销授权、空爪、轨迹结束且停稳，退出 B，再在 A 按 Ctrl+C。执行中断连或取消会通知动作线程停止。A 的 Ctrl+C 是软件中止。发生人员进入、意外运动或停止未确认时立即使用独立物理急停。[控制器轨迹停止](https://develop.realman-robotics.com/robot/apipython/classes/motionControl/)后仍保持动力，不保证夹爪停止。禁止盲目重发、自动松爪或解除锁定，故障后由现场人员核查。

## 最简现场复测

先由现场人员核查上次锁存的原因、设备报警、停稳、支撑、隔离和急停。软件修改不会清除原故障。先只读检查，再按顺序将下面的独立任务交给 B，每项运动只在 A 确认一次。未知回执、意外运动或安全条件不明立即停止。只用实际验证通过的范围做自主任务。

1. **复现返程**　高位空爪，确认 Z ≥61 mm 且有余量。选水平净空方向一次直移 40 mm，停稳后跨过后台监测周期，再回到原位。报告两程 SDK 比例、速度、停稳时间和误差。
2. **旋转与视觉**　高位空爪保持 TCP XYZ，依次到 Yaw +15°、−15°、0°。每次重新观察同一基准，核对 TCP 漂移、角速度和定位。独立核对实际距离、角度和用时。
3. **抓放**　在确认支撑的 20 mm 方块上垂直下降，原位开合并记录模式、开口与力。未确认就保持支撑。验证后抓起，高位沿 Base +X 搬运 50 mm，下降至支撑位释放，核实张开后垂直撤离并重新定位。组合运动须另行验证。

## 到位、停稳与保护

| 项目 | 条件与处理 |
|---|---|
| 普通到位 | XY 合成误差 ≤5 mm、Z ≤5 mm、Yaw ≤5°。已满足即成功，不下发、不扣次数。组合移动省略已满足的分量，仍按原请求验收。 |
| 停稳、后台、开合与拍摄 | 同时满足 TCP ≤5.0 mm、最大关节差 ≤1.0°、姿态差 ≤5.0°。拍摄还要求前后模式一致。 |
| MoveL 结束 | 已看到运动后回到空闲，或空闲且到位，才开始确认。最多 1 s，连续 ≥200 ms 对照区间首样本。超差重新计稳定时间，绝对期限不变。测速、报警、轨迹、碰撞和净空保护持续有效。 |
| 固定参考 | 按授权时的实测位姿建立，每次 MoveL 停稳后更新。后台每 200 ms 和下一动作起点均对照同一位置。读状态、拍照、开合不移动参考。0.3587 mm 单值不能证明噪声或危险，须结合轨迹、速度、关节和后续累计变化。 |
| 工作空间 | Base TCP 验收区见 config.yaml，任务范围只能更小。Yaw 相对参考俯视姿态绕 Base +Z，范围 ±45°，去掉 Yaw 后倾角偏差 ≤3°。桌面 Z −40 mm。 |
| 路径 | 每段 ≤100 mm，每 ≤2 mm、≤2° 采样。SDK 逆解、相邻关节差 ≤4°、关节限位内缩 1°、自碰撞和 FK 一致性（≤0.5 mm、≤0.1°）只做下发前预检。实测仍检查关节、碰撞和空间。碰撞等级 4。 |
| 运动中 | 直线偏差 ≤1 mm，规划姿态差 ≤0.3°，到位后按 Yaw 容差验收并保护倾角变化 ≤0.3°。纯旋转 TCP 漂移 ≤0.5 mm。横移和旋转起终点 Z ≥61 mm，实测路径下限 60 mm。低位只传 Z，保持实测 XY 和姿态，整段用低速。 |
| 速度 | 高位空爪、持物、低位上限分别 10、8、4 mm/s，角速度 3°/s，关节 12°/s。按高位 5 mm/s、低位 2.5 mm/s、旋转 2°/s 和[控制器上限](https://develop.realman-robotics.com/robot/apipython/classes/tipVelocityParameters/)取较小整数比例，低于 1% 拒绝。保留原 2% 换算条件，[MoveL 比例](https://develop.realman-robotics.com/robot/apipython/classes/movePlan/)不保证实际速度。 |
| 测速 | 位姿配对该次机械臂查询的起止中点，首段从下发前最后一组读数算起。运动轮询等待 30 ms，回读和相邻采样间隔上限 350 ms。相邻采样与 ≥150 ms 窗口分别检查，位移差余量 0.1 mm、角度差一格 0.001 rad（约 0.0573°），关节相邻差余量 0.03°。窗口不足时峰值为 null。 |
| 时限 | SDK 通信 250 ms，单个动作预算上限 150 s，MoveL 按 3 s 加两倍预计时间，开合 12 s，持物预留释放时间和次数。故障停止另行确认轨迹为零且相邻关节变化 <0.02°，最多 5 次，间隔 40 ms。 |

## 六个工具

- `task_control()` 检查设备。申请用 `task_control(task=描述, scope=范围)`，结束用 `task_control(finish_task_id=任务编号)`。scope 含 workspace（米，两组 XYZ 上下界）、yaw_range_deg、actions（move、rotate、open、close 的必要子集）和 max_actions。含起点、停稳余量、释放和撤离。
- `get_state(task_id)` 返回 30 秒单用的 state_id。无参只读。新状态、观测、检查和动作使旧编号失效。新观测、检查、授权申请和动作使旧图失效。
- `observe()` 获取 640 × 480 RGB 和拍摄位姿。30 fps，两路帧号推进即有流活性。非阻塞轮询偶尔无帧可继续，超过 600 ms 未推进按失联处理，未授权时可额外等 200 ms。500 ms 只计取帧，单次等待 ≤200 ms。要求同一时钟域、配对差 ≤38 ms。全局或系统时间戳须在拍摄开始至接收后 5 ms 内，硬件时钟先等 ≥70 ms。保留有效深度和非恒定彩色图检查。
- `pixel_to_world(observation_id,u,v)` 用实测 TCP 和原标定求表面点，水平校正一次。中心深度有效，5×5 邻域有效率 ≥70%，极差 ≤8 mm，中心与中值差 ≤4 mm。选点和方向计算见 AGENTS.md。
- `move_to(state_id,x_m,y_m,z_m,yaw_deg)` 使用绝对目标，省略项保持。一次预检后只发一次非阻塞 MoveL，不排队。motion 返回比例、窗口峰值、耗时、停稳时间和采样间隔。
- `set_gripper(state_id,action)` 只在 Z −27～−25 mm 开合，常用 −26.05 mm，须确认实际支撑。速度指令 100、力控指令 50，轮询等待 40 ms。连续两次反馈均满足结束条件才确认。模式 1 且开口原始值为 949～1001（约 68～71 mm）判为张满，模式 2 判为空夹。夹持确认和搬运期间均要求模式 6（力控接触）且夹持力为 50～787 g（含端点）。开口反馈仍须为有限值，返回原始值和标定范围内的毫米估算值，夹持判定不限制开口大小。允许接触初期 200 ms 建立力反馈，超上限立即停止。现场新读数先在支撑位记录，不自动扩展搬运范围。

## 返回与恢复

先检查 MCP 调用，再确认业务 ok 和所需字段。action_sent 指本次调用，fault_action_sent 指故障动作。下发不等于完成，未知回执禁止重发。

- 在安全、无在途动作且授权有效时，recoverable=true 且 action_sent=false 可原地恢复。STALE_STATE 只刷新状态，STALE_FRAME、FRAME_UNAVAILABLE 重拍，INVALID_POINT 换点，图像 DATA_ERROR 重新获取，PLAN_REJECTED 重规划或分段。同一问题最多再试两次。
- EMPTY_GRASP 已完成闭合，保持支撑，新图确认后另取状态张开并重规划。GRIP_UNCONFIRMED 返回实测读数，禁止移动或自动松爪。TARGET_MISSED 表示轨迹已正常结束且停稳但未达标。安全时结束任务，报告原因。
- 实测越界、报警、超速、碰撞、意外运动、失联、持物异常或无法确认动作结果时撤权、锁存并尝试停止。FAULT_LATCHED 保留 cause_code。禁止自动清警或解锁。SDK 自碰撞不覆盖实际工位人员、桌面、外装相机、夹爪、线缆和工件，视觉及轮询不能替代物理防护。

## 离线回放

在已激活的环境运行 `python -EsB mcp_server.py --replay /path/to/recording.npz --frame 0`。终端 B 改用 8765 端口，省略令牌读取、校验、导出及 bearer_token_env_var。只读取匹配原始标定的历史帧，不加载设备 SDK。
