# robot · 实机状态桥

一个进程：独占 follower 串口，50Hz 读六关节角，换算成数字层的度，组 68 字节状态帧，30Hz 推给 WebSocket `:8765`。
默认以 `hold` 启动，保持扭矩。遥操、预设动作和保持共用同一个串口连接。浏览器连接数字层后端，后端以 `--source remote` 连接桥。

## 先用模拟桥验证

安装 `twin/requirements.txt` 中的依赖后，在仓库根目录运行 `python robot/selftest.py`。需要交互演示时，参见[数字层说明](../twin/README.md#mock-bridge)。

## 实机环境

下方是课程展示机的 WSL 环境记录。先确认本机的 USB 总线编号、串口对应关系和 LeRobot 校准 ID。示例使用 `ACM0` 作为 leader，`ACM1` 作为 follower。设备枚举顺序可能改变。

### 起（从插线到出画面）

1. **把两条 USB 线插回原来的口**（口固定 → busid 不漂）
2. **进 wsl**

```powershell
wsl -d Ubuntu --cd ~/lerobot
```

3. **attach** —— 用管理员权限启动 PowerShell，四个设备一次挂上

```powershell
'5-1','5-2','5-3','5-4' | ForEach-Object { usbipd attach --wsl --busid $_ }
```

先用 `usbipd list` 核对本机的 busid，按设备实际情况替换示例值。

4. **在 WSL 中确认串口编号、进环境**

```bash
ls -l /dev/ttyACM*
conda activate lerobot
```

口固定时就是 `ACM0 = leader`、`ACM1 = follower`；不对就拔 leader 那根线再看一次 `ls`，消失的那个是 leader。

5. **起桥**，按下文选择一个串口使用方式。
6. 在 Windows 启动数字层后端，打开 <http://127.0.0.1:8000/>。

### 停止演示

使用启动脚本时参见[启动与停止](../scripts/README.md)。手动启动时，先支撑好机械臂，在桥的终端按 `Ctrl+C`，再停止后端。确认桥已退出后再拔线。

## 串口使用方式

下面的命令从本仓库根目录执行。桥通过 `--drive` 设置初始模式，运行中可在控制台切换。默认同时连接两条臂。

**① 保持当前位置**（默认档位 `hold`）

```bash
python robot/robot_bridge.py --no-leader --port /dev/ttyACM1 --id zyf_follower
```

`hold` 不发送新动作。默认保持扭矩，`--release-torque` 只影响连接时的扭矩设置，后续仍能收到切档请求。

**② 遥操与屏幕跟随**

```bash
python robot/robot_bridge.py --port /dev/ttyACM1 --id zyf_follower \
  --teleop --leader-port /dev/ttyACM0 --leader-id zyf_leader
```

**③ 官方 teleoperate / 录数据（要停桥，分时）**

```bash
# 先 Ctrl+C 停桥
lerobot-teleoperate \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=zyf_follower \
  --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=zyf_leader
```

**④ 推理时也要屏幕跟随** —— 用 `rollout_bridge.py` 把 `lerobot-rollout` 包起来

```bash
python robot/rollout_bridge.py \
  --strategy.type=base \
  --policy.path=TrebleY/act_pickplace_v2 --policy.device=cuda \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=zyf_follower \
  --robot.cameras='{"overhead":{"type":"opencv","index_or_path":0,"fps":30,"width":640,"height":480,"fourcc":"MJPG"},"wrist":{"type":"opencv","index_or_path":2,"fps":30,"width":640,"height":480,"fourcc":"MJPG"}}' \
  --task="pick and place" --duration=10
```

就是把 `lerobot-rollout` 这个命令名换成 `rollout_bridge.py`，**参数一字不动**。

为什么必须这样：`lerobot-rollout` 独占 follower 串口，串口又是点对点的，没法旁听，所以桥只能
**在同一个进程里**取数——它给 `SO101Follower.get_observation` 挂了个钩子，读到观测就顺手转成
68 字节帧推出去。推理逻辑一行没改，钩子失败也不会影响推理。

本脚本自己的参数（写在前面，不与 rollout 的冲突）：`--ws-port`（默认 8765）、`--push-hz`（30）、
`--offsets`（默认 `robot/offsets.json`）、`--repeat N`（连续跑几轮）、`--repeat-gap`（轮间停几秒）、`--quiet`。
同时别开其他占用 follower 的进程 —— 抢同一个串口和同一个 8765。

注意 `--duration=10` 是**十秒**，不是十次。要反复演示用这两个：

```bash
--repeat 10 --duration=10     # 跑 10 轮，每轮 10 秒
--duration=0                  # 一直跑，不停
```

`--robot.cameras` 必须是合法 JSON，别把示例里的占位符直接跑 —— 写错脚本会先拦下来并给正确样例
（lerobot 自己的报错只会说 `robot: ... got None`，指不到是哪一项）。

## 后端两种起法（Windows）

接实机（数据来自桥，`:8765` 必须已经在跑）：

```bash
python twin/server/main.py --source remote --remote-url ws://localhost:8765
```

不接实机（动作库当替身，三个动作循环）：

```bash
python twin/server/main.py
```

只开页面、什么数据流都不要（看静态模型 / 零位姿态）：

```bash
python twin/tools/serve.py
```

若端口被占用，先确认之前的演示进程已退出，或按[数字层说明](../twin/README.md)指定新的端口。

## 零位标定（第一次必做，换了校准也要重做）

把 follower 摆成**参考姿态**：其余五个关节归零、**腕部自转摆到与数字层 -90° 一致**（下面那张图；这一档在实机读数上是 0 附近）。然后：

![参考姿态](ref_pose.png)

```bash
python robot/robot_bridge.py --capture-zero --port /dev/ttyACM1 --id zyf_follower
```

把打印的 JSON 存成 `robot/offsets.json`（已经有一份 2026-10-24 实测的，重新测量后再更新）。`offset = 参考姿态 − 实机读数`，即 `twin_angle = raw + offset`。
**符号必须这么量出来，不要按公式推** —— 推错了数字层整体偏几十度，动作再顺也是假的。

腕部那一项正常值是 **≈ -87°**，不是 ≈ 0：数字层 -90° 对应实机读数 0，差的那 90° 就该落在这个 offset 里。

参考姿态要换（比如锚到你摆起来更顺手的某个姿态）：

```bash
--ref-pose "0,0,0,0,-60,0"         # 六个数
--ref-pose "wrist_roll=-60"        # 或者只写要改的关节，其余按 0
```

换了参考姿态就必须重新测量 offsets —— 它锚在哪个姿态，量的时候实机就得摆在哪个姿态。

## 自检（不需要机械臂）

```bash
python robot/selftest.py
```

没找到桥就自己用 `--fake` 起一个。检查换算公式、offset 文件、帧长、帧率、序号、关节变化和未连接时的初始状态。
**真机姿态对不对它判不了**，那要靠眼睛看。
