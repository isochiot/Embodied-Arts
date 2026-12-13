# 一臂三身

[English](README.md) · **中文** · [无硬件演示](#demo) · [技术说明](#implementation)

第一次进入遥操，屏幕上的机械臂跟着实物一起动。第二次进入，实物仍然听从操作者，屏幕上的底座、肘部和腕部却转向了反方向。另一块屏幕保留关节读数，并高亮与当前动作相关的代码。此时，你会相信哪一块屏幕？

香港中文大学（深圳）AIE3001《人工智能与人机交互》课程交互装置。

![SO-101 数字模型夹起红色方块，右侧显示关节角和高亮代码](twin/live.png)

*单屏预览把展览中的两块屏幕并排显示。红色方块是虚拟物体。*

<a id="demo"></a>

## 无硬件演示

准备 Python 3.12+ 虚拟环境和支持 WebGL 的浏览器。在仓库根目录安装依赖，首次启动时下载模型与前端资源。

```bash
python -m pip install -r twin/requirements.txt
python twin/tools/fetch_assets.py
python twin/server/main.py --no-record
```

打开 <http://127.0.0.1:8000/>，可看到挥手、夹取虚拟方块和鞠躬三个动作循环播放。拖动鼠标旋转视角，展开「关节角」面板手动调整姿态。资源下载完成后可离线运行。

**体验镜像交互。** 先停止动作库后端，再打开两个终端，分别启动模拟桥和数字层后端。

```bash
python robot/robot_bridge.py --fake --host 127.0.0.1 --drive hold
```

```bash
python twin/server/main.py --source remote --remote-url ws://127.0.0.1:8765 --no-record
```

刷新页面，按 `1` 进入遥操，按 `3` 停住，再按 `1`。等一秒过渡完成后，对照底座、肘部和腕俯仰的目标角与输入角。

## 三个工程问题

| 问题 | 实现 | 如何验证 |
|---|---|---|
| 遥操和预设动作都要用同一个串口 | [桥接进程](robot/robot_bridge.py)独占串口，在进程内切换遥操、预设和保持三种模式 | 切换时无需重新连接设备 |
| 数字分身反向运动时，如何保留真实读数 | [68 字节状态帧](twin/server/protocol.py)同时携带实测角和渲染目标，[调度器](twin/server/pipeline.py)只修改后者 | 对照两组数值，肩部、腕自转和夹爪仍保持同步 |
| 鞠躬时夹爪是否穿过桌面 | 用 [URDF 正运动学](twin/tools/check_motions.py)每 20 ms 采样，计算夹爪网格顶点相对模型桌面的最低高度 | [调整肩、肘关键帧](https://github.com/isochiot/Embodied-Arts/commit/b1325a39a7feebd2d93b688df922404c2b3794ac)后，最低点由 **−56.3 mm 升至 +24.0 mm** |

表中的高度来自模型采样。实机间隙还受装配、标定和舵机误差影响。

## 复现实验

在仓库根目录运行。状态流检查会自行启动本机模拟桥与后端。只有最后两项轨迹检查需要 NumPy 和已下载的模型。

```bash
python twin/server/library.py --check
python twin/tools/check_stream.py
python -m pip install numpy
python twin/tools/check_motions.py
python twin/tools/check_motions.py --compare-bow
```

[前端操作与测试](twin/README.md) · [实机桥接](robot/README.md) · [Windows 展览环境](scripts/README.md)

<a id="implementation"></a>

<details>
<summary><strong>展开技术说明，查看渲染、动作回放、遥操与视觉风格</strong></summary>

## 0 装置构成

| | 是什么 | 在哪 |
|---|---|---|
| Ⅰ 实体 | SO-ARM101，leader-follower，可遥操、可跑预设动作 | `robot/` |
| Ⅱ 数字层 | 浏览器里的 3D 分身，唯一允许偏离实机的一层 | `twin/web/` |
| Ⅲ 代码层 | 滚动展示代码片段，按当前状态高亮 | `twin/web/src/code-plates.js` |

三层里只有数字层会偏离。代码层和实体层始终绑在真实状态上，两层真，一层可以假。

## 1 整体技术

### 机械臂模型

SO-ARM101 是 TheRobotStudio 的开源桌面臂，本仓库取 `SO-ARM100` 里 `Simulation/SO101/` 那套。模型是 URDF 加 13 个 STL，17 处 visual 引用复用的就是这 13 个文件。

渲染走 three.js r186 和 urdf-loader 0.13.1。两个依赖都以本地副本放在 `twin/web/vendor/`，没走 CDN，因为演示现场在教室，网络是唯一靠不住的东西。

几处容易出错的地方：

- URDF 是 Z 向上，three.js 是 Y 向上。只转根节点，逐个网格补旋转会把模型拆散。
- 网格几何按解析后的路径缓存。urdf-loader 给每个 mesh 新建一个 STLLoader，不缓存就是每次都重取一遍。
- 包围盒只能在 `onReady` 里算。`onComplete` 只代表 XML 解析完，网格还在加载，此时包围盒是 `(0,0,0)`，相机定位全错。

关节命名和量纲照 LeRobot：六个关节、单位度，夹爪另有一套 0 到 100 的行程。

### 为什么有个 WSL

lerobot 是 Linux 生态，`SO101Follower` 走 Feetech 总线。串口点对点，一个设备同一时间只能被一个进程打开，而遥操、预设动作、推理都想读写同一条 follower。

所以 USB 设备用 `usbipd` 从 Windows 转发进 WSL，串口全归 WSL 管。Windows 那侧只跑显示，不碰硬件。

| 设备 | 用途 |
|---|---|
| `/dev/ttyACM0` | leader，遥操时人握的那条 |
| `/dev/ttyACM1` | follower，真正动的那条 |

### 桥进程

`robot/robot_bridge.py`，WSL 里常驻，独占 follower 串口：

```
get_observation()  ──50 Hz──▶ 换算成数字层六关节度  ──30 Hz──▶ 68 字节帧 ──▶ ws://localhost:8765
   串口读数                     零位 offset + 夹爪映射                  各客户端
```

三档驱动（遥操、预设、停住）在同一个进程里切。以前这三件事各起一个进程，切一次就要杀一次，臂会瞬间失力塌下去；合并之后，串口从头到尾只被打开一次。读失败时冻结在最后一帧继续推，不补零，也不退出。

### 后端与浏览器

`twin/server/main.py` 一个进程两个 listener：

| 端口 | 内容 |
|---|---|
| 8000 | 静态文件（`web/` 目录），标准库的 SimpleHTTPRequestHandler |
| 8001 | 状态帧 WS，30 Hz，68 字节定长二进制 |
| 8765 | 桥进程，另起，在 WSL 里 |

为什么是两个端口：静态文件用标准库最稳，WS 得用 `websockets` 库，标准库没有。两条路各用各的，一个进程起两个 listener 就够。

数据源可插拔（`twin/server/sources.py`）。默认 `motion-library`，拿动作库当实机替身，没有机械臂也能跑完整链路；接实机时 `--source remote` 连桥。前端一行都不用改，字节布局和语义没变。

浏览器侧：解 68 字节帧，每个关节按 `k = 1 - e^(-15·Δt)` 指数逼近目标角，再 `setJointValue()`。指数形式跟帧率无关，掉帧不会让动作变慢。

## 2 预设动作

### 动作是手编关键帧

一个动作一个 JSON，放在 `twin/server/motions/`：

```text
{
  "name": "wave",
  "title": "挥手",
  "poses": [
    { "move": 0.8, "hold": 0.1, "joints": [0, 0, 0, 0, -90, 0] },
    { "move": 0.9, "hold": 0.2, "joints": [0, -55, 35, 0, -90, 45] },
    { "move": 0.32, "hold": 0.04, "joints": [0, -55, 35, -32, -72, 45] },
    ...
  ]
}
```

`joints` 是六个关节角，单位度，顺序固定：底座回转、肩部抬落、肘部弯伸、腕部俯仰、腕部自转、夹爪。`move` 是从上一个姿态走到这个姿态用几秒，`hold` 是到位后停几秒。

校验脚本会拦两种情况：首尾姿态不一致，整段循环接不上；首帧不等于中性姿态 `[0,0,0,0,-90,0]`，动作之间接得生硬。三个动作按 `wave`、`pick_red_block`、`bow` 的顺序循环，中间停 1 秒。

### 采样

`Action.sample(τ)` 把时间轴铺成插值段和停留段交替：

```
τ ──▶ 找落在哪个 pose 的 move 段
      u = (τ − 段起点) / move
      joints = lerp(prev, pose, u²(3−2u))
```

smoothstep 两端速度为 0，每个关键帧前后都不会生出折角。挥手那几下只给 0.32 秒，换成线性插值，每一下都像被硬拽。

### 谁在播

桥自己播，后端不算每一帧再发指令给机械臂。

`robot/motions.py` 的 `Keyframes` 直接复用 `twin/server/library.py` 的 `Action` 和 `MotionLibrary`，只挪了播放时钟。复用而不是复制，是因为代码面板判断是否停在某个关键帧用的是 0.05° 容差，两份实现差一点，面板就永远显示对不上。

### 怎么落到舵机上

桥的 Reader 线程 50 Hz 转一圈，先按当前档位写，再读回来出帧：

```
Drive.tick(now)
   ├ teleop    → leader.get_action()              实机空间，直接透传
   ├ keyframes → kf.advance(dt) → sample()        数字层空间，六度
   │             → twin_to_raw6()                 减 offset，转实机空间
   └ hold      → None，这一档不写指令
          ↓
   切档后 2 秒内，与切换那一刻的实际位置做 smoothstep 混合
          ↓
   action_from_raw6() → SerialRobot.send_action() → Feetech 总线
          ↓
   立刻 get_observation() → 68 字节帧 → :8765
```

容易讲混的一点：数字层显示的角度和实机真正到达的角度是两件事。发出去的是目标，推给屏幕的是读回值。屏幕跟读回值，臂没跟上时屏幕也不会假装跟上。

### 单位换算

两个方向都要过一遍：写之前 `twin_to_raw6()` 减零位 offset，读回来 `to_twin_deg()` 加回来。夹爪单独一套，LeRobot 用 0 到 100 行程，URDF 用 −10° 到 100°，`grip_to_deg()` 线性映射。

offsets 必须实测量（`--capture-zero`），不能按公式推。腕部那一项正常是 −87° 左右，不是 0：数字层的 −90° 对应实机读数 0，差的 90° 就落在这个 offset 里。推错了整体偏几十度，动作再顺也是假的。

### 暂停与切档

暂停只冻结关键帧时钟，输出停在当前采样值并继续写。臂是停住，不是松劲。

切档有 2 秒 smoothstep 过渡。没有它，从蜷缩姿态进预设会直接甩到零位，看着像故障。

## 3 遥操

展览机在这里使用 ACM0 连接 leader，ACM1 连接 follower。每圈读 leader 的 `get_action()` 写给 follower。官方 `lerobot-teleoperate` 就是这个做法，leader 的读数本身就在实机空间，不用换算。

遥操档和其他两档共用同一条写路径，区别只在目标来源。切档不重启进程，也不断扭矩。

桥默认以 `hold` 启动，保持扭矩。`--release-torque` 只影响初始扭矩设置。具体档位和串口配置见[实机说明](robot/README.md)。

### 镜像交互

只在遥操档发生。

- 第 N 次进遥操档，奇数次同步，偶数次反向
- 反向的是三个关节：底座回转、肘、腕俯仰。规则是 `target = 2×零位 − 实机角`，夹爪不参与
- 过渡 1 秒 smoothstep

改的只是状态帧里的 `target`。`actual` 永远是实机读数值，所以屏幕上的臂和实物对不上，读数本身却是真的。偏差是可解释的，不是信号坏了。

## 4 艺术风格

数字层的视觉基准是拿网格线把模型量出来：表面一层很淡的受光面，网格按三个轴向做三平面投影，轮廓再勾一道 rim。远看是灰的、有体积，近看能看出每一块是由坐标量出来的。

不用 UV 是实际原因：STL 没有 UV，逐个零件展 UV 又慢、接缝也对不齐。用局部坐标直接切三个方向，接缝天然落在零件边界上，读起来像制图。

```glsl
vec3 weights = pow(abs(normalize(vLocalNormal)), vec3(7.0));
vec3 p = vLocal / spacing;
float grid = dot(weights, vec3(crossed(p.yz), crossed(p.xz), crossed(p.xy)));
```

法线决定哪两个轴可见，背对镜头的平面不投影。`pow(..., 7.0)` 让过渡集中在 45° 附近：正对一个面时几乎只有那一个面的网格，转到棱角时两个面交叉。

风格由两个正交的维度组合出来：

| 维度 | 取值 | 效果 |
|---|---|---|
| 机身质感 `body` | `grid` / `solid` | 三平面网格；或磨砂黑主体加近白夹爪、深色舵机，改版前那套 |
| 填充度 `fill` | 0–100 | 100 是实心受光面；0 只剩线，着色器切到 ghost 分支，背面线压到 0.14 保持前后可读 |

在此之上是场景参数：网格疏密 3 到 20 mm、线宽 40% 到 170%、受光强度、光向、机位方位与俯仰、缩放、代码滚动速度。

六个预设：

| 预设 | 机身 | 什么时候用 |
|---|---|---|
| 展览 · 深灰网格 | grid, fill 82 | 默认。两块屏同一个深灰底，红色强调关闭 |
| 经典 · 白纸黑臂 | solid, fill 82 | 改版前那套。现场灯光乱时，纯色比网格更容易判断姿态 |
| 双白 · 纸 | grid, fill 88 | 两块屏都浅色，房间也要调亮 |
| 线框 · 透明 | grid, fill 0 | 只有线，没有面 |
| 蓝网格 · 深 | grid, fill 84 | 冷色压得住现场的暖光 |
| 单色 + 红 | grid, accent red | 只把红点留在代码行的细线上，其余全灰 |

颜色只写在 CSS 一处，3D 用 `getComputedStyle` 读，所以不会出现面板改了 3D 没改这种半生效状态。参数都在操作台上，改完通过后端 WS 推给两块观众屏。它们各自是独立的 Chrome profile，`localStorage` 和 `BroadcastChannel` 在它们之间不互通。

</details>

## 目录

| 目录 | 内容 |
|---|---|
| `robot/` | 桥进程：独占串口、三种驱动档、预设动作播放器 |
| `twin/server/` | 后端：`protocol.py` 帧契约、`pipeline.py` 时钟与偏离调度、`sources.py` 数据源 |
| `twin/web/src/` | 前端零构建：`robot.js` 加载与材质、`main.js` 渲染循环、`block.js` 抓取、`console.js` 代码层 |
| `twin/tools/` | `fetch_assets.py` 取资产、`selftest.mjs` 自检 |
| `scripts/` | 启停脚本 |
| `preparation/` | 课程文档：提案、技术方案、时间线 |

## 开源来源

| 用途 | 来源 | 许可 |
|---|---|---|
| 3D 渲染 | [three.js](https://github.com/mrdoob/three.js) r186 | MIT |
| URDF 解析 | [urdf-loader](https://github.com/gkjohnson/urdf-loader) 0.13.1 | Apache-2.0 |
| 机器人模型 | [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)，`Simulation/SO101/` | 以上游为准 |
| 关节命名与量纲 | [LeRobot](https://github.com/huggingface/lerobot) | Apache-2.0 |

课程演示用，不是生产件。
