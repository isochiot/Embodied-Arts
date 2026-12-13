# 数字层 · Digital Layer

课程项目「一臂三身」里屏幕那一侧。装置由三层组成：真实机械臂（SO-ARM101）、屏幕左半的数字层（3D 数字孪生）、屏幕右半的代码面板。

本目录是数字层：一个 Python 后端按 30 Hz 广播六个关节角，一个零构建的浏览器前端把它渲染成随动的机械臂，并把这条数据通路本身显示在屏幕右半。硬件侧在 `../robot/`，一个常驻进程独占串口，三种驱动档（遥操、预设动作、停住）在它里面切。

演示时两块外接屏各开一个窗口：`?view=twin` 只有数字层，`?view=code` 只有代码层。`?view=both`（默认）是一块屏上并排两块，本机单屏验证用这个。展览模式（`?mode=exhibition`）是启动脚本的默认：屏上只剩机械臂和一段代码，操作者入口不生成节点。要带标题条的普通观众页，URL 去掉 `mode=exhibition`，或启动脚本加 `-NoExhibition`。

一键起全套见 [`../scripts/README.md`](../scripts/README.md)。

## 快速开始

运行演示需要 **Python 3.12+**。浏览器自检与探测脚本另需 Node.js 22+。前端零构建，不需要 npm。

```bash
git clone https://github.com/isochiot/Embodied-Arts.git
cd Embodied-Arts

python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
python -m pip install -r twin/requirements.txt

python twin/tools/fetch_assets.py  # 第一次必跑：拉 three / urdf-loader / SO-101 的 URDF 与 STL
python twin/server/main.py         # 起服务
```

浏览器打开 `http://127.0.0.1:8000/`。

首次安装依赖、下载模型和渲染库需要联网。下载完成后可以离线演示。它同时做四层校验：文件存在与大小、vendor 的 import 闭包完整、URDF 能解析、URDF 引用的网格都在。缺什么直接报出来，不会等到页面白屏才发现。

<a id="mock-bridge"></a>

### 不接硬件体验镜像

先停止默认的动作库后端。在仓库根目录开两个终端，使用同一个 Python 环境。第一个终端提供模拟关节读数，第二个终端把它们转发给浏览器。

```bash
python robot/robot_bridge.py --fake --host 127.0.0.1 --drive hold
```

```bash
python twin/server/main.py --source remote --remote-url ws://127.0.0.1:8765 --no-record
```

打开 <http://127.0.0.1:8000/?view=both>。从「停住」开始按 `1` 进入跟随，按 `3` 回到停住，再按 `1`。过渡约一秒后，「目标 / 输入」栏中底座、肘部和腕俯仰的两个角度互为相反数，其余三个关节保持同步。重复点击当前档位不会增加进入次数。普通动作库模式只循环播放预设动作，无法触发这个切换。

代码面板的「目标 / 输入」两列对应同一帧的 `target` 和 `actual`。输入来自动作库、模拟桥或实机桥。手动面板显示模型当前姿态，平滑插值期间可能与目标不同。

### 常用开关

```bash
python twin/server/main.py --http-port 8080 --ws-port 8081   # 打开 http://127.0.0.1:8080/?ws=ws://127.0.0.1:8081/state
python twin/server/main.py --no-record                       # 不写 JSONL 留档
python twin/server/main.py --quiet                           # 不每 5 秒打一行进度
python twin/server/main.py --source remote --remote-url ws://localhost:8765   # 接实机（桥进程见 ../robot/README.md）
python twin/tools/serve.py                                   # 纯静态服务，页面停在零位
python twin/server/library.py --check                        # 只校验三个动作文件，不起服务
python twin/tools/check_motions.py                           # 需 NumPy，计算模型中的离地高度
```

### 页面参数

| 参数 | 作用 |
|---|---|
| `?view` | `twin` / `code` / `both`，默认 `both` |
| `?mode=exhibition` | 展览模式，不生成任何调参入口 |
| `?preset` | 六个预设名之一（见「外观与预设」），默认 `exhibition` |
| `?op=1` | 强制显示操作者入口 |
| `?panel=0` | 不要手动控制抽屉 |
| `?plate=0..4` | 钉住代码层的某一块 |
| `?diag=1` | 左下角打印实时状态 |
| `?ws=0` | 不连后端，只看静态模型 |
| `?ws=ws://...` | 换状态帧地址 |

配色与场景参数也能直接写在 URL 上（`?twin=paper&code=dark&body=solid&fill=70&spacing=8&scroll=220`），操作者入口里有同一组控件，可以命名保存、导出导入 JSON。这些只影响表现层。

操作台改完参数，两块观众屏会立刻跟着变。刷新也会保留上一次的设置。要钉死某个窗口的配色就在它的 URL 上写 `?preset=...`，那样它不再跟随操作台。

接入实机桥或模拟桥时，代码层上方的三个按钮用于切换驱动档，键盘 `1` 遥操跟随 / `2` 自动·预设 / `3` 停住 / `0` 暂停继续。三个入口发的都是同一条 WS 控制消息，后端转给 `../robot/robot_bridge.py`。

## 现在是什么样

![实况](live.png)

默认预设下的两块屏。左屏是深灰底上的网格机械臂，这一刻正夹起红方块；右屏代码层高亮停在 `await cast.broadcast(frame)`。截图是 `?view=both`，展览模式下两块屏各自全屏、标题条和边框都不画。

屏幕上并排两块，中间隔开一段，各有边框和标题条：左边是机械臂的像，右边是它的代码。

**左屏 · 数字层。** 默认预设下是深灰底上的一台机械臂，机身用三平面网格材质画出来，夹爪比主体亮一档，和桌上那台实物一致。相机自动取景，可拖拽旋转、滚轮缩放、右键平移。手臂按后端发来的 30 Hz 状态帧做指数插值跟过去（`k = 1 - e^(-15·Δt)`）。标题条上是模式读数（跟随 / 反向 / 无关运动），偏离发生时这块屏四周起一道 3px 的红。

右下角有个**关节角**菜单，点一下展开：六个关节的当前角度、行程尺、滑块都在里面。滑块拨了就是接管，和代码层那个抽屉是同一个组件、同一份数值。

那个红色方块平时不存在。只有当前在演夹取动作、夹爪合拢到能罩住它、咬合点也确实落在那个位置时，才以淡入的方式出现在夹爪里；松口后停在放下的地方淡出，淡干净了才回原位待命。抓到 29 mm 就抓、张到 33 mm 才松，中间那段维持原状，免得夹爪角在边界上抖的时候方块跟着闪。

**右屏 · 代码层。** 黑底上的彩色代码，配色按 VS Code Dark+ 来：关键字蓝、控制流紫、函数黄、字符串橙、数字绿。五块内容（通路 / 动作 / 渲染 / 调度 / 协议）每 11 秒换一次，换的时候旧内容往上抽走淡出、新内容从下面浮上来；内容超出时上下边缘渐隐进黑里，当前行跟着高亮往下滚。点标题能把它钉住。高亮由真实状态决定（暂停、模式、目标与实际的差、视图状态），不是定时器在跑。

**驱动档**在右屏最上面：`遥操跟随`（人握着 leader，follower 跟着，屏幕跟着 follower）、`自动 · 预设`（桥按 `server/motions/*.json` 回放）、`停住`（不写指令，舵机自己保持）。换档有 2 秒平滑过渡，不会瞬间甩过去，也不会掉扭矩。

**三个动作循环。** 机械臂自己循环做三个动作：挥手、夹红色方块、鞠躬，动作之间停 1 秒。动作是手编关键帧（`server/motions/*.json`），改完重启后端即可。

**关节角菜单。** 两块屏上各有一个入口：左屏右下角那个胶囊，和代码层最下面的抽屉。展开后是六个关节滑块，拖动能直接摆姿态。拖动即接管，状态帧不再写关节值，按「回到跟随」退出。抽屉里还有三个按钮：暂停（冻结后端的播放时钟，不是断开连接）、记录姿态（把当前六关节角追加到 `server/motions/_draft.json`）、回零位。暂停和接管是两件正交的事：前者管后端播不播，后者管本地谁写关节值。

## 外观与预设

机身有两个正交的维度。质感 `body` 取 `grid` 时用三平面网格材质，取 `solid` 时退回纯色三件套（磨砂黑主体、近白夹爪、深色舵机）。填充度 `fill` 从 0 到 100，100 是实心受光面，0 只剩网格线（着色器切到 ghost 分支，背面线压到 0.14 保持前后可读）。在此之上是网格疏密、线宽、受光强度、光向、机位方位与俯仰、缩放、代码滚动速度。

| 预设 | 机身 | 场合 |
|---|---|---|
| `exhibition` | grid, fill 82 | 默认。两块屏同一个深灰底，红强调关闭 |
| `classic` | solid, fill 82 | 改版前那套白纸黑臂。现场灯光乱时纯色更好读姿态 |
| `paper` | grid, fill 88 | 两块屏都浅色，房间也要调亮 |
| `wire` | grid, fill 0 | 只有线，没有面 |
| `blue` | grid, fill 84 | 冷色，压得住现场暖光 |
| `mono` | grid, 红强调 | 只把红点留在代码当前行的细线和行号上 |

颜色只写在 `web/styles.css` 一处，3D 用 `getComputedStyle` 读，所以不会出现面板改了而 3D 没改这种半生效状态。参数在操作台上改完走两条通道：后端 WS 负责跨浏览器 profile（两块观众屏是两个独立的 `chrome.exe`，各用各的 `--user-data-dir`，`localStorage` 与 `BroadcastChannel` 在它们之间不互通），`BroadcastChannel` 负责同一 profile 里的多个 tab。

改版前那套是 `classic`：白纸底、纯色机身、夹爪比主体亮一档。

![classic 预设](live-classic.png)

## 自检

在仓库根目录运行。前三项不需要模型。`check_stream.py` 自动启动模拟桥和后端，检查三个客户端之间的外观同步、镜像和恢复跟随。后两项检查需要已下载的资产，轨迹计算另需 NumPy。

```bash
python twin/server/library.py --check
python robot/selftest.py
python twin/tools/check_stream.py
python twin/tools/fetch_assets.py --check
python -m pip install numpy
python twin/tools/check_motions.py --dt 0.02
```

### 轨迹检查

脚本用 URDF 求正运动学，按播放程序的插值曲线每 20 ms 采样一次。以全零姿态的模型最低点为桌面，逐帧计算夹爪网格顶点的最低高度。整机最低高度包含固定底座，比较动作要看「夹爪最低」这一列。

| 动作 | 夹爪最低点 | 观察 |
|---|---:|---|
| 鞠躬，修改前 | −56.3 mm | 肩部抬落 20°、肘部弯伸 45° |
| 鞠躬，修改后 | +24.0 mm | 肩部抬落 12°、肘部弯伸 30° |
| 夹取红方块 | +9.0 mm | 原先旋转包围盒的估计出现误报 |
| 挥手 | +199.2 mm | 夹爪全程高于模型桌面 |

[关键帧修改记录](https://github.com/isochiot/Embodied-Arts/commit/b1325a39a7feebd2d93b688df922404c2b3794ac)保留了原始动作。运行 `python twin/tools/check_motions.py --compare-bow` 可以用同一模型复算两版。计算忽略了装配公差和舵机误差，结果仅代表模型在采样时刻的几何间隙。

### 浏览器自检

先启动默认后端或上文的模拟桥与后端，再在另一个终端运行以下命令。需要 Node.js 22+ 和 Chrome 或 Edge，可用环境变量 `CHROME_PATH` 指定浏览器。测试会发送控制消息，请只连接测试环境。

```bash
node twin/tools/selftest.mjs
```

脚本检查模型、状态流、关节单位、运动、暂停、手动接管、渲染和虚拟抓取。接入模拟桥时还会验证镜像切换。各模式跳过的项目会打印在终端中。

## 开源来源

本项目的形态不是从零设计的，几个关键结构来自上游：

| 用途 | 来源 | 说明 |
|---|---|---|
| 3D 渲染 | [three.js](https://github.com/mrdoob/three.js) `r186` | MIT |
| URDF 解析 | [urdf-loader](https://github.com/gkjohnson/urdf-loader) `0.13.1` | Apache-2.0 |
| 机器人模型 | [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) 的 `Simulation/SO101/` | URDF 与 STL，许可以上游为准 |
| 关节命名与量纲 | [LeRobot](https://github.com/huggingface/lerobot) | 六个关节名与 `use_degrees=True` 的顺序照它来 |

两个前端依赖故意不用 CDN，以本地文件形式放在 `web/vendor/`。演示现场在教室，网络不可靠，这是整个项目唯一对外网有依赖的地方，用本地副本把它摘掉。版本与文件清单见 [`web/vendor/SOURCES.md`](web/vendor/SOURCES.md)。

## 目录

```
requirements.txt      Python 侧依赖（只有 websockets）
server/               后端
  main.py             入口：装配各环、起两个 listener、按 30Hz 推进
  config.py           可调参数集中一处（端口、频率、动作顺序、偏离规则）
  protocol.py         状态帧打包/解包。与 web/src/frame.js 是一对，改一边必须改另一边
  library.py          动作库：加载、按时间采样、--check 校验
  sources.py          数据源。MotionLibrarySource（默认）/ RemoteStateSource（连 WSL 里桥进程读实机）
  pipeline.py         播放时钟、零位标定、模式调度
  broadcast.py        状态帧广播、上行控制、JSONL 留档
  static.py           静态文件服务，tools/serve.py 与它共用这一份
  motions/            三个动作的关键帧 JSON，_draft.json 是面板攒下来的草稿
web/                  静态根，后端直接 serve 这个目录
  index.html          importmap + 页面骨架
  styles.css          全部颜色与版式。3D 的三色也从这里读
  src/                前端代码，零构建
    main.js           入口：视图、外观、渲染循环、连接、键盘
    robot.js          URDF 加载、网格材质、自动取景
    stage.js          场景、相机、地网、红方块
    block.js          红方块的抓取状态机
    frame.js          状态帧解码，与 protocol.py 一对
    net.js            WS 连接、重连退避、丢旧帧、seq 缺号统计
    view-state.js     FOLLOW / OVERRIDE / FROZEN 三态裁决
    console.js        右屏：驱动档、关节尺、代码轮转、事件流
    code-plates.js    右屏显示的那五块代码
    joint-panel.js    关节角面板，两块屏共用
    operator.js       操作者入口：外观与版式控件
    appearance.js     外观配置、六个预设、跨窗口同步
    controls.js       轨道相机
    debug.js          window.__TWIN__ 调试钩子
  vendor/             第三方依赖本地副本（脚本下载，不入库）
  models/so101/       官方 URDF 与 13 个 STL（同上）
tools/
  cdp.mjs             无头 Chrome + CDP 的共用部分
  fetch_assets.py     下载 + 校验资产
  serve.py            纯前端开发用的静态服务器
  selftest.mjs        端到端自检
  probe.mjs           对着活页面跑一段 JS，量数据用
  check_motions.py    按 URDF 算动作路径离地高度
run/                  JSONL 留档。每次启动清到最近 5 个，连同本次的最多 6 个；--no-record 可关
```
