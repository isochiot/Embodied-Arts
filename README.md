# One Arm, Three Bodies

**English** · [中文](README.zh-CN.md) · [Run without hardware](#demo) · [How it works](#implementation)

Move a desktop robot arm and its digital twin follows. On the next turn, the twin mirrors three joints while the physical arm keeps following the operator. A second screen shows the joint readings and highlights the code behind the motion. Which screen would you trust?

An interactive installation for AIE3001, Artificial Intelligence and Human-Computer Interaction, at The Chinese University of Hong Kong, Shenzhen.

![Browser preview showing the SO-101 twin lifting a red block beside joint readings and highlighted code](twin/live.png)

*The browser preview combines the two exhibition screens. The red block is virtual.*

<a id="demo"></a>

## Run without hardware

Use Python 3.12+ in a virtual environment and a WebGL-capable browser. From the repository root, install the backend dependency and fetch the model and JavaScript assets once.

```bash
python -m pip install -r twin/requirements.txt
python twin/tools/fetch_assets.py
python twin/server/main.py --no-record
```

Open <http://127.0.0.1:8000/> to watch a wave, a virtual pick-up and a bow. Drag to rotate the camera. Open the joint controls to pose the arm manually. This local loop works offline after setup.

**Try the mirror interaction.** Stop the loop and run these commands in separate terminals. The first simulates the hardware bridge and the second serves the browser.

```bash
python robot/robot_bridge.py --fake --host 127.0.0.1 --drive hold
```

```bash
python twin/server/main.py --source remote --remote-url ws://127.0.0.1:8765 --no-record
```

Reload the page. Press `1` for teleoperation, `3` to hold, then `1` again. After the one-second transition, compare the target and input columns (`目标 / 输入`). The base, elbow and wrist pitch now have opposite signs.

## Three engineering decisions

| Problem | Implementation | What to check |
|---|---|---|
| Several modes need the same serial port. | [One bridge](robot/robot_bridge.py) owns the port and switches between teleoperation, keyframes and hold. | Changing modes preserves the connection. |
| The twin can move differently from the physical arm. | A [68-byte frame](twin/server/protocol.py) carries both `actual` and `target`. The [scheduler](twin/server/pipeline.py) mirrors only the display target. | Shoulder lift, wrist roll and gripper still follow the input. |
| A bow looked plausible but crossed the tabletop. | [Forward kinematics](twin/tools/check_motions.py) checks gripper mesh vertices against the model table every 20 ms. | [Revising the shoulder and elbow keyframe](https://github.com/isochiot/Embodied-Arts/commit/b1325a39a7feebd2d93b688df922404c2b3794ac) changed the sampled minimum from **−56.3 mm to +24.0 mm**. |

These clearances refer to the model. They do not measure the physical setup.

## Reproduce the checks

Run the following from the repository root. The stream test starts its own simulated bridge and backend. Only the last two checks require NumPy and the downloaded model.

```bash
python twin/server/library.py --check
python twin/tools/check_stream.py
python -m pip install numpy
python twin/tools/check_motions.py
python twin/tools/check_motions.py --compare-bow
```

[Browser controls and tests](twin/README.md) · [Hardware bridge](robot/README.md) · [Windows exhibition setup](scripts/README.md)

<a id="implementation"></a>

<details>
<summary><strong>Technical notes on rendering, motion playback, teleoperation and visual styles</strong></summary>

## 0 The installation

| | What | Where |
|---|---|---|
| Ⅰ Physical | SO-ARM101, leader–follower, teleoperable, plays preset motions | `robot/` |
| Ⅱ Digital | The 3D double in the browser, the only layer allowed to diverge | `twin/web/` |
| Ⅲ Code | Curated code excerpts highlighted by live state | `twin/web/src/code-plates.js` |

Only the digital layer diverges. The code panel and the physical arm stay bound to real state: two true, one allowed to lie.

## 1 Technology

### The arm model

SO-ARM101 is TheRobotStudio's open desktop arm. This repo takes the `Simulation/SO101/` set from `SO-ARM100`. The model is a URDF plus 13 STL files, with 17 visual references reusing those 13.

Rendering is three.js r186 with urdf-loader 0.13.1. Both are vendored locally under `twin/web/vendor/` instead of loaded from a CDN, because the venue is a classroom and the network is the one thing you cannot rely on.

A few places that go wrong easily:

- URDF is Z-up, three.js is Y-up. Rotate the root only; patching rotation per mesh tears the model apart.
- Mesh geometry is cached by resolved path. urdf-loader creates a fresh STLLoader per mesh, so without a cache every reference refetches.
- The bounding box can only be computed in `onReady`. `onComplete` means the XML is parsed while meshes are still loading, so the box reads `(0,0,0)` and the camera lands nowhere.

Joint naming and units follow LeRobot: six joints, degrees, and a separate 0–100 range for the gripper.

### Why there is a WSL

lerobot is a Linux stack and `SO101Follower` talks over a Feetech bus. Serial ports are point-to-point, so one device is open to one process at a time, while teleoperation, preset playback and inference all want to read and write the same follower.

USB devices are therefore forwarded from Windows into WSL with `usbipd`, and the serial ports live entirely on the WSL side. Windows only renders; it never touches hardware.

| Device | Role |
|---|---|
| `/dev/ttyACM0` | leader, the one a human holds |
| `/dev/ttyACM1` | follower, the one that moves |

### The bridge process

`robot/robot_bridge.py`, resident in WSL, owning the follower port:

```
get_observation()  ──50 Hz──▶ six joint angles in digital space  ──30 Hz──▶ 68-byte frame ──▶ ws://localhost:8765
   serial reads                 zero offsets + gripper mapping                     clients
```

Three drive modes (teleop, preset, hold) switch inside one process. These used to be three separate processes; every switch meant killing one, and a killed process drops torque, so the arm collapses. Merged, the port is opened exactly once. On a read failure the bridge freezes on the last frame and keeps pushing. It never substitutes zeros and never exits.

### Backend and browser

`twin/server/main.py` runs two listeners in one process:

| Port | Content |
|---|---|
| 8000 | Static files (`web/`), stdlib `SimpleHTTPRequestHandler` |
| 8001 | State frames over WS, 30 Hz, 68-byte fixed-length binary |
| 8765 | The bridge, separate, in WSL |

Why two ports: stdlib is the most reliable option for static files, and WS needs the `websockets` library because stdlib has none. Each path uses its own tool, and one process hosts both.

The data source is pluggable (`twin/server/sources.py`). `motion-library` is the default: the keyframe library stands in for the arm, so the whole chain runs without hardware. To read the bridge, pass `--source remote`. The frontend changes nothing either way, since the byte layout and its semantics stay put.

In the browser: decode 68 bytes, move each joint toward its target by `k = 1 - e^(-15·Δt)`, then `setJointValue()`. The exponential form is frame-rate independent, so a dropped frame never slows the motion.

## 2 Preset motions

### Hand-authored keyframes

One JSON per action, in `twin/server/motions/`:

```text
{
  "name": "wave",
  "title": "Wave",
  "poses": [
    { "move": 0.8, "hold": 0.1, "joints": [0, 0, 0, 0, -90, 0] },
    { "move": 0.9, "hold": 0.2, "joints": [0, -55, 35, 0, -90, 45] },
    { "move": 0.32, "hold": 0.04, "joints": [0, -55, 35, -32, -72, 45] },
    ...
  ]
}
```

`joints` holds six angles in degrees, always in this order: base pan, shoulder lift, elbow flex, wrist flex, wrist roll, gripper. `move` is the seconds spent travelling from the previous pose to this one; `hold` is the seconds spent resting there.

The validator rejects two things: first and last pose disagreeing, which leaves the cycle open, and a first pose that is not the neutral pose `[0,0,0,0,-90,0]`, which makes transitions between actions jerky. The three actions loop as `wave`, `pick_red_block`, `bow`, with a one-second gap.

### Sampling

`Action.sample(τ)` lays the timeline out as alternating interpolate and hold segments:

```
τ ──▶ find the pose whose move segment contains it
      u = (τ − segment start) / move
      joints = lerp(prev, pose, u²(3−2u))
```

`smoothstep` has zero velocity at both ends, so no keyframe produces a corner. The swings in the wave get 0.32 s each; with linear interpolation every one of them looks yanked.

### Who plays it

The bridge plays it itself. The backend does not compute frames and stream commands to the arm.

`robot/motions.py` reuses `Action` and `MotionLibrary` from `twin/server/library.py`, only relocating the playhead. Reuse rather than copy, because the code panel checks "resting on keyframe N" with a 0.05° tolerance, and two implementations that differ even slightly leave the panel permanently out of sync.

### How it reaches the servos

The bridge's reader thread runs at 50 Hz: write according to the current mode first, then read back to produce a frame.

```
Drive.tick(now)
   ├ teleop    → leader.get_action()              already hardware space, passed through
   ├ keyframes → kf.advance(dt) → sample()        digital space, six degrees
   │             → twin_to_raw6()                 subtract offsets, to hardware space
   └ hold      → None, this mode writes nothing
          ↓
   for 2 s after a mode change, smoothstep-blend from the position at the switch
          ↓
   action_from_raw6() → SerialRobot.send_action() → Feetech bus
          ↓
   get_observation() → 68-byte frame → :8765
```

Easy to muddle when presenting: the angle the digital layer displays and the angle the arm actually reaches are two different things. What goes out is a target; what goes to the screen is a read-back. The screen follows the read-back, so when the arm falls behind the screen does not pretend otherwise.

### Unit conversion

Both directions go through it: `twin_to_raw6()` subtracts zero offsets before writing, `to_twin_deg()` adds them back on read. The gripper has its own mapping, since LeRobot uses a 0–100 range and the URDF uses −10° to 100°, with `grip_to_deg()` interpolating between them.

Offsets must be measured (`--capture-zero`), never derived. The wrist entry comes out around −87°, not 0: digital −90° corresponds to a hardware reading of 0, and the 90° difference belongs in that offset. Derive it wrong and the whole figure sits tens of degrees off. Smooth motion, still a lie.

### Pause and mode changes

Pause only freezes the keyframe clock. Output holds at the current sample and keeps being written, so the arm stops moving without going limp.

Mode changes blend over 2 seconds with smoothstep. Without it, switching from a curled pose into a preset snaps straight to neutral, which reads as failure.

## 3 Teleoperation

The exhibition setup used ACM0 for the leader and ACM1 for the follower. Each cycle it reads `leader.get_action()` and writes it to the follower. That is what the official `lerobot-teleoperate` does: leader readings are already in hardware space and need no conversion.

Teleop shares the same write path as the other two modes; only the target source differs. Switching never restarts the process or drops torque.

The bridge starts in `hold` with torque enabled. The `--release-torque` flag changes the initial torque setting. See the [bridge notes](robot/README.md) for device configuration.

### Mirroring, briefly

It happens only in teleop mode.

- On the n-th entry into teleop, odd entries sync and even entries mirror
- Three joints mirror: base pan, elbow, wrist pitch. The rule is `target = 2 × neutral − hardware angle`, and the gripper never participates
- The change blends over 1 second with smoothstep

Only `target` in the frame is altered. `actual` is always the hardware reading, so the on-screen arm disagrees with the object in front of you while the numbers stay true. The divergence is explained, not a broken signal.

## 4 Visual styles

The visual premise is measuring the model with grid lines: a faint lit surface, a grid projected triplanar along three axes, and a rim term along the silhouette. Grey and volumetric at a distance, and up close you can see each part comes out of coordinates.

No UVs, for a practical reason. STL has none, and unwrapping each part is slow with seams that never line up. Slicing the grid along three local axes puts seams exactly on part boundaries, which ends up looking like technical drawing.

```glsl
vec3 weights = pow(abs(normalize(vLocalNormal)), vec3(7.0));
vec3 p = vLocal / spacing;
float grid = dot(weights, vec3(crossed(p.yz), crossed(p.xz), crossed(p.xy)));
```

The normal decides which two axes are visible; planes facing away from the camera do not project. `pow(..., 7.0)` concentrates the blend near 45°, so a face-on view shows mostly one plane's grid and an edge-on view shows two crossing.

Styles come from two orthogonal dimensions:

| Dimension | Values | Effect |
|---|---|---|
| Body `body` | `grid` / `solid` | Triplanar grid; or matte black body with near-white jaws and dark servos, the pre-revision look |
| Fill `fill` | 0–100 | 100 is a solid lit surface. 0 leaves lines only, switching the shader to its ghost branch with back faces at 0.14 so front and back stay readable |

Scene parameters sit on top: grid spacing 3 to 20 mm, line width 40% to 170%, lighting strength, light direction, camera azimuth and elevation, zoom, and code scroll speed.

Six presets:

| Preset | Body | When to use |
|---|---|---|
| Exhibition · charcoal grid | grid, fill 82 | Default. Both screens on the same charcoal ground, red accent off |
| Classic · paper and black | solid, fill 82 | The pre-revision look. Under messy venue lighting, solid reads pose faster than grid |
| Paper · both white | grid, fill 88 | Both screens light, and the room has to be brightened too |
| Wireframe · transparent | grid, fill 0 | Lines only, no surfaces |
| Blue grid · dark | grid, fill 84 | Cool cast that holds up against warm venue light |
| Mono + red | grid, accent red | Red kept only on code rule lines, everything else grey |

Colours are written in CSS once and read back by the 3D layer through `getComputedStyle`, so there is no half-applied state where the panel changed and the model did not. Every parameter lives on the operator console and is pushed to both audience screens over the backend WS. Each screen is a separate Chrome profile, and `localStorage` and `BroadcastChannel` do not cross between them.

</details>

## Layout

| Path | Contents |
|---|---|
| `robot/` | Bridge: owns the serial port, three drive modes, keyframe player |
| `twin/server/` | Backend: `protocol.py` frame contract, `pipeline.py` clock and divergence scheduling, `sources.py` data sources |
| `twin/web/src/` | Build-free frontend: `robot.js` loading and materials, `main.js` render loop, `block.js` grasping, `console.js` code panel |
| `twin/tools/` | `fetch_assets.py` asset fetch, `selftest.mjs` self-test |
| `scripts/` | Start/stop scripts |
| `preparation/` | Course documents: proposal, tech plan, timeline |

## Upstream

| Use | Source | Licence |
|---|---|---|
| 3D rendering | [three.js](https://github.com/mrdoob/three.js) r186 | MIT |
| URDF parsing | [urdf-loader](https://github.com/gkjohnson/urdf-loader) 0.13.1 | Apache-2.0 |
| Robot model | [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), `Simulation/SO101/` | per upstream |
| Joint naming and units | [LeRobot](https://github.com/huggingface/lerobot) | Apache-2.0 |

Course demo, not production.
