# FZMotion


动捕设备输出的骨骼数据先被换算成 G1 的 29 个关节角与根位姿，组装成 33 维观测向量写进 Redis，同时在 MuJoCo 里驱动一具 G1 数字人做实时预览；下游的 RL 策略服务从 Redis 取目标，在仿真里出动作，或直接驱动真机。

```
LuMo 光学动捕（Marker / 骨骼六自由度）
        │  ZeroMQ tcp://<ip>:6868 · Protobuf
        ▼
  LuMoSDKClient.ReceiveData()
        │
  根位姿 + 29 关节角  ──  JOINT_MAP 名称映射
        │
  build_mimic_obs_33()  →  33 维观测
        │
        ├──▶ Redis  action_mimic_g1 / action_hand_g1
        └──▶ MuJoCo Viewer（相机跟随骨盆，实时预览）

Redis ──▶ deploy_real/server_low_level_g1_sim.py（TWIST 策略）──▶ MuJoCo 仿真
Redis ──▶ deploy_real/server_low_level_g1_real.py（DDS）──────▶ G1 真机
```

## 一、仓库内容

### 核心脚本（根目录）

| 文件 | 体积 | 职责 |
|---|---|---|
| `LUMO.py` | 21 KB | **唯一入口**。连动捕 → 解析骨骼 → 关节映射 → 33 维观测 → 写 Redis + MuJoCo 预览 |
| `LuMoSDKClient.py` | 0.7 KB | ZeroMQ SUB 封装：`Init()` / `Connnect(ip)` / `ReceiveData(flag)` / `Close()`，订阅 `:6868`，`CONFLATE=1` 保证只取最新帧 |
| `LusterFrameStruct_pb2.py` | 64 KB | 帧结构 Protobuf，含 `Marker{Id,Name,X,Y,Z}`、`Speed`、`AcceleratedSpeed`、`EulerAngle` |

### 配套目录

| 路径 | 作用 |
|---|---|
| `deploy_real/server_low_level_g1_sim.py` | 读 Redis，跑 `.pt` 策略，在 MuJoCo 里出动作；回写 `state_body_g1` / `state_hand_g1`；支持 `--record_video` |
| `deploy_real/server_low_level_g1_real.py` | 同样的策略循环，输出到真机（`robot_control` + DDS） |
| `deploy_real/server_high_level_motion_lib.py` | 用 `.pkl` MotionLib 驱动，**缺 `isaacgym` 与 `pose` 包，当前不可运行** |
| `deploy_real/server_motion_optitrack_v2 (legacy).py` | OptiTrack 旧链路，**缺 `robot_retarget` 等四个模块，当前不可运行** |
| `robot_control/` | `g1_wrapper.py`（LowCmd/LowState + CRC）、`config.py`、`configs/g1.yaml`、`common/` |
| `data_utils/` | `params.py`（33 维观测常量、手部开合角）、`rot_utils.py`（四元数工具） |
| `assets/g1/` | G1 的 12/29 DoF MJCF、URDF、碰撞体、STL —— 主模型 |
| `assets/unitree_g1/` | 宇树官方 G1 模型（含 `LICENSE`），与 `assets/g1/` 内容重复，代码未引用 |
| `assets/twist_general_motion_tracker.pt` | TWIST 通用运动跟踪策略权重（4.2 MB） |
| `assets/TWIST.png` | 论文配图 |
| `unitree_sdk2py/` | 宇树官方 SDK 内嵌副本，`robot_control` 直接使用 |

---

## 二、环境准备

仓库当前**没有 `requirements.txt`**，直接按下面装：

```bash
git clone https://github.com/2dianban/FZMotion-copy.git
cd FZMotion-copy

# 基础（只跑预览）
pip install "mujoco>=3.0" "scipy>=1.10" "numpy>=1.24" redis pyzmq protobuf

# 跑策略（仿真 / 真机）
pip install torch tqdm rich

# 真机通信（unitree_sdk2py 已内嵌）
pip install cyclonedds
```

`LUMO.py` 第 3 行强制 `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python`，用来规避 protobuf C 扩展的版本冲突，**不要删这行**。

---

## 三、运行

### 3.1 只看动捕（MuJoCo 实时预览）

```bash
python LUMO.py --lumo-ip 192.168.1.105
```

| 参数 | 默认值 | 说明 |
|---|---|---|
| `--lumo-ip` | `192.168.1.105` | 动捕主机 IP，SDK 连 `tcp://<ip>:6868` |
| `--xml-file` | `assets/g1/g1_sim2sim_with_wrist_roll.xml` | 带腕滚转的 29 DoF 模型 |
| `--redis-host` / `--redis-port` | `localhost` / `6379` | 观测量写往这里 |

这一步不加载策略，纯粹验证坐标系、关节方向和根位姿是否对得上，是排查问题的第一站。窗口里相机默认跟随骨盆。

### 3.2 叠加 TWIST 策略（仿真）

三个终端依次启动：

```bash
# 终端 1：Redis
redis-server --daemonize yes

# 终端 2：策略服务，读 Redis 出关节指令
python deploy_real/server_low_level_g1_sim.py \
       --policy_path assets/twist_general_motion_tracker.pt

# 终端 3：动捕采集端
python LUMO.py --lumo-ip 192.168.1.105
```

`server_low_level_g1_sim.py` 另有 `--xml_file`（默认同上模型）与 `--record_video`。

### 3.3 上真机

```bash
python deploy_real/server_low_level_g1_real.py \
       --policy_path assets/twist_general_motion_tracker.pt \
       --config_path robot_control/configs/g1.yaml \
       --net eno1
```

| 参数 | 说明 |
|---|---|
| `--net` | **必填真实网卡名**（连 G1 的那张网，Linux 下常见 `eno1` / `enp2s0`） |
| `--device` | 默认 `cuda` |
| `--config_path` | 默认 `robot_control/configs/g1.yaml` |

`g1.yaml` 里 `num_actions: 23`（12 腿 + 11 腰臂），其中的刚度、阻尼和默认角直接决定上电姿态，改动前务必先在仿真里验证。

---

## 四、Redis 接口

采集端与策略端只通过 Redis 通信，因此可以分别起停、分别部署在两台机器上：

| Key | 写入方 | 读取方 | 内容 |
|---|---|---|---|
| `action_mimic_g1` | `LUMO.py` | 策略服务 | 33 维观测 `[root_z, roll, pitch, yaw, vel×3, ang_vel_z, dof_pos×25]` |
| `action_hand_g1` | `LUMO.py` | 策略服务 | 手部动作，当前固定写 `[0]×6`，即不驱动手指 |
| `state_body_g1` | 策略服务 | 采集端 / 外部 | 本体反馈观测 |
| `state_hand_g1` | 策略服务 | 采集端 / 外部 | 手部状态（14 维，当前填 0） |

---

- LuMo SDK：由动捕设备厂商提供
- Unitree G1 开发者支持：https://support.unitree.com/home/en/G1_developer
- Unitree MuJoCo 模型：https://github.com/unitreerobotics/unitree_mujoco
- TWIST 策略与人形运动跟踪：https://github.com/YanjieZe/awesome-humanoid-robot-learning
- IsaacGym 训练侧：https://github.com/Koh-WH/g1_isaacgym
