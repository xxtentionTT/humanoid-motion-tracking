# Humanoid Motion Tracking on a Single GPU: BeyondMimic → Sim2Sim → ROS 2 → SuperMimic

在一台 RTX 4090 (48 GB) + Ubuntu 22.04 的工作站上，用宇树 G1 人形机器人，从零走完"动作数据 → 策略训练 → C++ 部署 → ROS 2 可视化"的完整链路，并对比两类训练方法：**无模型 PPO（BeyondMimic）**与**基于可微世界模型的 SuperMimic/BlinkMimic**，最后用消融实验分析 BlinkMimic 每项改进的贡献。

<p align="center">
  <img src="gifs/hero_super_vs_blink.gif" width="800"><br>
  <em>同样训练 11 分钟：左为 SuperMimic 基线，右为 BlinkMimic（实体 = 机器人，半透明蓝色 = 参考动作）</em>
</p>

<table>
  <tr>
    <td align="center"><img src="gifs/move_fallAndGetUp.gif" width="250"><br>倒地后爬起</td>
    <td align="center"><img src="gifs/move_jump.gif" width="250"><br>跳跃</td>
    <td align="center"><img src="gifs/move_sprint.gif" width="250"><br>冲刺</td>
  </tr>
  <tr>
    <td align="center"><img src="gifs/move_fight.gif" width="250"><br>格斗与运动</td>
    <td align="center"><img src="gifs/move_dance2.gif" width="250"><br>舞蹈</td>
    <td align="center"><img src="gifs/move_dance1.gif" width="250"><br>舞蹈（BeyondMimic 用 PPO 练过的同一段）</td>
  </tr>
</table>
<p align="center"><em>一个策略同时学会 40 段 LAFAN1 动作（BlinkMimic，RTX 4090 训练约 11 分钟）</em></p>

## 亮点

- **完整部署链路**：mjlab 训练 → ONNX 导出 → 宇树官方 C++ 控制器 `g1_ctrl`（状态机 + 手柄）⇄ DDS ⇄ `unitree_mujoco`（sim2sim）。同一程序把网卡从 `lo` 换成机器人网口即可控制真机。
- **ROS 2 零转发接入**：RMW 切到 CycloneDDS + 宇树消息定义后，ROS 2 直接订阅机器人 DDS 话题；自写节点把 `/lowstate` 转成 `JointState` + TF，在 RViz 中与仿真同步显示。
- **方法对比**：同一张 4090 上，BlinkMimic 达到相同跟踪水平所需墙钟时间约为 SuperMimic 基线的 **1/6**（8.4 min vs 48.1 min）。
- **消融实验**：在固定评估集上发现，训练日志与固定评估可能给出**相反结论**；Muon 优化器是唯一显著影响最终质量的组件，评估引导重置的作用是消除失败片段。

## 1. BeyondMimic（PPO）：训练一段 131 秒的舞蹈

- 代码：[unitreerobotics/unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab)（mjlab 1.6.0，MuJoCo Warp）
- 数据：LAFAN1 `dance1_subject2`，已重定向到 G1 的 29 自由度，30 fps → 插值到 50 Hz
- 任务：`Unitree-G1-Tracking-No-State-Estimation`（策略不观测基座全局位置和线速度，部署无需状态估计器）
- 训练：4096 并行环境，30001 轮，**5 小时 48 分钟，29.5 亿步**（约 14.2 万步/秒）

<table>
  <tr>
    <td align="center"><img src="gifs/ppo_reference.gif" width="250"><br>目标：参考动作（运动学回放，无物理）</td>
    <td align="center"><img src="gifs/ppo_train_early.gif" width="250"><br>训练初期：站不稳</td>
    <td align="center"><img src="gifs/ppo_train_late.gif" width="250"><br>训练后期：稳定跟随</td>
  </tr>
</table>

| 指标 | 第 458 轮 | 第 30000 轮 |
|---|---|---|
| 平均回合长度（50 Hz） | 45 步（0.9 s） | 486 步（9.7 s） |
| 全身部位平均位置误差 | 23.2 cm | **4.9 cm** |
| 手脚偏离导致的终止 | 79.3 | 0.33 |

> 躯干全局位置误差从 0.52 m 增大到 0.82 m：策略观测不到全局位置，回合变长后水平漂移累积，但并未导致摔倒（anchor_pos 终止为 0）。

## 2. Sim2Sim：用真机控制程序驱动仿真器

```
手柄 → unitree_mujoco（扮演真机）⇄ DDS (unitree_sdk2 / CycloneDDS, lo) ⇄ g1_ctrl（C++ 状态机 + onnxruntime）
```

<table>
  <tr>
    <td align="center"><img src="gifs/sim2sim_iter4000.gif" width="380"><br>训练 4000 轮的策略：能跳但不稳</td>
    <td align="center"><img src="gifs/sim2sim_final.gif" width="380"><br>训练 30000 轮的策略：又准又稳</td>
  </tr>
</table>

- 观测 154 维（参考关节角/速度 58、参考躯干朝向 6、角速度 3、关节位置 29、关节速度 29、上一步动作 29），输出 29 维；核对了 ONNX 元数据与 `deploy.yaml` 中的 kp/kd、默认姿态、动作缩放和观测顺序。
- 状态机：Passive → FixStand（LT+↑）→ Mimic（RB+A），跳完自动回到 FixStand；倾斜过大自动进入阻尼保护。
- 踩过的坑：
  - `make install` 后未执行 `sudo ldconfig`，导致 `libddsc.so.0` 找不到；
  - 状态机启动时初始化所有启用状态，缺策略文件直接崩溃；

  - `bimap<>: invalid key`：用 `gdb` 打印调用栈，定位到 Mimic 状态的 `end_state` 默认值引用了已禁用的 Velocity 状态，在配置中设 `end_state: FixStand` 解决。
<p align="center">
  <img src="gifs/ros2_rviz_sync.gif" width="760"><br>
  <em>sim2sim的完整流程</em>
</p>

## 3. ROS 2 Humble 接入

- `ros2 topic list` 直接看到 `/lowstate`（`unitree_hg/msg/LowState`，约 900 Hz）、`/sportmodestate` 等宇树 DDS 话题。
- [`g1_ros/g1_state_bridge.py`](g1_ros/g1_state_bridge.py)：BEST_EFFORT 订阅、回调只存最新消息、50 Hz 定时器发布 `/joint_states` 与 TF（四元数 `[w,x,y,z]` → ROS `x,y,z,w`）；仿真中用 `/sportmodestate` 的位置真值，真机需另配状态估计器。
- [`g1_ros/g1_view.launch.py`](g1_ros/g1_view.launch.py)：一条命令启动 robot_state_publisher + 桥接节点 + RViz。

<p align="center">
  <img src="gifs/ros2_rviz_sync.gif" width="760"><br>
  <em>左：unitree_mujoco 仿真；右：RViz 通过 ROS 2 实时同步显示</em>
</p>

## 4. SuperMimic vs BlinkMimic（40 段 LAFAN1 动作，一个策略）

- 代码：[fuyichen0725/blinkmimic](https://github.com/fuyichen0725/blinkmimic)（社区实现；"SuperMimic 基线"是其中按论文超参数的复现，不是官方代码）
- 方法：用仿真数据学可微世界模型，策略在模型中想象 32 步并直接反向传播跟踪回报，critic 估计其后的回报。

![SuperMimic baseline vs BlinkMimic](figures/supermimic_vs_blinkmimic_curves.png)

| | SuperMimic 基线 | BlinkMimic |
|---|---|---|
| 每秒迭代次数 | 2.64 | 8.52 |
| 达标（平滑后跟踪奖励 ≥ 0.80 且失败率 ≤ 1%） | 第 7300 轮，48.1 min | 第 2000 轮，8.4 min（含约 4 min 首次编译） |

提速约 3.2 倍来自工程优化（CUDA graph、算子融合、torch.compile），约 3.7 倍来自达标所需轮数的减少。

<table>
  <tr>
    <td align="center"><img src="gifs/blink_it300_vs_it3500.gif" width="760"><br>BlinkMimic 第 300 轮 vs 第 3500 轮</td>
  </tr>
  <tr>
    <td align="center"><img src="gifs/super1h_vs_blink11min.gif" width="760"><br>SuperMimic 训练 1 小时 vs BlinkMimic 训练 11 分钟</td>
  </tr>
</table>
<!-- <p align="center">
  <img src="gifs/blink_it300_vs_it3500.gif" width="800"><br>
  <em>BlinkMimic 第 300 轮 vs 第 3500 轮</em>
</p>
<p align="center">
  <img src="gifs/super1h_vs_blink11min.gif" width="800"><br>
  <em>SuperMimic 训练 1 小时 vs BlinkMimic 训练 11 分钟</em>
</p> -->

## 5. 消融实验

每组从 BlinkMimic 配方中去掉一项，seed 0，3500 轮；用第 3500 轮 checkpoint 在**全部 40 段动作上各评估 2 遍**（固定评估集）。

![Ablation](figures/blinkmimic_ablation.png)

| 去掉的项目 | 训练日志：达标轮数 | 固定评估：归一化回报 | 固定评估：失败段数 |
|---|---|---|---|
| 无（完整 BlinkMimic） | 2000 | **0.864** | 0 |
| 残差策略 | 2600 | 0.857 | 0 |
| 结构化世界模型 | 3050 | 0.860 | 0 |
| 评估引导的重置 | 2250 | 0.862 | **2** |
| 镜像增强 | 2050 | 0.862 | 0 |
| Muon → Adam | 未达标 | **0.787** | 0 |

结论（单种子，需更多种子确认）：

1. **Muon 是唯一明显影响最终质量的组件**（回报 −0.077）。
2. 结构化世界模型和残差策略主要影响**学习速度**（达标慢 50% / 30%），训练充分后最终质量相近。
3. 评估引导的重置在训练日志里看似"去掉更好"，但固定评估显示去掉后出现 2 段失败——训练日志的统计受重置分布影响，**消融比较必须用固定评估集**。

## 复现

各步骤的完整命令、版本和踩坑记录见 [`docs/`](docs/)。核心命令：

```bash
# BeyondMimic（unitree_rl_mjlab）
python scripts/train.py Unitree-G1-Tracking-No-State-Estimation \
  --motion_file=src/assets/motions/g1/dance1_subject2.npz --env.scene.num-envs=4096

# BlinkMimic / SuperMimic 基线 / 消融（blinkmimic）
bash scripts/train.sh logs/blink_s0 --seed 0
PYTHONPATH=src uv run python -m blinkmimic.train --log_dir logs/supermimic_s0 --seed 0 --max_hours 1
bash scripts/ablation.sh
```

## 环境

Ubuntu 22.04 · NVIDIA 驱动 580 · RTX 4090 48 GB · ROS 2 Humble · mjlab 1.6.0 / MuJoCo Warp · unitree_sdk2 · MuJoCo 3.3.6（sim2sim）

## 致谢

BeyondMimic、SuperMimic（UC Berkeley Hybrid Robotics）；mjlab；宇树 unitree_rl_mjlab / unitree_sdk2 / unitree_mujoco / unitree_ros2；BlinkMimic、InstantTrack、supermimic_vibed。动作数据来自 LAFAN1（Ubisoft La Forge，CC BY-NC-ND 4.0），本仓库不包含数据本身。
