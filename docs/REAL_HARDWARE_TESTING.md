# TeleopXR 真机测试指南

本文档描述 teleop_xr 在真实机器人硬件上的测试流程、故障排除和参数调优方法。

---

## 目录

1. [测试前准备](#一测试前准备)
2. [仿真测试](#二仿真测试)
3. [真机测试](#三真机测试)
4. [故障排除](#四故障排除)
5. [参数调优](#五参数调优)
6. [快速参考](#六快速参考)

---

## 一、测试前准备

### 1.1 安全检查清单

测试前必须确认以下项目：

| 检查项 | 确认 |
|--------|------|
| 急停按钮在手边，确认按下后电机断电 | ☐ |
| 机械臂工作范围内无人、无障碍物 | ☐ |
| 电机线缆连接牢固，无松动 | ☐ |
| CAN线缆已连接（右臂 can0，左臂 can1） | ☐ |
| VR头显已充电、WiFi已连接到同一局域网 | ☐ |

### 1.2 代码部署

代码修改后需要同步到机器人主机：

```bash
# 在本地开发机上，同步到机器人主机
rsync -avz /path/to/teleop_vr/teleop_xr/ <用户名>@<机器人IP>:~/ros2_ws/src/teleop_xr/

# 在机器人主机上重新安装
ssh <用户名>@<机器人IP>
cd ~/ros2_ws/src/teleop_xr/teleop_xr
pip install -e .
```

### 1.3 验证安装

```bash
# 验证新模块可导入
python3 -c "from teleop_xr.utils.joint_limiter import SmoothJointLimiter; print('OK')"

# 验证配置加载正确
python3 -c "from teleop_xr.utils.config import get_config; c = get_config(); print(f'IK iter={c.ik_max_iterations}, slow={c.slow_max_step_deg}°, fast={c.fast_max_step_deg}°')"
```

**预期输出：**
```
OK
IK iter=10, slow=1.0°, fast=8.0°
```

---

## 二、仿真测试

**警告：不要跳过仿真直接上真机。**

### 2.1 启动仿真

```bash
cd ~/Workspace/teleop_vr
bash launch_sim.sh --fg
```

等待输出：
```
Both processes running.
VR headset URL: https://<IP>:4443
```

### 2.2 仿真验证清单

| 验证项 | 通过 |
|--------|------|
| VR头显浏览器能打开 https://\<IP\>:4443 | ☐ |
| 页面中能看到机器人3D模型 | ☐ |
| 握住两个手柄的grip按钮，机器人开始跟随 | ☐ |
| 松开grip，机器人停止 | ☐ |
| 慢速移动手柄，机器人平滑跟随，无抖动 | ☐ |
| 快速移动手柄，机器人不会出现突然跳跃 | ☐ |
| 扳机控制夹爪开合正常 | ☐ |

### 2.3 仿真中观察日志

开另一个终端监控：

```bash
ros2 topic echo /rosout --field msg | grep -E "pub=|solve=|mode="
```

**正常日志示例：**
```
[traj] pub=142, delta=0.0085, trk_err=0.0023, drift_lim=0.060, solve=1.2ms, mode=SLOW
```

**关注指标：**

| 指标 | 正常范围 | 异常处理 |
|------|----------|----------|
| `delta` | < 0.02 rad | 增大步长限制 |
| `solve` | < 10 ms | 减少IK迭代 |
| `trk_err` | < 0.01 rad | 减小漂移限制 |

### 2.4 停止仿真

```bash
bash stop_teleop.sh
```

---

## 三、真机测试

### 3.1 设置保守参数（首次测试必做）

```bash
export TELEOP_IK_MAX_ITERATIONS=10
export TELEOP_FILTER_WEIGHTS="0.2,0.3,0.5"
export TELEOP_SLOW_MAX_STEP_DEG=0.5      # 比默认更保守
export TELEOP_FAST_MAX_STEP_DEG=4.0      # 比默认更保守
export TELEOP_LIMITER_SOFTNESS=0.9        # 更柔和
export TELEOP_MAX_DRIFT=0.04             # 更严格的漂移限制
export TELEOP_USE_SMOOTH_LIMITER=1
```

### 3.2 启动真机

```bash
bash launch_real.sh can0 can1
```

系统会提示安全确认：
```
SAFETY CHECK:
  - Is the emergency stop accessible?
  - Are all motor cables secure?
  - Is the workspace clear?
Continue? (y/N)
```

**确认安全后输入 `y`。**

### 3.3 初始位置验证

机器人将缓慢移动到初始位置。**此时手放在急停按钮上。**

| 验证项 | 通过 |
|--------|------|
| 机器人平稳移动到初始位置，无抖动 | ☐ |
| 到达初始位置后保持静止 | ☐ |
| 日志无NaN/Inf警告 | ☐ |

**如果初始运动就有抖动 → 立即按急停，跳到故障排除部分。**

### 3.4 遥操作测试步骤

**按以下顺序逐步测试，每步确认正常后才进行下一步：**

#### 步骤 A：单手测试

```
1. 只握住右手grip → 只有右臂应该动
2. 非常缓慢地移动右手 → 右臂应平滑跟随
3. 保持不动几秒 → 右臂应保持静止，无抖动
4. 松开grip → 右臂停止
```

#### 步骤 B：运动范围测试

```
1. 握住grip，缓慢向前移动 5cm → 观察是否平滑
2. 缓慢向左移动 5cm
3. 缓慢向上移动 5cm
4. 回到起始位置
```

#### 步骤 C：双手测试

```
1. 双手同时握住grip
2. 双手缓慢移动
3. 观察两臂是否同步、无互相干扰
```

#### 步骤 D：夹爪测试

```
1. 握住grip保持手臂静止
2. 按扳机 → 夹爪关闭
3. 松扳机 → 夹爪打开
```

### 3.5 实时监控命令

测试期间在另一个终端执行：

```bash
# 监控关节状态频率（应约100Hz）
ros2 topic hz /joint_states

# 监控IK输出
ros2 topic echo /rosout --field msg | grep -E "\[fwd\]|\[traj\]"

# 监控关节轨迹命令频率
ros2 topic hz /left_joint_trajectory_controller/joint_trajectory
ros2 topic hz /right_joint_trajectory_controller/joint_trajectory
```

---

## 四、故障排除

### 4.1 静止时抖动

**现象：** 手柄不动或松开grip后机器人仍有微小振动

**诊断命令：**
```bash
ros2 topic echo /rosout --field msg | grep "delta="
```

**处理方案（按顺序尝试）：**

| 方案 | 参数设置 | 说明 |
|------|----------|------|
| A | `TELEOP_MIN_JOINT_DELTA=0.005` | 增大最小发布阈值 |
| B | `TELEOP_SLOW_MAX_STEP_DEG=0.3` | 减小步长限制 |
| C | `TELEOP_FILTER_WEIGHTS="0.1,0.15,0.25,0.5"` | 加长滤波窗口 |

**重启命令：**
```bash
bash stop_teleop.sh
# 重新设置环境变量
bash launch_real.sh can0 can1
```

### 4.2 运动中抖动/抽搐

**现象：** 移动手柄时机器人出现间歇性跳跃

**诊断命令：**
```bash
ros2 topic echo /rosout --field msg | grep "solve="
```

**处理方案：**

| 条件 | 参数设置 | 说明 |
|------|----------|------|
| solve > 20ms | `TELEOP_IK_MAX_ITERATIONS=5` | 减少迭代 |
| delta波动大 | `TELEOP_LIMITER_SOFTNESS=0.95` | 增加softness |
| trk_err大 | `TELEOP_SLOW_MAX_STEP_DEG=0.3` `TELEOP_MAX_DRIFT=0.03` | 减小步长和漂移 |

### 4.3 大幅跳跃

**现象：** 握住/松开grip时机器人突然大幅移动

**处理：立即按急停！**

**处理方案：**
```bash
export TELEOP_MAX_DRIFT=0.02
export TELEOP_SLOW_MAX_STEP_DEG=0.3
export TELEOP_FAST_MAX_STEP_DEG=2.0
```

### 4.4 响应太慢

**现象：** 机器人明显滞后于手柄动作

**处理方案：**
```bash
export TELEOP_FILTER_WEIGHTS="0.4,0.6"
export TELEOP_SLOW_MAX_STEP_DEG=2.0
export TELEOP_IK_MAX_ITERATIONS=15
```

### 4.5 NaN/Inf 警告

**现象：** `IK returned invalid values (count=N), holding current position`

**处理方案：**
```bash
export TELEOP_IK_MAX_ITERATIONS=5
```

如果持续出现，可能是机器人接近奇异姿态，尝试将机器人移动到更中间的位置。

### 4.6 回退到旧版本

如果新代码表现比旧版本更差：

```bash
export TELEOP_USE_SMOOTH_LIMITER=0
export TELEOP_FILTER_WEIGHTS="0.03,0.05,0.1,0.15,0.27,0.4"
```

---

## 五、参数调优

### 5.1 参数影响对照表

| 目标 | 调整方向 |
|------|----------|
| 更平滑 | ↓ SLOW_MAX_STEP_DEG, ↑ SOFTNESS |
| 更快速 | ↑ SLOW_MAX_STEP_DEG, ↓ 滤波窗口 |
| 更安全 | ↓ MAX_DRIFT, ↑ MIN_JOINT_DELTA |
| 更准确 | ↑ IK_MAX_ITERATIONS |
| 回退旧版 | TELEOP_USE_SMOOTH_LIMITER=0 |

### 5.2 预设配置

#### 保守配置（推荐首次测试）

```bash
export TELEOP_IK_MAX_ITERATIONS=15
export TELEOP_FILTER_WEIGHTS="0.1,0.15,0.25,0.5"
export TELEOP_SLOW_MAX_STEP_DEG=0.5
export TELEOP_FAST_MAX_STEP_DEG=4.0
export TELEOP_LIMITER_SOFTNESS=0.9
export TELEOP_MAX_DRIFT=0.04
```

#### 平衡配置（推荐日常使用）

```bash
export TELEOP_IK_MAX_ITERATIONS=10
export TELEOP_FILTER_WEIGHTS="0.2,0.3,0.5"
export TELEOP_SLOW_MAX_STEP_DEG=1.0
export TELEOP_FAST_MAX_STEP_DEG=8.0
export TELEOP_LIMITER_SOFTNESS=0.8
export TELEOP_MAX_DRIFT=0.06
```

#### 激进配置（熟练操作者）

```bash
export TELEOP_IK_MAX_ITERATIONS=8
export TELEOP_FILTER_WEIGHTS="0.4,0.6"
export TELEOP_SLOW_MAX_STEP_DEG=2.0
export TELEOP_FAST_MAX_STEP_DEG=0    # 禁用快速模式限制
export TELEOP_LIMITER_SOFTNESS=0.5
export TELEOP_MAX_DRIFT=0.10
```

### 5.3 保存最佳配置

确定最佳参数后，写入启动脚本：

```bash
# 编辑 launch_real.sh
vim ~/Workspace/teleop_vr/launch_real.sh

# 在 run_teleop_real() 函数开头添加：
export TELEOP_SLOW_MAX_STEP_DEG=<你的最佳值>
export TELEOP_FAST_MAX_STEP_DEG=<你的最佳值>
# ... 其他参数
```

---

## 六、快速参考

### 6.1 急停处理流程

```
1. 按急停按钮
2. bash stop_teleop.sh
3. 检查机器人状态，排查原因
4. 修改参数
5. 解除急停
6. bash launch_real.sh can0 can1
```

### 6.2 环境变量速查表

| 变量 | 默认值 | 说明 |
|------|--------|------|
| `TELEOP_IK_MAX_ITERATIONS` | 10 | IK求解迭代次数 |
| `TELEOP_FILTER_WEIGHTS` | "0.2,0.3,0.5" | 关节滤波权重 |
| `TELEOP_SLOW_MAX_STEP_DEG` | 1.0 | 慢速模式步长(度) |
| `TELEOP_FAST_MAX_STEP_DEG` | 8.0 | 快速模式步长(度) |
| `TELEOP_LIMITER_SOFTNESS` | 0.8 | 限制器软度(0-1) |
| `TELEOP_MAX_DRIFT` | 0.06 | 最大漂移(rad) |
| `TELEOP_MIN_JOINT_DELTA` | 0.002 | 最小发布阈值(rad) |
| `TELEOP_USE_SMOOTH_LIMITER` | 1 | 启用平滑限制器 |

### 6.3 常用命令

```bash
# 启动仿真
bash launch_sim.sh --fg

# 启动真机
bash launch_real.sh can0 can1

# 停止
bash stop_teleop.sh

# 监控日志
ros2 topic echo /rosout --field msg | grep -E "pub=|solve=|mode="

# 监控频率
ros2 topic hz /joint_states
```

### 6.4 日志指标解读

| 日志字段 | 含义 | 正常范围 |
|----------|------|----------|
| `pub=N` | 已发布命令数 | 持续增长 |
| `delta=X.XXXX` | 关节变化量(rad) | < 0.02 |
| `trk_err=X.XXXX` | 跟踪误差(rad) | < 0.01 |
| `drift_lim=X.XXX` | 漂移限制(rad) | 配置值 |
| `solve=X.Xms` | IK求解时间 | < 10ms |
| `mode=SLOW/FAST` | 速度模式 | - |

---

## 附录：速度模式切换

- **慢速模式（默认）**：精细操作，1°/cycle = 100°/s
- **快速模式**：将右手拇指杆向上推（Y > 0.5），8°/cycle = 800°/s

---

*文档版本：2026-03-17*
*适用于 teleop_xr v2.0+ (含防抖优化)*
