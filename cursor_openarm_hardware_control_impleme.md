# OpenArm hardware control implementation
_Exported on 3/13/2026 at 10:32:22 GMT+8 from Cursor (2.6.19)_

---

**User**

分析当前代码，梳理实现逻辑。如果之后需要实现控制OpenArm真机，应该怎么实现？

---

**Cursor**

I'll explore the codebase in parallel to understand the architecture, robot definitions, IK system, and control flow.

Let me also look at the existing OpenArm robot definition in detail, since it's already partially implemented.

Let me find the IK worker and the demo entry point.

Now I have a thorough understanding of the entire codebase. Let me create a comprehensive analysis and plan.

---

**User**

这里的控制是相对位置控制还是绝对位置？

---

**Cursor**

这个问题很关键。根据代码分析，系统支持 **三种控制模式**，但 VR 遥操作的主模式是 **相对位置控制**。

---

### 1. 主模式：相对位置控制（Teleop 模式）

核心逻辑在 `IKController.compute_teleop_transform()` 中：

```255:278:teleop_xr/ik/controller.py
    def compute_teleop_transform(
        self, t_ctrl_curr: jaxlie.SE3, t_ctrl_init: jaxlie.SE3, t_ee_init: jaxlie.SE3
    ) -> jaxlie.SE3:
        t_delta_ros = t_ctrl_curr.translation() - t_ctrl_init.translation()
        t_delta_robot = self.robot.ros_to_base @ t_delta_ros

        q_delta_ros = t_ctrl_curr.rotation() @ t_ctrl_init.rotation().inverse()
        q_delta_robot = self.robot.ros_to_base @ q_delta_ros @ self.robot.base_to_ros

        t_new = t_ee_init.translation() + t_delta_robot
        q_new = q_delta_robot @ t_ee_init.rotation()

        return jaxlie.SE3.from_rotation_and_translation(q_new, t_new)
```

公式为：

```
位置: Target = Robot_Init + (XR_Current - XR_Init)
旋转: Target = DeltaRotation @ Robot_Init_Rotation
```

工作流程（在 `step()` 方法中，第 340-425 行）：
1. 用户按住双手 grip 按钮（Deadman Switch），**拍摄快照**：记录此刻的 XR 控制器位姿 (`snapshot_xr`) 和机器人末端位姿 (`snapshot_robot`)
2. 之后每帧计算 XR 控制器相对于快照的 **增量位移/旋转**
3. 将增量叠加到机器人初始位姿上，作为 IK 目标
4. 松开 grip，脱离控制；再次按住时，重新拍摄快照

这样做的好处是 **防止机器人跳变** -- 无论 VR 手柄在空间中的绝对位置如何，只有手柄的相对运动才会映射到机器人上。

---

### 2. 其他两种模式

系统还支持另外两种控制模式（主要用于 ROS2 或程序化控制，不走 VR 遥操作路径）：

- **`ee_absolute`** -- 绝对末端位姿控制。在 ROS2 模式下，当 Deadman 未激活时，可通过 `/teleop_xr/ee_absolute` 话题发送 `PoseArray` 直接指定末端目标位姿。
- **`ee_delta`** -- 增量末端位姿控制。通过 `submit_ee_delta()` 发送每一步的增量位移/旋转。

```python
# 三种模式的枚举（teleop_xr/ik/control_mode.py）
class ControlMode:
    TELEOP        # 相对位置控制（VR 遥操作主模式）
    EE_ABSOLUTE   # 绝对位置控制
    EE_DELTA      # 增量位置控制
```

---

### 3. 对控制 OpenArm 真机的影响

相对位置控制对真机是更安全的选择，因为：
- 不会因为 VR 空间和机器人空间的绝对坐标不一致导致突然跳变
- 每次激活都从当前真实关节状态重新快照，确保平滑过渡
- 但需要确保 **IK 反馈回路** 使用真机的 `/joint_states` 而非 IK 求解的理论值，否则会出现累积漂移

如果后续需要做轨迹回放或编程控制，可以切换到 `ee_absolute` 模式直接指定绝对目标位姿。

---

**User**

https://github.com/enactic/openarm_ros2 
这个是OpenArm的代码。根据实际代码一步一步指导完成OpenArm真机VR遥操作控制

---

**Cursor**

Let me first explore the OpenArm ROS2 repository to understand its hardware interface and control architecture, then create a detailed step-by-step guide.

Now I have a complete picture. There's a **critical mismatch** that needs code changes. Let me read the current OpenArm robot model's joint names to confirm.

Now I have the complete picture. There's a **critical topic mismatch** that needs code changes. Let me update the plan with the detailed step-by-step guide.

Now let me update the plan with the detailed step-by-step implementation guide based on what I've learned from the actual [openarm_ros2](https://github.com/enactic/openarm_ros2) repository.

I've根据 [enactic/openarm_ros2](https://github.com/enactic/openarm_ros2) 的实际代码，更新了详细的分步实施方案。以下是核心发现和计划总结：

---

### 关键发现：Topic 不匹配问题

当前 teleop_xr 的 ROS2 桥接把 **所有 17 个关节** 发到单一话题 `/joint_trajectory`。但 OpenArm 双臂配置使用 **独立的 ros2_control 控制器**：

| 控制器 | 话题 | 关节 |
|--------|------|------|
| `left_joint_trajectory_controller` | `.../joint_trajectory` | `openarm_left_joint1-7` |
| `right_joint_trajectory_controller` | `.../joint_trajectory` | `openarm_right_joint1-7` |
| `left_gripper_controller` | `.../gripper_cmd` | `openarm_left_finger_joint1` |
| `right_gripper_controller` | `.../gripper_cmd` | `openarm_right_finger_joint1` |

而 `/joint_states`（由 `joint_state_broadcaster` 发布）包含所有关节，这部分可以直接用。

---

### 需要的代码改动（共 2 个文件）

1. **`teleop_xr/ros2/cli.py`** -- 增加 `--left-output-topic` / `--right-output-topic` CLI 参数
2. **`teleop_xr/ros2/__main__.py`** -- 修改 `IKWorker`，将 IK 求解结果按关节名前缀拆分为左/右臂，分别发布到对应控制器话题

**不需要改动**的部分：
- `openarm.py` 机器人模型（已经正确）
- WebXR 前端
- IK 求解器

---

### 执行流程（6 步）

| 步骤 | 内容 | 是否需要真机 |
|------|------|-------------|
| Step 0 | 安装 ROS2 + 编译 openarm_ros2 + 安装 teleop_xr | 否 |
| Step 1 | 修改 IKWorker 支持分离发布 | 否 |
| Step 2 | 添加 CLI 参数 | 否 |
| Step 3 | 连接分离发布逻辑到 main() | 否 |
| Step 4 | (可选) 夹爪控制映射 | 否 |
| Step 5 | `use_fake_hardware:=true` 全链路测试 | 否 |
| Step 6 | 真机部署（注意安全） | **是** |

请确认是否可以开始执行这个方案，或者有什么需要调整的地方？

---

**User**

依次完成Step 1-4

---

**Cursor**

Now let me implement all four steps. I'll start with the CLI changes and work through the modifications systematically.

**Step 2 first (CLI is a dependency for the others):**

Now **Steps 1, 3, and 4** in `__main__.py`. First, add the `build_publish_groups` function and `GripperBridge` class after `build_joy`:

Now modify the `IKWorker` constructor to accept `publish_groups` instead of a single `publisher`:

Now modify the publish section in `IKWorker.run()` to iterate over publish groups:

Now modify `main()` to use `build_publish_groups` and create `GripperBridge` (Step 3 + Step 4 wiring):

Now add the `GripperBridge` instantiation in `main()` after the `ik_worker` setup and before the video sources section:

Finally, add gripper trigger extraction and update in the `teleop_xr_state_callback`. I need to add trigger tracking inside the device loop and the gripper update after it:

Now let me check for lint errors:

All warnings are pre-existing unresolved imports (ROS2, cv2, etc. are not in the local Python environment) plus the two new ones for `control_msgs` and `rclpy.action` which are expected -- they're inside a `try/except ImportError` block. No actual errors introduced.

Let me verify the final state of both files:

Let me verify the gripper trigger extraction in the callback:

All changes look correct. Let me update the todos:

Steps 1-4 全部完成。以下是变更总结：

---

### Step 1 -- IKWorker 分离发布 (已完成)

修改了 `IKWorker` 类：
- 构造函数参数从 `publisher` (单个发布者) 改为 `publish_groups: list[tuple[Any, list[str], list[int]]]`
- 发布逻辑从发送一条包含所有关节的消息，改为遍历每个 publish group，按组发送独立的 `JointTrajectory` 消息

### Step 2 -- CLI 参数 (已完成)

在 `Ros2CLI` 中新增 4 个参数：
- `--left-output-topic` -- 左臂 JointTrajectory 话题
- `--right-output-topic` -- 右臂 JointTrajectory 话题
- `--left-gripper-topic` -- 左夹爪 GripperCommand action 话题
- `--right-gripper-topic` -- 右夹爪 GripperCommand action 话题

当 `left_output_topic` 和 `right_output_topic` 同时设置时启用分离模式，否则回退到原有的单话题模式（完全向后兼容）。

### Step 3 -- main() 连接 (已完成)

新增 `build_publish_groups()` 函数：
- 分离模式下，自动按关节名中的 `"left"` / `"right"` 关键字分组
- 含 `"finger"` 或 `"gripper"` 的关节被排除（由 GripperBridge 处理）
- 为每组创建独立的 ROS2 publisher 并绑定到对应话题

### Step 4 -- 夹爪控制 (已完成)

新增 `GripperBridge` 类：
- 创建 `control_msgs.action.GripperCommand` 的 ActionClient
- 从 VR 手柄的 trigger 按钮 (button[0].value, 0.0-1.0) 提取模拟值
- trigger 释放 (0.0) = 夹爪完全打开，trigger 按下 (1.0) = 夹爪完全闭合
- 阈值过滤 (0.05)，避免频繁发送无意义的微小变化
- 如果 `control_msgs` 未安装，优雅降级并提示

---

### 使用示例

```bash
# OpenArm 双臂 + 夹爪控制
uv run python -m teleop_xr.ros2 \
  --mode ik \
  --robot-class openarm \
  --no-urdf-topic \
  --left-output-topic /left_joint_trajectory_controller/joint_trajectory \
  --right-output-topic /right_joint_trajectory_controller/joint_trajectory \
  --left-gripper-topic /left_gripper_controller/gripper_cmd \
  --right-gripper-topic /right_gripper_controller/gripper_cmd
```

