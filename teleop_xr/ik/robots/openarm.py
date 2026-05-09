# pyright: reportCallIssue=false
import os
import sys
from typing import Any

if sys.version_info >= (3, 12):
    from typing import override
else:
    from typing_extensions import override


import jax
import jax.numpy as jnp
import jaxlie
import pyroki as pk
import yourdfpy

from teleop_xr.ik.robot import BaseRobot, Cost
from teleop_xr import ram


class OpenArmRobot(BaseRobot):
    """
    OpenArm bimanual robot implementation for IK.
    Uses the openarm_description package with bimanual=true.
    """

    def __init__(self, urdf_string: str | None = None, **kwargs: Any) -> None:
        super().__init__()
        urdf = self._load_urdf(urdf_string)

        # Lock finger joints as fixed so they are excluded from the IK
        # optimization variable, reducing the DoF from 18 (14 arm + 4 finger)
        # to 14 (arm only).  Same pattern as FrankaRobot.
        for joint_name in (
            "openarm_left_finger_joint1",
            "openarm_left_finger_joint2",
            "openarm_right_finger_joint1",
            "openarm_right_finger_joint2",
        ):
            if joint_name in urdf.joint_map:
                urdf.joint_map[joint_name].type = "fixed"
                urdf.joint_map[joint_name].mimic = None
        urdf._update_actuated_joints()

        self.robot: pk.Robot = pk.Robot.from_urdf(urdf)
        self.robot_coll = pk.collision.RobotCollision.from_urdf(urdf)

        # End effector links for bimanual setup
        self.L_ee: str = "openarm_left_link7"
        self.R_ee: str = "openarm_right_link7"

        if self.L_ee in self.robot.links.names:
            self.L_ee_link_idx: int = self.robot.links.names.index(self.L_ee)
        else:
            raise ValueError(f"Link {self.L_ee} not found in URDF")

        if self.R_ee in self.robot.links.names:
            self.R_ee_link_idx: int = self.robot.links.names.index(self.R_ee)
        else:
            raise ValueError(f"Link {self.R_ee} not found in URDF")

    def _load_default_urdf(self) -> yourdfpy.URDF:
        repo_url = "https://github.com/enactic/openarm_description.git"
        xacro_path = "urdf/robot/v10.urdf.xacro"
        xacro_args = {
            "bimanual": "true",
            "hand": "true",
            "ros2_control": "false",
        }

        self.urdf_path = str(
            ram.get_resource(
                repo_url=repo_url,
                path_inside_repo=xacro_path,
                xacro_args=xacro_args,
                resolve_packages=True,
                convert_dae_to_glb=True,
            )
        )

        repo_path = ram.get_repo(repo_url)
        self.mesh_path = str(repo_path)

        if not os.path.exists(self.urdf_path):
            raise FileNotFoundError(f"OpenArm URDF not found at {self.urdf_path}")

        return yourdfpy.URDF.load(self.urdf_path)

    @property
    @override
    def ctrl_to_ee_rotation(self) -> jaxlie.SO3:
        # 180° around [1/√2, 0, 1/√2]  =  Rz(π) @ Ry(-π/2)
        # Axis mapping: X→Z (roll OK), Y→-Y (pitch negated), Z→X (yaw negated)
        s = float(jnp.sqrt(2.0)) / 2.0
        return jaxlie.SO3(wxyz=jnp.array([0.0, s, 0.0, s]))

    @property
    @override
    def model_scale(self) -> float:
        return 1.0

    @property
    @override
    def supported_frames(self) -> set[str]:
        return {"left", "right"}

    @property
    @override
    def joint_var_cls(self) -> Any:
        return self.robot.joint_var_cls

    @property
    @override
    def actuated_joint_names(self) -> list[str]:
        return list(self.robot.joints.actuated_names)

    @override
    def forward_kinematics(self, config: jax.Array) -> dict[str, jaxlie.SE3]:
        fk = self.robot.forward_kinematics(config)
        return {
            "left": jaxlie.SE3(fk[self.L_ee_link_idx]),
            "right": jaxlie.SE3(fk[self.R_ee_link_idx]),
        }

    @override
    def get_default_config(self) -> jax.Array:
        joint_names = self.actuated_joint_names

        # Matches openarm_teleop INITIAL_POSITION: {0,0,0, PI/5, 0,0,0, 0}
        _ELBOW_INIT = float(jnp.pi / 5.0)
        default_pose = {
            "openarm_left_joint1": 0.0,
            "openarm_left_joint2": 0.0,
            "openarm_left_joint3": 0.0,
            "openarm_left_joint4": _ELBOW_INIT,
            "openarm_left_joint5": 0.0,
            "openarm_left_joint6": 0.0,
            "openarm_left_joint7": 0.0,
            "openarm_right_joint1": 0.0,
            "openarm_right_joint2": 0.0,
            "openarm_right_joint3": 0.0,
            "openarm_right_joint4": _ELBOW_INIT,
            "openarm_right_joint5": 0.0,
            "openarm_right_joint6": 0.0,
            "openarm_right_joint7": 0.0,
            "openarm_left_finger_joint1": 0.0,
            "openarm_left_finger_joint2": 0.0,
            "openarm_right_finger_joint1": 0.0,
            "openarm_right_finger_joint2": 0.0,
        }

        config_list = []
        for name in joint_names:
            config_list.append(default_pose.get(name, 0.0))

        return jnp.array(config_list)

    @override
    def build_costs(
        self,
        target_L: jaxlie.SE3 | None,
        target_R: jaxlie.SE3 | None,
        target_Head: jaxlie.SE3 | None,
        q_current: jnp.ndarray | None = None,
    ) -> list[Cost]:
        costs = []
        JointVar = self.robot.joint_var_cls

        if q_current is not None:
            costs.append(
                pk.costs.rest_cost(
                    JointVar(0),
                    rest_pose=q_current,
                    weight=5.0,
                )
            )

        costs.append(
            pk.costs.manipulability_cost(
                self.robot,
                JointVar(0),
                jnp.array([self.L_ee_link_idx, self.R_ee_link_idx], dtype=jnp.int32),
                weight=0.01,
            )
        )

        if target_L is not None:
            costs.append(
                pk.costs.pose_cost_analytic_jac(
                    self.robot,
                    JointVar(0),
                    target_L,
                    jnp.array(self.L_ee_link_idx, dtype=jnp.int32),
                    pos_weight=50.0,
                    ori_weight=4.0,  # reduced from 10.0 — VR teleop prioritises position latency
                )
            )

        if target_R is not None:
            costs.append(
                pk.costs.pose_cost_analytic_jac(
                    self.robot,
                    JointVar(0),
                    target_R,
                    jnp.array(self.R_ee_link_idx, dtype=jnp.int32),
                    pos_weight=50.0,
                    ori_weight=4.0,
                )
            )

        costs.append(pk.costs.limit_cost(self.robot, JointVar(0), weight=100.0))

        costs.append(
            pk.costs.self_collision_cost(
                self.robot,
                self.robot_coll,
                JointVar(0),
                margin=0.05,
                weight=3.0,  # softened from 10.0 — VR teleop does not need strict geometry
            )
        )

        # One-shot telemetry: log cost parameters once for verification
        if not hasattr(self, "_costs_logged"):
            self._costs_logged = True
            import logging
            logging.getLogger("teleop_xr.ik").info(
                f"[ik_costs] pos_weight=50.0  ori_weight=4.0  "
                f"self_collision(weight=3.0, margin=0.05)  "
                f"limit_weight=100.0  manipulability_weight=0.01  rest_weight=5.0"
            )

        return costs
