import numpy as np
import gymnasium as gym
from gymnasium import spaces
import mujoco


class WheeledBipedEnv(gym.Env):
    """Gymnasium environment for balancing and driving the wheeled biped in MuJoCo."""

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 50}

    def __init__(
        self,
        xml_path: str = "../sim-mockup_mujoco/scene.xml",
        render_mode: str | None = None,
        frame_skip: int = 10,
        max_episode_steps: int = 1000,
        max_wheel_vel: float = 15.0,
    ):
        super().__init__()
        self.render_mode = render_mode
        self.frame_skip = frame_skip
        self.max_episode_steps = max_episode_steps
        self.max_wheel_vel = max_wheel_vel

        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)

        self.dt = float(self.model.opt.timestep * self.frame_skip)
        self.step_count = 0

        # Actuator indices in robot.xml order:
        # [leg_upper_l, leg_lower_l, wheel_l, leg_upper_r, leg_lower_r, wheel_r]
        self.leg_act_idx = np.array([0, 1, 3, 4], dtype=np.int32)
        self.wheel_act_idx = np.array([2, 5], dtype=np.int32)

        # Corresponding joint qpos/qvel offsets after the 7-DOF freejoint (qpos[0:7], qvel[0:6])
        self.leg_qpos_idx = np.array([7, 8, 10, 11], dtype=np.int32)
        self.wheel_qpos_idx = np.array([9, 12], dtype=np.int32)
        self.leg_qvel_idx = np.array([6, 7, 9, 10], dtype=np.int32)
        self.wheel_qvel_idx = np.array([8, 11], dtype=np.int32)

        # Action space: normalized [-1, 1] for all 6 actuators
        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(self.model.nu,), dtype=np.float32
        )

        # Observation space:
        # - body roll, pitch (2)
        # - body angular velocity in world/body frame (3)
        # - body linear velocity (3)
        # - leg joint angles (4) & leg joint velocities (4)
        # - wheel angular velocities (2)
        # - velocity command [vx_cmd, wz_cmd] (2)
        # - previous action (6)
        obs_dim = 2 + 3 + 3 + 4 + 4 + 2 + 2 + self.model.nu
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(obs_dim,), dtype=np.float32
        )

        # Target command [forward_speed (m/s), yaw_rate (rad/s)]
        self.cmd = np.zeros(2, dtype=np.float32)
        self.prev_action = np.zeros(self.model.nu, dtype=np.float32)

        # Default nominal standing joint angles (tunable once you inspect initial contact height)
        self.default_leg_qpos = np.array([0.0, 0.3, 0.0, -0.3], dtype=np.float64)

        self._renderer = None
        self._viewer = None

    def _quat_to_euler_rp(self, quat_wxyz: np.ndarray) -> tuple[float, float]:
        """Return (roll, pitch) in radians from MuJoCo [w, x, y, z] quaternion."""
        w, x, y, z = quat_wxyz
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = np.arctan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        sinp = np.clip(sinp, -1.0, 1.0)
        pitch = np.arcsin(sinp)
        return float(roll), float(pitch)

    def _get_obs(self) -> np.ndarray:
        quat = self.data.qpos[3:7]
        roll, pitch = self._quat_to_euler_rp(quat)

        lin_vel = self.data.qvel[0:3]
        ang_vel = self.data.qvel[3:6]

        leg_q = self.data.qpos[self.leg_qpos_idx]
        leg_dq = self.data.qvel[self.leg_qvel_idx]
        wheel_dq = self.data.qvel[self.wheel_qvel_idx]

        obs = np.concatenate(
            [
                np.array([roll, pitch], dtype=np.float64),
                ang_vel,
                lin_vel,
                leg_q,
                leg_dq,
                wheel_dq,
                self.cmd.astype(np.float64),
                self.prev_action.astype(np.float64),
            ]
        )
        return obs.astype(np.float32)

    def _action_to_ctrl(self, action: np.ndarray) -> np.ndarray:
        action = np.clip(action, -1.0, 1.0)
        ctrl = np.zeros(self.model.nu, dtype=np.float64)

        # Map leg actions [-1, 1] to each leg actuator's joint range
        for act_i, qpos_i in zip(self.leg_act_idx, self.leg_qpos_idx):
            # In robot.xml, jnt_range is defined on the joint in radians
            jnt_id = self.model.actuator_trnid[act_i, 0]
            low, high = self.model.jnt_range[jnt_id]
            mid = 0.5 * (low + high)
            half_span = 0.5 * (high - low)
            ctrl[act_i] = mid + action[act_i] * half_span

        # Map wheel actions [-1, 1] to target angular velocity [-max_wheel_vel, max_wheel_vel]
        for act_i in self.wheel_act_idx:
            ctrl[act_i] = action[act_i] * self.max_wheel_vel

        return ctrl

    def reset(self, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.step_count = 0
        self.prev_action[:] = 0.0

        # Sample a velocity command (e.g., gentle forward/backward speed & turn rate)
        self.cmd[0] = float(self.np_random.uniform(-0.5, 0.5))
        self.cmd[1] = float(self.np_random.uniform(-0.5, 0.5))

        # Set initial pose with small noise
        self.data.qpos[0:3] = [0.0, 0.0, 0.0]
        self.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qpos[self.leg_qpos_idx] = self.default_leg_qpos + self.np_random.normal(
            0.0, 0.02, size=4
        )
        self.data.qvel[:] = 0.0

        # Let simulation settle briefly before first policy step
        initial_ctrl = self._action_to_ctrl(np.zeros(self.model.nu, dtype=np.float32))
        self.data.ctrl[:] = initial_ctrl
        for _ in range(20):
            mujoco.mj_step(self.model, self.data)

        return self._get_obs(), {"cmd": self.cmd.copy()}

    def step(self, action: np.ndarray):
        self.step_count += 1
        action = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        ctrl = self._action_to_ctrl(action)
        self.data.ctrl[:] = ctrl

        for _ in range(self.frame_skip):
            mujoco.mj_step(self.model, self.data)

        obs = self._get_obs()
        roll, pitch = self._quat_to_euler_rp(self.data.qpos[3:7])

        vx = float(self.data.qvel[0])
        vy = float(self.data.qvel[1])
        wz = float(self.data.qvel[5])
        body_z = float(self.data.qpos[2])

        # Rewards
        tilt_err = roll**2 + pitch**2
        upright_rew = np.exp(-6.0 * tilt_err)

        vel_track_err = (vx - self.cmd[0]) ** 2 + 0.5 * (wz - self.cmd[1]) ** 2
        vel_rew = np.exp(-3.0 * vel_track_err)

        lateral_drift_pen = 0.2 * (vy**2)
        leg_symmetry_pen = 0.05 * (
            (self.data.qpos[7] - self.data.qpos[10]) ** 2
            + (self.data.qpos[8] + self.data.qpos[11]) ** 2
        )
        action_smooth_pen = 0.01 * float(np.sum((action - self.prev_action) ** 2))
        torque_pen = 0.002 * float(np.sum(self.data.actuator_force**2))

        alive_bonus = 0.5
        reward = float(
            alive_bonus
            + 2.0 * upright_rew
            + 2.0 * vel_rew
            - lateral_drift_pen
            - leg_symmetry_pen
            - action_smooth_pen
            - torque_pen
        )

        self.prev_action = action.copy()

        # Termination on tipping over or base dropping too low
        fallen = (abs(roll) > 0.75) or (abs(pitch) > 0.75) or (body_z < -0.15)
        terminated = bool(fallen)
        truncated = bool(self.step_count >= self.max_episode_steps)

        if terminated:
            reward -= 10.0

        info = {
            "roll": roll,
            "pitch": pitch,
            "vx": vx,
            "wz": wz,
            "body_z": body_z,
        }
        return obs, reward, terminated, truncated, info

    def render(self):
        if self.render_mode is None:
            return None

        if self.render_mode == "rgb_array":
            if self._renderer is None:
                self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self._renderer.update_scene(self.data)
            return self._renderer.render()

        if self.render_mode == "human":
            if self._viewer is None:
                import mujoco.viewer
                self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self._viewer.sync()
            return None

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None