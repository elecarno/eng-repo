import numpy as np
import gymnasium as gym
from wb_env import WheeledBipedEnv


class StandingWrapper(gym.Wrapper):
    """Configures WheeledBipedEnv specifically to learn stationary standing balance."""

    def __init__(self, env: WheeledBipedEnv):
        super().__init__(env)
        self.unwrapped_biped: WheeledBipedEnv = env.unwrapped

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        # Command zero forward velocity and zero yaw rate for standing
        self.unwrapped_biped.cmd[:] = 0.0
        obs = self.unwrapped_biped._get_obs()
        info["cmd"] = self.unwrapped_biped.cmd.copy()
        return obs, info

    def step(self, action):
        obs, _, terminated, truncated, info = self.env.step(action)

        data = self.unwrapped_biped.data
        roll = info["roll"]
        pitch = info["pitch"]
        vx = float(data.qvel[0])
        vy = float(data.qvel[1])
        wz = float(data.qvel[5])
        wheel_dq = data.qvel[self.unwrapped_biped.wheel_qvel_idx]
        leg_q = data.qpos[self.unwrapped_biped.leg_qpos_idx]
        leg_dq = data.qvel[self.unwrapped_biped.leg_qvel_idx]
        prev_action = self.unwrapped_biped.prev_action

        # 1. Keep torso upright
        upright_rew = np.exp(-8.0 * (roll**2 + pitch**2))

        # 2. Stay in place (zero linear & yaw drift, minimal wheel velocity)
        station_rew = np.exp(
            -5.0 * (vx**2 + vy**2)
            - 2.0 * (wz**2)
            - 0.05 * float(np.sum(wheel_dq**2))
        )

        # 3. Keep legs near nominal pose and calm
        leg_pose_pen = 0.25 * float(
            np.sum((leg_q - self.unwrapped_biped.default_leg_qpos) ** 2)
        )
        leg_vel_pen = 0.02 * float(np.sum(leg_dq**2))

        # 4. Smooth actions & moderate actuator effort
        smooth_pen = 0.02 * float(np.sum((action - prev_action) ** 2))
        force_pen = 0.002 * float(np.sum(data.actuator_force**2))

        alive_bonus = 0.5
        reward = float(
            alive_bonus
            + 2.5 * upright_rew
            + 2.0 * station_rew
            - leg_pose_pen
            - leg_vel_pen
            - smooth_pen
            - force_pen
        )

        if terminated:
            reward -= 10.0

        info["standing_upright_rew"] = float(upright_rew)
        info["standing_station_rew"] = float(station_rew)
        return obs, reward, terminated, truncated, info