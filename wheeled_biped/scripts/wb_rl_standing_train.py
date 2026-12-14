import argparse
import os
import time
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecNormalize

from wb_env import WheeledBipedEnv
from wb_rl_standing_wrapper import StandingWrapper


def resolve_device(device_arg: str) -> str:
    if device_arg == "auto":
        return "cuda" if torch.cuda.is_available() else "cpu"
    if device_arg == "cuda" and not torch.cuda.is_available():
        print("Warning: CUDA requested, but torch.cuda.is_available() is False. Falling back to CPU.")
        return "cpu"
    return device_arg


def make_env(xml_path: str, rank: int, seed: int, render_mode: str | None = None):
    def _init():
        base_env = WheeledBipedEnv(xml_path=xml_path, render_mode=render_mode)
        env = StandingWrapper(base_env)
        env.reset(seed=seed + rank)
        return env

    return _init


class SaveVecNormalizeCallback(BaseCallback):
    """Saves VecNormalize running stats alongside each checkpoint."""

    def __init__(self, save_freq: int, save_path: str, name_prefix: str = "vecnormalize"):
        super().__init__()
        self.save_freq = save_freq
        self.save_path = save_path
        self.name_prefix = name_prefix

    def _on_step(self) -> bool:
        if self.n_calls % self.save_freq == 0:
            vec_norm = self.model.get_vec_normalize_env()
            if vec_norm is not None:
                path = os.path.join(
                    self.save_path, f"{self.name_prefix}_{self.num_timesteps}_steps.pkl"
                )
                vec_norm.save(path)
        return True


def train(args):
    os.makedirs(args.log_dir, exist_ok=True)
    os.makedirs(args.ckpt_dir, exist_ok=True)

    device = resolve_device(args.device)
    print(f"Training PPO on device: {device}")
    if device == "cuda":
        print(f"Using GPU: {torch.cuda.get_device_name(0)}")
        torch.backends.cudnn.benchmark = True

    if args.num_envs > 1:
        vec_env = SubprocVecEnv(
            [make_env(args.xml_path, i, args.seed) for i in range(args.num_envs)]
        )
    else:
        vec_env = DummyVecEnv([make_env(args.xml_path, 0, args.seed)])

    vec_env = VecNormalize(
        vec_env,
        norm_obs=True,
        norm_reward=True,
        clip_obs=10.0,
        clip_reward=10.0,
        gamma=0.99,
    )

    checkpoint_cb = CheckpointCallback(
        save_freq=max(args.save_freq // max(args.num_envs, 1), 1),
        save_path=args.ckpt_dir,
        name_prefix="standing_ppo",
    )
    vecnorm_cb = SaveVecNormalizeCallback(
        save_freq=max(args.save_freq // max(args.num_envs, 1), 1),
        save_path=args.ckpt_dir,
    )

    model = PPO(
        policy="MlpPolicy",
        env=vec_env,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=256,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.005,
        policy_kwargs={"net_arch": [256, 256]},
        tensorboard_log=args.log_dir,
        device=device,
        seed=args.seed,
        verbose=1,
    )

    model.learn(
        total_timesteps=args.timesteps,
        callback=[checkpoint_cb, vecnorm_cb],
        progress_bar=True,
    )

    final_model_path = os.path.join(args.ckpt_dir, "standing_ppo_final.zip")
    final_vec_path = os.path.join(args.ckpt_dir, "vecnormalize_final.pkl")
    model.save(final_model_path)
    vec_env.save(final_vec_path)
    vec_env.close()
    print(f"Saved model to {final_model_path} and VecNormalize stats to {final_vec_path}")


def evaluate(args):
    device = resolve_device(args.device)
    eval_env = DummyVecEnv(
        [make_env(args.xml_path, 0, args.seed + 1000, render_mode="human")]
    )
    eval_env = VecNormalize.load(args.vec_path, eval_env)
    eval_env.training = False
    eval_env.norm_reward = False

    model = PPO.load(args.model_path, env=eval_env, device=device)

    obs = eval_env.reset()
    try:
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, dones, _ = eval_env.step(action)
            eval_env.envs[0].render()
            time.sleep(eval_env.envs[0].unwrapped.dt)
            if dones[0]:
                obs = eval_env.reset()
    except KeyboardInterrupt:
        pass
    finally:
        eval_env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--xml-path", type=str, default="../sim-mockup_mujoco/scene.xml")
    parser.add_argument("--num-envs", type=int, default=8)
    parser.add_argument("--timesteps", type=int, default=1_000_000)
    parser.add_argument("--save-freq", type=int, default=200_000)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--device", type=str, default="auto", choices=["auto", "cuda", "cpu"])
    parser.add_argument("--log-dir", type=str, default="runs/standing_tb")
    parser.add_argument("--ckpt-dir", type=str, default="checkpoints/standing")
    parser.add_argument("--eval", action="store_true")
    parser.add_argument("--model-path", type=str, default="checkpoints/standing/standing_ppo_final.zip")
    parser.add_argument("--vec-path", type=str, default="checkpoints/standing/vecnormalize_final.pkl")
    args = parser.parse_args()

    if args.eval:
        evaluate(args)
    else:
        train(args)