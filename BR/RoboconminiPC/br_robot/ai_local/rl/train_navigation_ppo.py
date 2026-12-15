"""Train a low-dimensional PPO LiDAR goal-navigation policy in Gazebo."""
from __future__ import annotations

import argparse
import os
from pathlib import Path

import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.env_checker import check_env

from gazebo_nav_env import BrGazeboNavigationEnv


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timesteps", type=int, default=20_000)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--output", type=Path,
                        default=Path(__file__).parent / "models" / "navigation_ppo")
    args = parser.parse_args()
    if args.timesteps <= 0:
        parser.error("--timesteps must be positive")

    cpu_threads = max(1, int(os.environ.get("BR_AI_CPU_THREADS", os.cpu_count() or 1)))
    interop_threads = max(1, int(os.environ.get("BR_AI_INTEROP_THREADS", min(4, cpu_threads))))
    torch.set_num_threads(cpu_threads)
    try:
        torch.set_num_interop_threads(interop_threads)
    except RuntimeError:
        pass
    print(f"RL local training: PPO CPU threads={cpu_threads}, interop={interop_threads}")
    env = BrGazeboNavigationEnv(seed=args.seed)
    try:
        check_env(env, warn=True)
        model = PPO(
            "MlpPolicy", env, seed=args.seed, verbose=1,
            learning_rate=3e-4, n_steps=512, batch_size=128, n_epochs=5,
            gamma=0.99, gae_lambda=0.95, clip_range=0.2,
            policy_kwargs={"net_arch": {"pi": [128, 128], "vf": [128, 128]}},
        )
        checkpoint = CheckpointCallback(
            save_freq=5_000, save_path=str(Path(__file__).parent / "runs"),
            name_prefix="br_nav_ppo")
        model.learn(total_timesteps=args.timesteps, callback=checkpoint,
                    progress_bar=False, tb_log_name="br_nav_ppo")
        args.output.parent.mkdir(parents=True, exist_ok=True)
        model.save(str(args.output))
        print(f"Saved simulation-only navigation policy: {args.output}.zip")
    finally:
        env.close()


if __name__ == "__main__":
    main()
