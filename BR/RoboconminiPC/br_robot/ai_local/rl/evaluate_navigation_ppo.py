"""Evaluate the trained simulation-only PPO navigation policy."""
from __future__ import annotations

import argparse
from pathlib import Path

from stable_baselines3 import PPO

from gazebo_nav_env import BrGazeboNavigationEnv


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path,
                        default=Path(__file__).parent / "models" / "navigation_ppo.zip")
    parser.add_argument("--episodes", type=int, default=20)
    args = parser.parse_args()
    if args.episodes <= 0:
        parser.error("--episodes must be positive")
    model = PPO.load(str(args.model))
    env = BrGazeboNavigationEnv()
    successes = collisions = 0
    try:
        for episode in range(args.episodes):
            observation, _ = env.reset(seed=episode + 10_000)
            terminated = truncated = False
            info = {}
            while not (terminated or truncated):
                action, _ = model.predict(observation, deterministic=True)
                observation, _, terminated, truncated, info = env.step(action)
            successes += int(info.get("success", False))
            collisions += int(info.get("collision", False))
            print(f"episode={episode + 1} success={info.get('success')} "
                  f"collision={info.get('collision')} distance={info.get('distance_m', 0):.2f}m")
        print(f"success_rate={successes / args.episodes:.3f} "
              f"collision_rate={collisions / args.episodes:.3f}")
    finally:
        env.close()


if __name__ == "__main__":
    main()
