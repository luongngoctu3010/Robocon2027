# BR local RL navigation (Gazebo only)

This experiment trains a small PPO goal-navigation policy against the BR Gazebo SDF model. Its input is 36 LiDAR sectors plus goal distance/bearing; its continuous output is simulated linear/angular velocity mapped to four Gazebo wheel joints.

The first local training run completed 3,072 steps; a separate 3-episode evaluation reached 0/3 goals, with 0/3 collisions and 4.20–5.49 m remaining. Keep this checkpoint as a training baseline only; it is not yet a useful navigation policy. See `evaluation_report.json`.

The PPO policy is a navigation specialist only. It does not choose the Robocon match plan, identify game pieces, operate pneumatics/steppers, or drive the physical STM32. `Robocon.py` remains the mission orchestrator; deterministic strategy, world-health, safety, time-budget, evidence, and recovery agents arbitrate its task decisions. Do not connect this experimental policy to hardware.

## Run in simulation

From the MiniPC project root:

```bash
br_robot/ai_local/rl/run_rl_sim.sh
```

In another terminal:

```bash
source /opt/ros/lyrical/setup.bash
BR_AI_CPU_THREADS=8 BR_AI_INTEROP_THREADS=4 \
  .venv-rl/bin/python br_robot/ai_local/rl/train_navigation_ppo.py --timesteps 20000
```

This writes `models/navigation_ppo.zip`. Checkpoints and TensorBoard/log files stay in ignored `runs/` and `logs/` directories. Evaluate the saved policy while the simulation is running:

```bash
source /opt/ros/lyrical/setup.bash
.venv-rl/bin/python br_robot/ai_local/rl/evaluate_navigation_ppo.py --episodes 20
```

`run_rl_sim.sh` loads ROS/Gazebo and a static BR model in a dedicated `br_robocon_rl` partition. No real hardware topics or STM32 link are used.

## Limits

Training/evaluation need repeated seeded runs and a success/collision target before the policy is considered useful. The arena and BR model are approximations; this does not include the competition's calibrated map, camera, depth, BNO08x, pneumatic mechanisms, stair motion, or real motor dynamics. A trained checkpoint is an experiment, not evidence that the full match strategy is ready.
