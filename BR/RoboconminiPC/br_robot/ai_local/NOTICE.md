# Local BR AI runtime subset

This directory vendors the files required by `Robocon.py`: `robot_brain_v1.py`, `strategy_v1/domain.py`, and `strategy_v1/planner.py`, plus the local compute profile. The source AI research package declares MIT licensing in its package metadata. The research/simulation stack and its placeholder hardware composition were not copied because the live MiniPC does not use them.

This local package now combines timestamped RGB-D/LiDAR/TF/STM32/mission observations, deadline-aware task decisions, evidence-gated result confirmation, and a one-retry passive observation recovery policy. It never repeats uncertain motor or valve commands. ROS 2 and the STM32 retain command execution and hardware safety. No local LLM/VLM weights were present in the source project.
