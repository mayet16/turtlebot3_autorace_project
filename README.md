# TurtleBot3 AutoRace – Robotics Project (M2 VIBOT 2026)

This is the final project of the Robotics Project course. A TurtleBot3 Burger drives the AutoRace
track autonomously, using only its camera.
Team: Mayet Bekele Sharew, Mohamod Haroon han.
- Part I: classic lane following.
- Part II: a robust deep learning lane detector.

What is requested: [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md). ROBOTIS reference pipeline: [docs/AUTORACE_REFERENCE.md](docs/AUTORACE_REFERENCE.md). Plan and status: [TASKS.md](TASKS.md).

## Layout
```
src/                 ROS 2 packages (colcon workspace)
  autorace_interfaces/ Lane message shared by the classic and deep learning detectors
  autorace_sim/        AutoRace track + launch for Gazebo Harmonic (Jazzy)
  autorace_lane/       Part I: camera model, bird's-eye view, classic lane detector, controller
  autorace_lane_ml/    Part II: deep learning lane detector
  autorace_missions/   optional AutoRace missions
  autorace_bringup/    top-level launch files: sim_jazzy, sim_humble, real robot
tools/               metrics, dataset recording / labelling scripts
results/             benchmark outputs (not in git; summaries are copied to docs/results/)
docs/                requirements, report notes, lab notes, figures
media/               images (in git), videos (not in git, stored in the cloud)
datasets/            training data (not in git)
```

## Platforms
| Where | ROS 2 | Simulator |
|---|---|---|
| Laptop (development) | Jazzy | Gazebo Harmonic |
| Lab computer | Humble | Gazebo Classic |
| Real TB3 Burger + lab PC as the remote computer | Humble | – |

Build from the symlink `~/autorace_ws`. The real path contains spaces, which break the ROS
`setup.bash`.
```bash
cd ~/autorace_ws && colcon build --symlink-install && source install/setup.bash
```

## Git workflow
- `master` always works. Each task `Txx` in TASKS.md has its own branch:
  ```bash
  git switch master && git pull
  git switch -c task/T03-autorace-sim
  # ... work, small commits: "T03: add Harmonic track launch"
  git push -u origin task/T03-autorace-sim
  # when done: merge into master and push, close the issue, move the card to Done
  git switch master && git merge --no-ff task/T03-autorace-sim && git push
  ```
- Large files (videos, datasets, bags, model weights) stay out of git. See `.gitignore`.

## Acknowledgements
- ROBOTIS TurtleBot3 and turtlebot3_autorace (track models, reference pipeline).
- Other sources and tools used are listed in docs/REPORT_NOTES.md as they are used.
