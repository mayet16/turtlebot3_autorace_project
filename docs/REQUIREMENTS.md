# Final project – what is requested and what is expected

Source: "Course introduction - Robotics Project.pdf" (slides 7–11, 15–25, 39–43).
No separate project brief was found on the laptop as of 23 Oct 2026.
Team: **Mayet Bekele Sharew** and **Mohamod Haroon han**. Points marked **(?)** must be
confirmed with the professors (Joaquin Rodriguez, Raphaël Duverne).

## Goal
"Demonstrate a ground robot performing tasks autonomously by perception": a TurtleBot3 Burger with
its camera and ROS 2, driving the course arena on its own.

## Part I – Autonomous driving, basic algorithm
- Lane tracking: drive between the **yellow line (left)** and the **white line (right)**.
- Based on the **ROBOTIS AutoRace Challenge**
  (emanual.robotis.com/docs/en/platform/turtlebot3/autonomous_driving/).
- The AutoRace also has missions (traffic light, intersection, construction, parking, level
  crossing, tunnel). Slide 19 shows a `traffic_sign` view, but the slides only ask for lane
  tracking. Mayet is asking the professor which missions are required. **Decision (24 Oct
  2026): we implement all six missions in simulation (T08.0–T08.8),** each one switchable by a
  parameter, so the real robot only runs the missions the arena has.
- **Our rule (25 Oct 2026): no learning in Part I.** Lane following and missions use only
  hand-written algorithms (colour, geometry, rules, template comparison). Trained models (ML/DL)
  are used only in Part II. If a mission part cannot be done well without learning, we skip it.

## Part II – Autonomous driving, advanced algorithm (our choice: **deep learning**)
Make the lane detector robust using advanced image processing, ML or DL. It must cope with
lighting changes, a different camera, and poor colour quality.
- Use **only the camera**.
- Processing runs on the **remote computer**, not on the Raspberry Pi.
- The robot must **never leave the lane**.
- Drive as fast as possible: **+1 bonus point** for the fastest and most robust TB3 (the professor
  times it).

Our approach: a **deep learning** lane detector. We train it on an existing AutoRace image dataset,
which we will first label ourselves, plus our own sim and arena images (T12–T13, later).

Alternative, Part II (bis): port the PhantomX Pincher arm to ROS 2 (ros2_control and MoveIt 2)
with a pick-and-place demo. We do not plan to do this one.

## Evaluation
| What | When | How it is judged |
|---|---|---|
| Homework (tutorials) | weeks 1–6 | done |
| **Project management** | project review every 1–2 weeks | **GitHub Project board** (Kanban: To do / In progress / Done) and progress monitoring |
| **Material** | defense | technical documentation, plus quality of the source code and media (videos, images) |
| **Oral presentation + demonstration** | **Mon 14 Dec 2026** | presentation, a commented live demo, and answers to questions |

## Rules
- Groups of **2 students**: Mayet Bekele Sharew and Mohamod Haroon han.
- Come to the lab every Monday, even without the professor. Lab hours are 8:00–18:00, with at
  least 2 students present.
- No deadline extensions without a medical justification.
- Back up everything: code and project management on GitHub, data in cloud storage.
- Acknowledge every source of inspiration (forums, papers, AI tools) in the documentation.

## Platforms (our setup)
| Stage | Machine | ROS 2 | Simulator |
|---|---|---|---|
| Development | own laptop | Jazzy | Gazebo Harmonic (AutoRace world ported, see `src/autorace_sim`) |
| Validation | lab computer | Humble (official course version) | Gazebo Classic (official `turtlebot3_autorace`) |
| Final | real TB3 Burger in the lab arena | Humble (lab PC as remote computer) | – |
