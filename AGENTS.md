# UTAT UAS: Project Context

## Who I am
- Gavin Chen, first-year Engineering Science student at the University of Toronto.
- Member of the University of Toronto Aerospace Team (UTAT), UAS (Unmanned Aerial Systems) division, multirotor software.
- Still learning ROS 2 / PX4: explain new concepts clearly and go step by step.

## What I'm working on
- UTAT UAS software, focused on **target detection and localization**
  (finding ground targets in drone camera images and working out where they are).
- Following the UTAT-UAS wiki: https://utat-uas.github.io/wiki
  (mainly the "First Steps" pages; next up are the ROS 2 tutorials and the onboarding project).
- Related experience: a personal Python/OpenCV project
  (github.com/Glavin101/Opencv-Computer-Vision) with face detection and hand-tracking control.

## Dev environment
- Host: Windows 11 PC.
- Dev/sim environment: **Ubuntu 24.04 VM in VirtualBox**, named "UAS Ubuntu".
- Installed in the VM:
  - ROS 2 **Jazzy**
  - PX4 **1.17.0** (SITL simulation, runs headless)
  - Micro XRCE-DDS Agent (PX4 <-> ROS 2 bridge)
- QGroundControl runs on Windows and connects to the simulated drone in the VM; it can fly it.

## Important for agents
- This folder lives on **Windows** (opened in T3 Code), but ROS 2, PX4 and the simulator only exist
  **inside the Ubuntu VM**. You can read and edit code here, but you can't build or run ROS 2/PX4
  from this machine. When a change needs building or testing, give me the exact commands to run in the VM.
- Target ROS 2 Jazzy and PX4 1.17 APIs; don't assume older ROS 1 or ROS 2 Humble syntax.
