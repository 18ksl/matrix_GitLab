🧠 matrix_GitLab (staticV2)

A multi-module robotics and communication software suite integrating ROS2, motion capture bridging, high-performance computing communication, low-level UDP communication, and data analysis tools.

This repository contains a set of interoperable modules used for robotics research, motion capture integration, high-performance communication, and real-time data processing. Each module targets a specific function in robotic control, sensor integration, or communication infrastructure.

🚀 Contents
Directory	Purpose
coldet_cpp	Collision detection utilities and spatial algorithms
data_analysis	Scripts & tools for analyzing recorded robotics/experiment data
franka_ros2	ROS2 support and drivers for Franka Emika robots
hpc_comm	ROS2 package exposing HPC communication layer (RTPGHPC)
matrix-ros-2-vicon-bridge	Bridge between Vicon motion capture system and ROS2
matrix_msgs	Custom ROS2 message definitions used across modules
pico_udp_comm	UDP communication interface for Raspberry Pi Pico devices
registration_cpp	3D registration algorithms (e.g., point cloud alignment)
vicontransformpub_cpp	Publish transforms from Vicon into ROS2 TF frames
📦 Prerequisites

Before building or using this repository, ensure you have the following installed:

Ubuntu 20.04+ / 22.04+

ROS2 (Humble / Iron / later)

Colcon build tools

sudo apt update
sudo apt install python3-colcon-common-extensions


C++17 compatible compiler

System dependencies for modules (e.g., Eigen, Boost)
(Install via apt as needed)

🛠️ Building the Workspace

This repository is intended to be built as part of a ROS2 workspace.

Clone the repository

mkdir -p ~/matrix_ws/src
cd ~/matrix_ws/src
git clone https://github.com/18ksl/matrix_GitLab.git --branch staticV2


Install ROS2 and dependencies

cd ~/matrix_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y


Build with Colcon

colcon build --symlink-install


Source the workspace

source install/setup.bash

📘 Module Overviews & Usage
🔹 coldet_cpp — Collision Detection

Contains algorithms and utilities to perform collision checks between geometric primitives.

Example usage:

#include "coldet_cpp/collision.hpp"

bool collision = coldet::checkSphereBox(sphere, box);

🔹 data_analysis — Data Tools

Python and C++ scripts for analyzing logged data from experiments.

Common scripts:

plot_results.py — visualize performance/time-series

evaluate_errors.py — statistical analysis of sensor measurements

Run example:

python3 analysis_scripts/plot_results.py --input logs/data.csv

🔹 franka_ros2 — Franka ROS2 Interface

Provides ROS2 nodes and launch files to control Franka Emika robots using ROS2.

Launch example:

ros2 launch franka_ros2 franka_control.launch.py

🔹 hpc_comm — High Performance Communication

This package wraps the RTPGHPC library to expose communication primitives for ROS2.

Example:

#include "hpc_comm/hpc_comm.hpp"

auto client = std::make_shared<HpcClient>("topic");
client->send(data);

🔹 matrix-ros-2-vicon-bridge

Bridges Vicon motion capture data into ROS2 topics and TF frames.

Usage:

ros2 launch matrix-ros-2-vicon-bridge vicon_bridge.launch.py

🔹 matrix_msgs — ROS2 Message Definitions

Contains custom ROS2 message types used across modules.

Build and generate messages automatically via colcon.

🔹 pico_udp_comm — Pico UDP Communication

Lightweight UDP communication interfaces for Raspberry Pi Pico or similar MCUs.

Example (host):

./udp_server --port 8000

🔹 registration_cpp — 3D Registration

Implementations of 3D model alignment and registration (e.g., ICP).

Example:

Registration reg;
reg.align(source_cloud, target_cloud);

🔹 vicontransformpub_cpp — Vicon TF Publisher

Publishes transform frames from Vicon into the ROS2 TF tree.

Usage:

ros2 run vicontransformpub_cpp vicon_tf_pub

📦 Testing

To run any available tests:

colcon test --packages-select <package_name>


Check test results:

colcon test-result --all

📜 Contributing

We welcome contributions! If you make improvements:

Fork the repo

Create a feature branch

Commit & push changes

Open a Pull Request

Please follow the ROS2 C++ style standards and include documentation for new functionality.

📛 License

This project is licensed under the terms specified in the repository (check the LICENSE file for details).
If no license exists, you should add one (e.g., MIT, Apache-2.0) to clarify usage rights.

❓ Need Help?

For support or questions:

Open an issue in Issues

Provide clear steps to reproduce

Include expected vs actual behavior

Add logs or screenshots if relevant

✨ Roadmap (Optional)

Consider expanding with:

✅ Unit tests for data analysis
✅ Docker build for reproducible environments
✅ CI/CD integration (GitHub Actions / GitLab CI/CD)
✅ Documentation site (Doxygen/RTD)