# Loco-nav

## Authors
Elia Avanzolini  
Alejandro Enrique Barbi  
Alessandro Moscatelli  


## Description

This repository contains the complete codebase developed for the project of the course **Robot Planning and its Applications** at the **University of Trento (UniTN)**, Academic Year **2025/2026**.  
The project focuses on autonomous navigation and rescue planning, combining roadmap-based motion planning, combinatorial optimization, and curvature-constrained trajectory generation.

---

## Installation

The project relies on Docker to ensure a reproducible and isolated environment.

1. **Install Docker** Follow the official installation guide available at:  
   https://github.com/idra-lab/loco_nav/blob/master/install_docker_windows.md

2. **Pull the Docker image**
   ```bash
   docker pull eliaavanzolini/trento-lab-framework:v1.0-elia
   ```

3. **Install LocoNav** Follow the instructions provided in the official repository:
   https://github.com/mfocchi/loco_nav

4. **Install CasADi** Install CasADi along with the CBC solver by following the guide:
   https://github.com/casadi/casadi

If issues arise, it is recommended to use the precompiled tar package.

5. **Clone this repository and initialize submodules** 
   ```bash
   git clone --recurse-submodules <repository_url>
   ```

## Running the code

1. **Start the Docker environment** Access the Docker container using the alias:  
   ```bash
   lab_planning
   ```

2. **Launch the simulation** Start Gazebo and RViz by running:
   ```bash
   roslaunch ais-victims multiple_robots.launch
   ```

3. **Open a second terminal** 
   ```bash
   dock-other
   ```

4. **Run the planning node** 
   ```bash
   rosrun ais-victims roadmap [prm|voronoi] [brute|milp] [max_cost] <limo_velocity>
   ```

### Command Parameters

| Parameter            | Description                                   |
|----------------------|-----------------------------------------------|
| `prm` \| `voronoi`   | Roadmap generation method                     |
| `brute` \| `milp`    | Optimization strategy for victim selection    |
| `max_cost`           | Maximum allowable traversal cost (budget)     |
| `limo_velocity`      | Limo velocity during Dubins manouvers         |

5. **Visualize generated images** Open an addtional terminal and run 
   ```bash
   eog <image_name>.png 
   ```

### Generated Outputs 

| File name            | Description                                   |
|----------------------|-----------------------------------------------|
| `base.png`           | Environment with keypoints and obstacles      |
| `roadmap.png`        | Roadmap structure                             |
| `graph.png`          | High-level planning graph                     |
| `filtered_curve.png` | Smoothed curvature-constrained trajectory     |
