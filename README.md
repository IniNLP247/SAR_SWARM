# Argus Panoptes
> A multi-drone SAR swarm simulation for post-disaster search and rescue.

## Roadmap

### Phase 1 — Foundation (completed) 
- [x] Docker environment with ROS2 Jazzy + Gazebo Harmonic
- [x] GitHub repository
- [x] Workspace structure (sar_simulation, sar_bringup, sar_perception)
- [x] Forest simulation world
- [x] X500 drone with downward camera

### Phase 2 — Flight Systems (completed)
- [x] Custom velocity controller (no PX4 dependency)
- [x] Interactive CLI flight control
- [x] Takeoff, loiter, landing state machine
- [x] Live camera feed bridged to ROS2

### Phase 3 — Perception
- [ ] YOLO integration on downward camera feed
- [ ] Person detection with bounding boxes
- [ ] GPS-tagged detection events
- [ ] Detection logging and visualization

### Phase 4 — Autonomy
- [ ] Automated lawnmower search pattern
- [ ] Decision making on detection (hover, alert, mark)
- [ ] Obstacle awareness
- [ ] Battery/time aware mission planning

### Phase 5 — Swarm
- [ ] Multi-drone spawning
- [ ] Sector division and assignment
- [ ] Inter-drone communication
- [ ] Coordinated sweep coverage

### Phase 6 — Realism
- [ ] Wind simulation
- [ ] Realistic weight and inertia tuning
- [ ] Battery drain modelling
- [ ] Motor failure simulation

---
**Simulation:** ROS2 Jazzy + Gazebo Harmonic  
**Detection:** RF-DETR -> YOLO26n  
**Platform:** X500 quadrotor  
**Scenario:** Forested area (later deep ocean search)

---
# Running procedure (after performing docker compose up -d --build)
- **docker compose up -d --build**
- **docker exec -it sar_drone_container /bin/bash**
- **source install/setup.bash(in both terminals before running any ros2)**                                                                               
- **ros2 launch sar_bringup forest_sim.launch.py(Terminal 1)**
- **ros2 run sar_perception movement(Terminal 2)** 
