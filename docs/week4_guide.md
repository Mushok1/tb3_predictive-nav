# Week 4 Runbook — Dynamic Obstacle Detection (DBSCAN)

**Week 4 Gate:** A moving cylinder gets **one stable marker** in simulation (with static walls and fixed boxes cleanly removed).  
**Fallback:** One moving obstacle, simple distance threshold (`method:=threshold`) instead of DBSCAN.

---

## 1. Launch Detection Gate Test (Fixed Boxes + 1 Moving Cylinder)
```bash
ros2 launch tb3_predictive_nav week4_detect.launch.py scenario:=both num_obstacles:=1 mode:=patrol
```

### Verify in RViz
1. Click **Add → By topic → `/detected_obstacles/markers` → MarkerArray**
2. Optional: Also add **By topic → `/sim_obstacles/markers` → MarkerArray** (ground truth red cylinder) to visually compare overlap!
3. Confirm:
   - Static outer walls and all 4 fixed boxes produce **zero** green points / cyan markers.
   - The moving red cylinder gets **one stable cyan cylinder marker (`C0`)** tracking it smoothly as it moves.

## 2. Scale Up to 3 Moving Cylinders
```bash
ros2 launch tb3_predictive_nav week4_detect.launch.py scenario:=both num_obstacles:=3 mode:=patrol
```

## 3. Check Cluster Stream in Terminal
```bash
ros2 topic echo /detected_obstacles/json
```

## 4. Fallback (Distance Threshold)
```bash
ros2 launch tb3_predictive_nav week4_detect.launch.py scenario:=both num_obstacles:=1 method:=threshold
```
