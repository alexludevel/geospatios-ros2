# geospatios-ros2

## Getting Started

### Prerequisites

- AirSim (UAV_Demo.zip containing `Blocks.exe`)
- PX4 v1.15.2 source code
- Micro XRCE-DDS Agent
- ROS2 (with this workspace built)

### Run Instructions

**Step 1 — Launch AirSim**

Copy `settings.json` to the AirSim configuration directory, then run the simulator:

```
UAV_Demo/Blocks.exe
```

**Step 2 — Start PX4 SITL**

Open a new terminal, navigate to your local PX4 v1.15.2 directory, and run:

```bash
make px4_sitl_default none_iris
```

**Step 3 — Start Micro XRCE-DDS Agent**

Open a new terminal and run:

```bash
MicroXRCEAgent udp4 -p 8888
```

**Step 4 — Launch ROS2 nodes**

Open a new terminal, navigate to the `geospatios-ros2/ros2` folder, and run:

```bash
source install/local_setup.sh
ros2 launch geo_insight Demo_1.launch.py
```

**Step 5 — Open the control panel**

Open a browser and go to:

```
http://local-device-ip:8888
```

Click the **Takeoff** up button to start the flight demo.
