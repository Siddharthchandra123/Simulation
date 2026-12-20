# adaptive_rover_sim (Rubicon World — ROS 2 Jazzy + Gazebo Harmonic)

Ready-to-drop replacement files with:
- Validated `adaptive_rover.urdf.xml` (`0.10 m` wheels, `mu1/mu2 = 2.0`, `DiffDrive` acceleration limits `3.5`)
- `world.sdf` and `rover_world.sdf` with all 4 required Gazebo Harmonic plugins (`Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors`) and shadows disabled for faster WSL2 real-time factor
- `launch/sim.launch.py` spawning `adaptive_rover` safely at `z = 3.0`
- `startup.sh` for clean one-command launch

## Usage
```bash
unzip -o adaptive_rover_sim_rubicon.zip -d ~/ros2_ws/src/
chmod +x ~/ros2_ws/src/adaptive_rover_sim/startup.sh
cd ~/ros2_ws/src/adaptive_rover_sim
./startup.sh
```
