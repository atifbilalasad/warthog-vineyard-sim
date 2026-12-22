# Warthog vineyard simulation

A vineyard world for driving a Clearpath Warthog (W200) in Gazebo, with ROS 2
Humble and Ignition Fortress. It is a fork of
[clearpath_simulator](https://github.com/clearpathrobotics/clearpath_simulator)
(`humble` branch); the vineyard lives in `clearpath_gz`.

![Warthog at the start of an alley](docs/alley.jpg)

| | |
|---|---|
| Rows | 16, each 49 m long and 3.0 m apart |
| Vines | 1.9 m apart, posts 1.75 m high |
| Ridge | 12 cm high, 1.3 m wide, only under the vines |
| Solid for the robot | soil, ridges, posts, trunks and the core of the canopy |
| Passable | the outer leaves, so the robot can brush past them |

![The whole vineyard](docs/aerial.jpg)

## Install

You need Ubuntu 22.04 with
[ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)
and [Ignition Fortress](https://gazebosim.org/docs/fortress/install_ubuntu/).

Clone this repository into the `src` folder of a workspace:

```bash
mkdir -p ~/vineyard_ws/src && cd ~/vineyard_ws/src
git clone https://github.com/atifbilalasad/warthog-vineyard-sim.git clearpath_simulator
cd ~/vineyard_ws
source /opt/ros/humble/setup.bash
rosdep install -r --from-paths src -i -y
colcon build
```

The simulator reads the robot description from `~/clearpath/robot.yaml`. If you
don't have one, start from the example, a Warthog with an Ouster OS1 lidar:

```bash
mkdir -p ~/clearpath
cp -n src/clearpath_simulator/examples/robot.yaml ~/clearpath/
```

## Run

```bash
source ~/vineyard_ws/install/setup.bash
ros2 launch clearpath_gz simulation.launch.py world:=vineyard rviz:=true
```

The robot starts beside the vineyard. To start at the entrance of an alley,
facing down it, add `x:=8.5 y:=-28 yaw:=1.5708`.

Drive from the keyboard (needs `ros-humble-teleop-twist-keyboard`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/w200_0000/cmd_vel
```

`w200_0000` is the namespace set in `robot.yaml`. The lidar publishes on
`/w200_0000/sensors/lidar3d_0/points`.

## Change the vineyard

`worlds/vineyard.sdf` and `worlds/vineyard_assets` are generated, so don't edit
them by hand. The number of rows, spacing, plant size and ridge size are
settings at the top of
[build_vineyard.py](clearpath_gz/tools/build_vineyard.py). After changing them
(needs `numpy`, `scipy` and `pillow`):

```bash
cd ~/vineyard_ws
python3 src/clearpath_simulator/clearpath_gz/tools/build_vineyard.py
colcon build --packages-select clearpath_gz
```

Lighting, physics and sensor plugins are in
[vineyard.sdf.in](clearpath_gz/tools/vineyard.sdf.in).

## Original vine model

The full-detail model behind this world is also available:

- **Textures:** `clearpath_gz/worlds/Map #*.jpg`, in this repository.
- **Mesh:** `3d_vineyard.dae`, two vine rows with 8.5 million triangles. At
  1.4 GB it is too large for git, so it is a compressed
  [release download](https://github.com/atifbilalasad/warthog-vineyard-sim/releases/tag/vine-model-v1)
  (160 MB).

You don't need the mesh to run the simulation or change the layout. To use it
in other software, or to rebuild the lighter vine row, download it next to its
textures:

```bash
cd ~/vineyard_ws/src/clearpath_simulator/clearpath_gz/worlds
wget https://github.com/atifbilalasad/warthog-vineyard-sim/releases/download/vine-model-v1/3d_vineyard.dae.xz
unxz 3d_vineyard.dae.xz
```

Then, with [Blender](https://www.blender.org) installed (4.4 was used here):

```bash
python3 ../tools/build_vineyard.py --rebuild-row
```

## Good to know

- The flat soil is a perfect plane for the wheels. Driving on a triangle mesh
  instead makes the Warthog drift sideways by metres.
- The world name in the SDF must match the `world:=` argument, or the sensor
  topics stay empty.

## License

The simulator code is from Clearpath Robotics, under the BSD 3-Clause
[license](LICENSE).
