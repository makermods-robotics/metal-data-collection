# Metal ROS 2 HDF5 Data Collection

Record Metal arm demonstrations from ROS 2 Humble topics into per-episode HDF5 files.

This recorder is designed for leader/follower teleoperation workflows. In the common one-leader/one-follower setup, the leader arm joint state is saved as the action and the follower arm joint state is saved as the observation state.

[Metal Arm](https://www.makermods.ai/metal-arm) · [Buy Metal Arm](https://www.makermods.ai/metal-arm-buy) · [Recording guide](docs/metal_ros2_one_master_slave_one_camera.md) · [MakerMods Lab](https://github.com/makermods-robotics/makermodslab) · [Discord](https://discord.gg/HpXj3ynhhF)

## Requirements

- Ubuntu 22.04 LTS
- ROS 2 Humble
- A built and sourced `metal-python-ros/metal_ros2` workspace
- Python dependencies from `conda_environment.yaml`
- `ros-humble-cv-bridge`
- `ros-humble-v4l2-camera` when recording a USB wrist camera

## Setup

Create the environment:

```bash
cd /home/makermods/data_collection
source /home/makermods/miniforge3/etc/profile.d/conda.sh
conda env create -f conda_environment.yaml
```

Install ROS camera/image bridge packages:

```bash
sudo apt install ros-humble-cv-bridge ros-humble-v4l2-camera
```

Source ROS and the Metal workspace in every terminal that runs the recorder:

```bash
source /opt/ros/humble/setup.bash
source /home/makermods/metal-python-ros/metal_ros2/install/setup.bash
source /home/makermods/miniforge3/etc/profile.d/conda.sh
conda activate metal_data_collection
```

## Start Teleoperation

In the Metal ROS 2 workspace:

```bash
cd /home/makermods/metal-python-ros/metal_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch metal_controller one_master_slave.launch.py
```

For one leader and one follower arm, the expected arm topics are:

```text
/master_arm_right/joint_states   leader arm, saved as action
/puppet_arm_right/joint_states   follower arm, saved as observation/state
```

## Start The Wrist Camera

Find the camera device:

```bash
ls -l /dev/video*
```

Start the USB camera publisher, replacing `/dev/video0` if the camera appears at a different device path:

```bash
source /opt/ros/humble/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video0 \
  -p image_size:="[640,480]" \
  -p camera_frame_id:=cam_right_wrist \
  -r image_raw:=/camera_right/color/image_raw
```

## Verify Topics

Before recording, check that the required topics are publishing:

```bash
ros2 topic list -t
ros2 topic hz /master_arm_right/joint_states
ros2 topic hz /puppet_arm_right/joint_states
ros2 topic hz /camera_right/color/image_raw
```

Expected topic types:

```text
/master_arm_right/joint_states [metal_msg/msg/ArmJointState]
/puppet_arm_right/joint_states [metal_msg/msg/ArmJointState]
/camera_right/color/image_raw [sensor_msgs/msg/Image]
```

## Record Data

Run the recorder after teleoperation and the camera publisher are running:

```bash
cd /home/makermods/data_collection
source /opt/ros/humble/setup.bash
source /home/makermods/metal-python-ros/metal_ros2/install/setup.bash
source /home/makermods/miniforge3/etc/profile.d/conda.sh
conda activate metal_data_collection
python -m scripts.record_data config_file=cfg/one_master_slave_one_camera.yaml
```

You can override task-specific settings from the command line:

```bash
python -m scripts.record_data \
  config_file=cfg/one_master_slave_one_camera.yaml \
  task_description="pick up the orange cube and place it down" \
  num_episodes=10 \
  hdf5_cfg.task_name="pick_up_orange_cube_place_down"
```

Keyboard controls:

```text
S = start current episode
E = end and save current episode
R = rerecord current episode
Q = quit
```

## Configuration

The one-leader/one-follower/one-camera config is:

```yaml
task_description: "one leader follower wrist camera test"
num_episodes: 10
save_rate: 30
skip_static_data: True

hdf5_cfg:
  dataset_dir: "data/"
  task_name: "one_master_slave_one_camera"

robotic_arm_cfg:
  collection_type: "one_master_slave"
  master_arm_right_topic: "/master_arm_right/joint_states"
  puppet_arm_right_topic: "/puppet_arm_right/joint_states"

camera_cfg:
  camera_names: ["cam_right_wrist"]
  img_right_topic: "/camera_right/color/image_raw"
```

Only include camera names whose image topics are actually publishing.

## Output Format

Each episode is written as:

```text
data/<task_name>/episode_<index>.hdf5
```

The HDF5 structure is:

```text
attrs:
  task = <task_description>

/action
/observation/state
/observation/velocity   optional
/observation/effort     optional
/observation/images/<camera_name>
```

For `one_master_slave`, `/action` is the leader arm joint position and `/observation/state` is the follower arm joint position. Images are stored as encoded JPEG bytes.

## Visualize An Episode

```bash
python -m scripts.visualize_h5_episode \
  --dataset_dir data/pick_up_orange_cube_place_down \
  --episode_idx 0
```

This writes a combined video and joint plots beside the episode file.
