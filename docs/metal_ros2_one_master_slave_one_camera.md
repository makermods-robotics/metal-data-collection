# Metal ROS 2 One Master/Slave With One Camera

This setup records one leader arm, one follower arm, and one wrist camera using the `humble` branch of `data_collection`.

## What Changed

- The branch is `humble`, so the collector uses ROS 2 `rclpy` instead of ROS 1 `rospy`.
- `utils/data_collection.py` imports `metal_msg.msg.ArmJointState`, because `metal-python-ros` publishes `metal_msg/msg/ArmJointState`.
- `cfg/one_master_slave_one_camera.yaml` contains only the streams that exist in the current hardware setup.
- `conda_environment.yaml` pins `numpy<2` and `opencv-python<4.12` for ROS Humble compatibility.

## Live Topic Mapping

These come from `metal-python-ros/metal_ros2/src/metal_controller/config/one_master_slave.yaml`.

```yaml
robotic_arm_cfg:
  collection_type: "one_master_slave"
  master_arm_right_topic: "/master_arm_right/joint_states"   # leader arm
  puppet_arm_right_topic: "/puppet_arm_right/joint_states"   # follower arm
```

The collector saves:

- `action` from `/master_arm_right/joint_states`
- `observation/state` from `/puppet_arm_right/joint_states`

## Camera Topic

The attached USB wrist camera is currently `/dev/video0`. It can be published as:

```bash
source /opt/ros/humble/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video0 \
  -p image_size:="[640,480]" \
  -p camera_frame_id:=cam_right_wrist \
  -r image_raw:=/camera_right/color/image_raw
```

Then the YAML camera section is:

```yaml
camera_cfg:
  camera_names: ["cam_right_wrist"]
  img_right_topic: "/camera_right/color/image_raw"
```

Do not include `cam_high` or `cam_left_wrist` until those camera topics are actually publishing.

## Setup Commands

One-time setup:

```bash
cd /home/makermods/data_collection
source /home/makermods/miniforge3/etc/profile.d/conda.sh
conda env create -f conda_environment.yaml
sudo apt install ros-humble-cv-bridge ros-humble-v4l2-camera
```

Every terminal that runs the collector:

```bash
cd /home/makermods/data_collection
source /home/makermods/miniforge3/etc/profile.d/conda.sh
conda activate metal_data_collection
source /opt/ros/humble/setup.bash
source /home/makermods/metal-python-ros/metal_ros2/install/setup.bash
```

## Preflight Checks

```bash
ros2 topic list -t
```

Expected topics:

```text
/master_arm_right/joint_states [metal_msg/msg/ArmJointState]
/puppet_arm_right/joint_states [metal_msg/msg/ArmJointState]
/camera_right/color/image_raw [sensor_msgs/msg/Image]
```

Check rates:

```bash
ros2 topic hz /master_arm_right/joint_states
ros2 topic hz /puppet_arm_right/joint_states
ros2 topic hz /camera_right/color/image_raw
```

## User Decisions

- `task_description`: what the demonstration is, for example `"pick up cube"`.
- `hdf5_cfg.task_name`: output folder under `data/`, for example `"pick_cube_one_camera_20260616"`.
- `num_episodes`: how many episodes to collect.
- `save_rate`: usually `30`; lower it only if camera throughput is unstable.

## Start Recording

Only run this after teleoperation and the camera publisher are already running.

```bash
cd /home/makermods/data_collection
source /home/makermods/miniforge3/etc/profile.d/conda.sh
conda activate metal_data_collection
source /opt/ros/humble/setup.bash
source /home/makermods/metal-python-ros/metal_ros2/install/setup.bash
python -m scripts.record_data config_file=cfg/one_master_slave_one_camera.yaml
```

Keyboard controls:

```text
S = start episode
E = end and save episode
R = rerecord episode
Q = quit
```
