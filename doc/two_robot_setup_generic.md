# Two-robot map merging and exploration: generic setup

What to set and what to run so that any two robots share one map and explore an
area together. All robot-specific values come from your robots. For `bunker` and
`curt` there is a [filled-in version](two_robot_exploration_setup.md).

Fill in section 2 once. Every command after it can then be pasted unchanged on
either robot. Do part A (map merging) first, with the robots driven by hand,
and go on to part B only when its checks pass.

## 1. Build

Use these commits on both robots:

| Repository | Branch | Commit |
|---|---|---|
| `scovox` | `field-experiments` | 26ad9a6 |
| `explo_planner` | `field-experiments` | f7674c1 |
| `traversability_mapping` | `ros2` | 12299ed |
| `hmr_localisation` | `field-experiments` | 5e7d28c |

**scovox**, in its container, from the scovox checkout (mounted at `/scovox`):

```bash
docker compose up -d
docker exec scovox bash -c 'source /opt/ros/jazzy/setup.bash && cd /scovox \
  && colcon build --packages-up-to scovox_mapping --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

If the robot already has a container that runs scovox, use that one and change
the paths below that start with `/scovox`. The image here needs the NVIDIA
runtime and is for x86 computers. On an arm64 computer such as a Jetson, first
change `FROM osrf/ros:jazzy-desktop` in `docker/Dockerfile` to
`FROM ros:jazzy-perception`.

**explo_planner**, on top of scovox, as in the
[user manual](../ws/src/explo_planner/docs/user_manual.md#4-before-field-day)
§4 step 1.

**nav2 and traversability_mapping**: install `ros-jazzy-navigation2`,
`ros-jazzy-nav2-bringup` and `ros-jazzy-topic-tools` where you run them, and
build traversability_mapping and explo_planner there.

**hmr_localisation**, if you use it, as in its
[README](../ws/src/hmr_localisation/README.md).

## 2. What to set

### Per robot: `robot.env`

Pick one folder on each robot for the files below and the planner's output,
on the robot's disk and mounted into the scovox container, so nothing is lost
when the container is removed. Below it is `<field folder>`, the path inside
the container. Save this file there as `robot.env`.

```bash
export ROBOT="<this robot's name>"          # a lowercase letter, then letters, digits or _
export OTHER="<the other robot's name>"
export CLOUD="<LiDAR cloud topic>"
export LIDAR="<LiDAR frame>"
export IMU="<IMU topic>"
export BODY="<body frame>"
export ODOM="<odometry frame>"
export DESKEW="<on or off>"
export DESKEW_REF="<0.0 or 0.5>"
export MIN_RANGE="<metres>"
export SPEED="<metres per second>"
export OTHER_POSE="<the other robot's pose topic>"
export NAV2_PARAMS="<path to this robot's nav2 params file>"
export FIELD="<field folder>"
# Only with hmr_localisation (A0):
export LOC_CONFIG="<config file in hmr_localisation/config/>"
export START_X="<m>" START_Y="<m>" START_Z="<m>" START_YAW="<degrees>"
```

Numbers need a decimal point (`1.0`, not `1`), or the node stops at startup.
The same holds in `area.yaml` below.

| Value | It must be | Find it with |
|---|---|---|
| `ROBOT`, `OTHER` | Your choice, different on the two robots. The name that comes first alphabetically has right of way. | |
| `CLOUD` | The LiDAR driver's own cloud, not a filtered copy. | `ros2 topic list -t \| grep PointCloud2` |
| `LIDAR` | The cloud's frame. A wrong one gives no error, only an empty traversability map. | `ros2 topic echo --once --field header.frame_id $CLOUD` |
| `IMU` | An IMU fixed to the robot, with its frame in TF. | `ros2 topic list -t \| grep Imu` |
| `BODY` | The robot's body frame, with the LiDAR and IMU frames below it. | `ros2 run tf2_tools view_frames` |
| `ODOM` | The frame between `map` and `BODY`. With hmr_localisation (A0) you choose it. Use the same name in this robot's nav2 params. | `view_frames` |
| `DESKEW` | `on` if the cloud has a per-point time field (`t`, `time`, `time_stamp` or `timestamp`), otherwise `off`. | `ros2 topic echo --once --field fields $CLOUD` |
| `DESKEW_REF` | `0.5` if the localiser matches raw scans, `0.0` if it deskews them first. | Your localiser's config. In hmr_localisation, `use_continuous_time_deskew` `false`, or not there, means `0.5`. |
| `MIN_RANGE` | More than the distance from the LiDAR to the farthest part of the robot it sees, so the robot does not map itself. | A tape measure |
| `SPEED` | The robot's average speed when nav2 drives it. It sizes the time allowed per goal. | A timed drive |
| `OTHER_POSE` | The other robot's pose: `PoseWithCovarianceStamped` in `map`. With A0 it is `/<other robot>/pcl_pose`. | `ros2 topic list -t \| grep PoseWithCovarianceStamped`, on the other robot |
| `NAV2_PARAMS` | A copy of this robot's own nav2 params file. B2 lists what it must contain. | |
| `LOC_CONFIG` | A localiser config for your LiDAR. Copy the closest one in `hmr_localisation/config/`, and check `map_path` (the prior map), `scan_channel_count` and `ndt_num_threads` in it. The comments in the file explain each. | |
| `START_…` | Where the robot starts in `map`, to within about 1 m and 20°. | The prior map in RViz |

The traversability map also needs a `ring` field in the cloud, of type uint16
(`datatype` 4) and below 128. Check it in the `fields` output. Without it that
map stays nearly empty.

### Same on both robots: `area.yaml`

Save as `area.yaml` in the field folder. It must be identical on both robots.

```yaml
/**:
  ros__parameters:
    exploitation_enabled: false      # explore only, no target trees
    max_steps: 1000                  # so the step budget does not end the run
    done_unknown_fraction: 0.05      # finished when less than 5 % is unknown
    done_min_consecutive_steps: 3    # ... three steps in a row
    rendezvous_max_wait_sec: 600.0   # a robot out of contact waits at home this long (s)
    rendezvous_finish_at_home: true  # drive back to the start pose when done
    output_csv: "<field folder>/explo_{robot}_{stamp}.csv"
    # The area to explore: a rectangle in map, which may be rotated.
    roi_yaw_deg: <degrees>           # direction of its x side, from map +x
    roi_origin_x: <m>                # the corner it starts from, in map
    roi_origin_y: <m>
    roi_min_x: 0.0                   # its edges, measured from that corner (m)
    roi_max_x: <length>
    roi_min_y: 0.0
    roi_max_y: <width>
```

To fill it in, open the prior map in RViz with the fixed frame `map`. With
Publish Point, click two corners A and B along one side, chosen so that the
area lies to the left when looking from A to B. Read each with
`ros2 topic echo /clicked_point`. Then:

- `roi_origin_x`, `roi_origin_y`: A.
- `roi_yaw_deg`: the direction from A to B, atan2(yB − yA, xB − xA), in degrees.
- `roi_max_x`: the distance from A to B. `roi_max_y`: the area's width.

The planner prints the area's extent in `map` at startup (B4). Keep the area to
ground the robots can see: ground no robot can see stays unknown, and the run
does not finish. See [How a run ends](#how-a-run-ends).

### Both robots together

- **Names.** No topic or frame name may be on both robots, except `map`.
  - Topics: with both running, `ros2 topic info <topic>` must show
    `Publisher count: 1` for each cloud, IMU and pose topic.
  - Frames: run `view_frames` on each robot with the other robot switched off,
    and compare the two lists. Only `map` may be on both. With both robots on,
    `view_frames` cannot show a clash.
  - Rename a clash where it is made, on one robot, and change that robot's
    `robot.env` to match.
- **Map.** Both localisers use the same prior map, so `map` is the same place
  for both.
- **Network.** Same subnet, same `ROS_DOMAIN_ID`. The `hmr_localisation`
  container is fixed to 0.
- **Clocks.** Synchronised to within 50 ms (chrony).

### If a bridge links the robots instead

The steps below put both robots on one network, so every topic is seen on
both. A bridge that copies only some topics between the robots works too. It
copies these three, in both directions, and nothing else:

| Topic | Type | Sent by | Read by the other robot's | For |
|---|---|---|---|---|
| `/<robot>/scovox_node/scovox_bin` | `scovox_msgs/msg/ScovoxMapBinary` | mapper | merger | the merged map |
| `/exploration/intents` | `explo_planner_msgs/msg/RobotIntent` | planner | planner | the goal each robot has claimed, where it is, and whether it has finished |
| `/<robot>/pcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | localiser | planner | stopping for the other robot |

How the bridge copies them:

- **Map updates:** reliable, queue 50, none dropped. The mapper sends only
  what changed, and a full copy only when something new subscribes to it. Here
  that is the bridge, not the other robot's merger. So start the bridge on both
  robots after A2 and before A3. If a merger restarts later, wait until it is
  up, then restart the bridge on one robot at a time, with both robots standing
  still. Otherwise that merger never gets the other robot's earlier map. Check:
  `src_voxels` in the merger's `dscovox_diag` line is about the same on both
  robots.
- **`/exploration/intents`:** reliable, queue 8. Both robots use this name, so
  the bridge must not send back what it published itself: forward only
  messages whose `robot_id` is this robot, or have the bridge ignore its own
  publications. Otherwise the other robot's messages come back and loop, and
  its old claims never expire. Check, with both planners exploring:
  `ros2 topic hz /exploration/intents` shows about 2 Hz on each robot, one
  message a second from each planner. A rate that keeps climbing is a loop.
- **Pose:** reliable, queue 5, as the planner subscribes that way. Frame `map`.

The bridge gives the other robot's topics the names in the table, which the
steps below use. If a localiser publishes `/pcl_pose`, the bridge passes it on
as `/<robot>/pcl_pose`.

Everything else stays on its own robot, so the two robots may share other
names, and the Names checks above are not needed. This only holds if nothing
but the bridge links the robots:

- Leave `SUBNET` out wherever a step sets it: section 3 and A0. The containers
  then hear only their own robot. Where a check below names `SUBNET`, look at
  the bridge instead.
- Start every ROS program outside those containers, such as the LiDAR driver
  and nav2, with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Without it they
  reach the whole network.
- Check, with both robots on:
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ros2 node list --no-daemon` lists none
  of the other robot's nodes, and no node twice.

Keep A1 and A3 as they are. The merger places each robot's map by the first
pose it receives from that robot, and A1 keeps that pose fixed for the whole
run.

If a robot keeps its own launches in place of B1 and B2, the planner file in B3
must name that robot's ground map: `planning_map_topic: "<topic>"`, under
`ros__parameters:`. nav2 must still run under the robot's name:
`ros2 action list` shows `/$ROBOT/navigate_to_pose`.

## 3. Every terminal

Start each terminal below like this, from the scovox checkout. Without
`SUBNET` the container hears only its own robot.

```bash
docker compose exec -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET scovox bash
source /scovox/install/setup.bash
source /tmp/explo_ws/install/setup.bash    # where the user manual builds explo_planner
source <field folder>/robot.env
```

nav2 and the traversability map (B1, B2) need the packages from section 1. If
they run outside this container, source their workspace and a copy of
`robot.env` there instead.

## Part A: map merging

On **each** robot, one terminal per step, in this order.

**A0. Localiser.** Any localiser works if it:

- publishes `map` → `$ODOM` on `/tf`, and something publishes `$ODOM` →
  `$BODY`;
- publishes its pose on a topic no other robot uses: the other robot's
  `OTHER_POSE`;
- is started with `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, so the other robot
  hears it.

With hmr_localisation, start it in its own container. Copy `robot.env` into the
hmr_localisation checkout (`/ws` in the container) and open three terminals:

```bash
docker compose exec -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ros bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && source /ws/robot.env
```

1. Odometry, `$ODOM` → `$BODY`, from the localiser's pose and the IMU:

   ```bash
   sed -e 's|^ekf_filter_node:|/**:|' \
     -e "s|^\( *odom_frame:\).*|\1 $ODOM|" -e "s|^\( *world_frame:\).*|\1 $ODOM|" \
     -e "s|^\( *base_link_frame:\).*|\1 $BODY|" -e "s|^\( *imu0:\).*|\1 $IMU|" \
     -e "s|^\( *pose0:\).*|\1 /$ROBOT/pcl_pose_odom|" \
     /ws/config/ekf_odom.yaml > /tmp/ekf_$ROBOT.yaml
   python3 /ws/scripts/ndt_pose_relay.py --ros-args -r __ns:=/$ROBOT \
     -p input_topic:=/$ROBOT/pcl_pose -p output_topic:=/$ROBOT/pcl_pose_odom \
     -p output_frame:=$ODOM &          # runs in the background; stop it with kill %1
   ros2 run robot_localization ekf_node --ros-args \
     -r __ns:=/$ROBOT -r __node:=ekf_filter_node --params-file /tmp/ekf_$ROBOT.yaml
   ```

2. The localiser, which publishes `map` → `$ODOM` and `/$ROBOT/pcl_pose` (the
   other robot's `OTHER_POSE`):

   ```bash
   QZ=$(python3 -c "import math; print('%.6f' % math.sin(math.radians($START_YAW) / 2))")
   QW=$(python3 -c "import math; print('%.6f' % math.cos(math.radians($START_YAW) / 2))")
   ros2 run lidar_localization_ros2 lidar_localization_node --ros-args \
     -r __ns:=/$ROBOT -r __node:=lidar_localization \
     --params-file /ws/config/$LOC_CONFIG \
     -r cloud:=$CLOUD -r imu:=$IMU \
     -p odom_frame_id:=$ODOM -p base_frame_id:=$BODY \
     -p initial_pose_x:=$START_X -p initial_pose_y:=$START_Y -p initial_pose_z:=$START_Z \
     -p initial_pose_qz:=$QZ -p initial_pose_qw:=$QW
   ```

3. Load the map, then start it. Terminal 2 prints `Activating end`:

   ```bash
   ros2 lifecycle set /$ROBOT/lidar_localization configure
   ros2 lifecycle set /$ROBOT/lidar_localization activate
   ```

Check `ros2 run tf2_ros tf2_echo map $BODY`: within 0.5 m of where the robot
stands, and steady while it is parked. Only one node may publish `$ODOM` →
`$BODY`. If the robot's base driver does too, turn that off in the driver.

**A1. Map key frame**, in the `scovox` container, as are the steps after it.
The merger tells the two robots' maps apart by it.

```bash
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id ${ROBOT}_map
```

**A2. Merger.**

```bash
ros2 run scovox_mapping dscovox_mapping_node --ros-args \
  -r __ns:=/$ROBOT -r __node:=dscovox_node \
  -p "input_topics:=['/$ROBOT/scovox_node/scovox_bin','/$OTHER/scovox_node/scovox_bin']" \
  -p map_frame:=map -p pointcloud_min_interval_s:=0.5
```

**A3. Mapper.** Keep the quotes around `$DESKEW`: a bare `on` or `off` is read
as true/false and the mapper stops at startup.

```bash
ros2 run scovox_mapping scovox_mapping_node --ros-args \
  -r __ns:=/$ROBOT -r __node:=scovox_node \
  --params-file $(ros2 pkg prefix scovox_mapping)/share/scovox_mapping/config/bunker_jetson.yaml \
  -p integration_frame:=${ROBOT}_map \
  -p input_pointcloud_topic:=$CLOUD -p base_frame:=$BODY \
  -p "deskew_mode:='$DESKEW'" -p imu_topic:=$IMU \
  -p deskew_ref_frac:=$DESKEW_REF -p min_range:=$MIN_RANGE
```

`bunker_jetson.yaml` holds the map settings, which must be the same on both
robots. Its topics and frames are replaced by the values above. Do not load
`dscovox_params.yaml` or `scovox_robot_share.yaml`: they cut the map to a fixed
height band, which does not suit sloping ground.

**A4. Check.** Drive both robots by hand for a minute, then on each robot:

| Check | Expect | If not |
|---|---|---|
| Merger console | `… joined the fused map (now 2 sources)` | Still 1 source: check the next row. If the updates arrive, the merger's warnings say why it drops them: usually different scovox builds or map settings. |
| `ros2 topic hz /$OTHER/scovox_node/scovox_bin` | about 2 Hz while that robot moves | The other mapper is not running, a `robot.env` has the wrong name, or the network does not reach it (`SUBNET`). |
| `ros2 topic hz $OTHER_POSE` | a steady rate | Wrong topic, or the other localiser was started without `SUBNET`. |
| `ros2 run tf2_ros tf2_echo ${ROBOT}_map $BODY` | a pose | No map without it. Check the localiser and A1. |
| Mapper console | no repeated `no exact-stamp TF … using Time(0) (stale pose)` | The pose arrives too late for the scan, which smears the map. |
| RViz, `/<robot>/dscovox_node/pointcloud` | the ground both robots covered, lined up, and still lined up after a few minutes of driving | Two offset copies: one localiser is wrong. A trail along a robot's path: raise its `MIN_RANGE`. |

More checks: [two-robot mapping](../ws/src/scovox/docs/multi_robot_mapping.md#5-check) §5.

## Part B: two-robot exploration

Leave part A running. Put both robots inside the area, in radio range of each
other. A robot that finishes drives back to where it started, so keep that spot
clear.

**B1. Traversability map**, on each robot. The planner does not start without
it.

```bash
ros2 launch explo_planner traversability_map.launch.py namespace:=$ROBOT \
  input_cloud_topic:=$CLOUD base_frame:=$BODY lidar_frame:=$LIDAR
```

Its shipped config takes ring 0 to be the LiDAR's lowest beam. If yours is
numbered the other way, see
[field setup](../ws/src/explo_planner/docs/field_setup.md#traversability-map-keeps-goals-out-of-bushes),
"Traversability map".

On a Jetson, feed it a 5 Hz copy of the cloud (`7.0` gives 5 Hz from a 10 Hz
cloud), and leave the mapper on the full cloud:

```bash
ros2 run topic_tools throttle messages $CLOUD 7.0 ${CLOUD}_5hz
# then launch with input_cloud_topic:=${CLOUD}_5hz
```

**B2. nav2**, on each robot, in place of your usual nav2 launch:

```bash
ros2 launch explo_planner nav2_namespaced.launch.py namespace:=$ROBOT \
  params_file:=$NAV2_PARAMS
```

Keep the robot's own tuning. `$NAV2_PARAMS` must have:

| nav2 setting | Value |
|---|---|
| `xy_goal_tolerance`, `yaw_goal_tolerance` | Below 0.4 each. The planner counts a goal as reached within 0.4 m and 0.4 rad. |
| `robot_base_frame` | `BODY` |
| `global_frame` of the local costmap | `ODOM` |
| `odom_topic` | This robot's odometry, a topic the other robot does not publish. With A0: `/$ROBOT/odometry/filtered`. |
| Global costmap | `global_frame` `map`, and large enough to hold every goal in the area: nav2 refuses goals outside it. |
| `map_topic` of the costmaps' static layer | `/occupancy_map_local`, the map from B1. The launch adds the robot's name. |

More: [nav2_config.md](../ws/src/explo_planner/docs/nav2_config.md).

**B3. Planner**, on each robot, ready to e-stop. The robot starts driving on
its own.

```bash
cat > $FIELD/planner_$ROBOT.yaml <<END
/$ROBOT/explo_planner:
  ros__parameters:
    robot_name: "$ROBOT"
    base_frame: "$BODY"
    nav_speed_estimate_mps: $SPEED
    rendezvous_expected_peers: 1
    targets_topic: "/exploration/targets/$ROBOT"
    planning_map_topic: "/$ROBOT/occupancy_map_local"
    proximity_peer_pose_topics: ["$OTHER:$OTHER_POSE"]
END
CFG=$(ros2 pkg prefix explo_planner)/share/explo_planner/config
ros2 run explo_planner explo_planner_node --ros-args -r __ns:=/$ROBOT \
  --params-file $CFG/shared_params.yaml \
  --params-file $CFG/exploration_real_robot.yaml \
  --params-file $FIELD/area.yaml \
  --params-file $FIELD/planner_$ROBOT.yaml
```

Keep the files in this order. The settings for this robot go under its own name
(`/$ROBOT/explo_planner:`): there they win over the shipped files, which
neither `-p` nor a `/**:` block does. `exploration_real_robot.yaml` also holds
timeouts measured on our robots. To size them for yours, see
[real_robot_tuning.md](../ws/src/explo_planner/docs/real_robot_tuning.md).

**B4. Check the startup lines**, on each robot:

| Line | If it is missing or different |
|---|---|
| `EIG exploration planner ready: max_steps=1000 frame=map base=<BODY> …` | Wrong `max_steps`: `area.yaml` was not loaded. Wrong `base`: `planner_<robot>.yaml` was not loaded, or `ROBOT` is wrong. |
| `ROI: …` | The area differs from `area.yaml`. It must match on both robots. |
| `Proximity stop: tracking peer '<other>' via <topic>` | `OTHER_POSE` is not set. |
| no repeated `… peer pose topic(s) configured but nothing received …` | The other robot's pose does not arrive. See the `$OTHER_POSE` check in A4. |
| no `Rendezvous inactive …` | `-r __ns:=/$ROBOT` is missing. |
| no `First pose … is OUTSIDE the ROI` | The robot is outside the area, or its localiser is wrong. |
| `Waiting to start: map=… pose=… planning_map=…` stops after a few seconds | The item at 0 is missing: `map` is part A, `pose` is the localiser or `BODY`, `planning_map` is B1. |

**While it runs:**

- `ros2 topic echo /exploration/intents` must show both robots. If not, they
  do not share goals and may pick the same one.
- The robot whose name comes later alphabetically stops when the other moves
  within 5 m of it, and goes on once the other is past 6 m or parked. This is
  coordination, not a safety stop: keep someone on the e-stop.
- Progress is in the CSV, in the rows with `row_type` `step`.

### How a run ends

A robot finishes when less than 5 % of the area is unknown, three steps in a
row. A spot counts as known once the joint map has anything there, at any
height. Follow `unknown_fraction` in the CSV. Also set a time limit and stop
the robots by hand when it is reached.

After the first run, look at where `unknown_fraction` levelled off. If it
stayed above 0.05, the area takes in ground no robot can see: set
`done_unknown_fraction` about 0.02 above that level on both robots, or make the
area smaller.

A robot that finishes drives back to its start pose and logs
`Exploration finished; idling (done_action=idle)`. If it has lost contact with
the other, it waits there for up to 10 minutes first.

**To stop.** Ctrl-C on the planner does **not** stop the robot: nav2 still
drives to the last goal. E-stop if it is urgent. Otherwise stop the planner,
then cancel the goal:

```bash
ros2 service call /$ROBOT/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal
```

Copy the planner CSV from the field folder on each robot after the
run. Other problems: the
[user manual](../ws/src/explo_planner/docs/user_manual.md#10-troubleshooting) §10.
