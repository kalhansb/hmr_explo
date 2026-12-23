# Two-robot map merging and exploration: setup

What to set and what to run so that `bunker` and `curt` share one map and
explore an area together. Section 2 holds a starting value for every setting.
Check them on the robots and correct what differs; every command after it can
then be pasted unchanged on either robot. Do part A (map merging) first, with
the robots driven by hand, and go on to part B only when its checks pass.

For the runs with target trees, set up parts A and B as here, then use the
[tree inspection setup](tree_inspection_experiment_setup.md).

## 1. Build

Use these commits on both robots. A fresh clone of `hmr_explo` with its
submodules gives them, except `traversability_mapping`: check that one out by
hand.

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

If a robot's onboard computer already has a container that runs scovox and the
planner, as `bunker`'s did in October, use that one and only update the code in
it. Where its folders differ, change the paths in this sheet that start with
`/scovox`.

Build the image above only on a computer without one. It needs the NVIDIA
runtime and is made for x86 computers. An NVIDIA Jetson has an arm64 processor:
there, first change `FROM osrf/ros:jazzy-desktop` in `docker/Dockerfile` to
`FROM ros:jazzy-perception`, which has no RViz. We have not built that version.

**explo_planner**, on top of scovox, as in the
[user manual](../ws/src/explo_planner/docs/user_manual.md#4-before-field-day)
§4 step 1. Rebuild it after every scovox build. It is lost when the container is
recreated, so check it is there on the day.

**nav2 and traversability_mapping** are not in that image. Where you run them,
install `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup` and
`ros-jazzy-topic-tools`, and build traversability_mapping and explo_planner,
which holds their launch files.

**hmr_localisation**, in its own container, as in its
[README](../ws/src/hmr_localisation/README.md). The ground-truth map comes with
the repository.

## 2. What to set

### Per robot: `robot.env`

Pick one folder on each robot for the files below and the planner's output,
on the robot's disk and mounted into the scovox container, so nothing is lost
when the container is removed. Below it is `<field folder>`, the path inside
the container. Save this file there as `robot.env`.

On `bunker`:

```bash
export FIELD="<field folder>"
export ROBOT="bunker"                # this robot
export OTHER="curt"                  # the other one
export CLOUD="/hesai/points"
export LIDAR="hesai_lidar"
export IMU="/imu/data"
export BODY="base_link"
export ODOM="odom"
export DESKEW="on"
export DESKEW_REF="0.5"
export MIN_RANGE="1.0"               # metres
export LOC_CONFIG="gt_ouster_ndt_tree_bunker_jetson.yaml"
export START_X="7.82"                # start pose in map: metres, degrees
export START_Y="-4.11"
export START_Z="-1.17"
export START_YAW="117.5"
export OTHER_POSE="/curt/pcl_pose"   # the OTHER robot's pose topic
export NAV2_PARAMS="$FIELD/nav2_bunker.yaml"
```

On `curt`:

```bash
export FIELD="<field folder>"
export ROBOT="curt"
export OTHER="bunker"
export CLOUD="/ouster/points"
export LIDAR="os_lidar"
export IMU="/curt/imu/data"
export BODY="base_link_curt"
export ODOM="odom_curt"
export DESKEW="on"
export DESKEW_REF="0.5"
export MIN_RANGE="1.0"
export LOC_CONFIG="gt_ouster_ndt_tree_realtime.yaml"
export START_X="3.0"
export START_Y="0.0"
export START_Z="-0.7"
export START_YAW="13.0"
export OTHER_POSE="/bunker/pcl_pose"
export NAV2_PARAMS="$FIELD/nav2_curt.yaml"
```

Numbers keep their decimal point (`1.0`, not `1`), or the node stops at startup.

The topics and frames are from the robots' July recordings, and `bunker`'s also
from its October runs. `curt`'s are the older ones, so check those first:

| Value | It must be | Check it with |
|---|---|---|
| `CLOUD` | The LiDAR driver's own cloud, not a filtered copy. | `ros2 topic list -t \| grep PointCloud2` |
| `LIDAR` | The cloud's frame. A wrong one gives no error, only an empty traversability map. | `ros2 topic echo --once --field header.frame_id $CLOUD` |
| `IMU` | An IMU fixed to the robot, with its frame in TF. | `ros2 topic list -t \| grep Imu` |
| `BODY` | The robot's body frame, with the LiDAR and IMU frames below it. | `ros2 run tf2_tools view_frames` |
| `ODOM` | The odometry frame, which A0 publishes. A different name on each robot. Use the same name in that robot's nav2 params. | `view_frames`, after A0 |
| `DESKEW` | `on` if the cloud has a per-point time field (`t`, `time`, `time_stamp` or `timestamp`), otherwise `off`. | `ros2 topic echo --once --field fields $CLOUD` |
| `DESKEW_REF` | `0.5` if the localiser matches raw scans, as both configs do. `0.0` if it deskews them first. | `use_continuous_time_deskew` in the localiser's config: `false`, or not there, means `0.5` |
| `MIN_RANGE` | More than the distance from the LiDAR to the farthest part of the robot it sees, so the robot does not map itself. Under 1 m on both robots, by their models. | A tape measure, if anything has been mounted since |
| `LOC_CONFIG` | The localiser config for this LiDAR. Both files are in `hmr_localisation/config/`. | |
| `START_…` | Where the robot starts, to within 1 m and 20°. Both robots drove there in July, and the two spots are 6 m apart inside the area. Any other clear spot works too. | Stand the robot there; A0 checks it |
| `OTHER_POSE` | The other robot's `PoseWithCovarianceStamped` in `map`. A0 gives it this name. | `ros2 topic info $OTHER_POSE` |
| `NAV2_PARAMS` | A copy of this robot's own nav2 params file. B2 lists the values in it that matter here. | |

The traversability map also needs a `ring` field in the cloud, of type uint16
(`datatype` 4) and below 128. Check it in the `fields` output above. Without it
that map stays nearly empty.

### Same on both robots: `area.yaml`

Save as `area.yaml` in the field folder. It must be identical on both robots.

```yaml
/**:
  ros__parameters:
    exploitation_enabled: false      # explore only, no target trees
    max_steps: 1000                  # so the step budget does not end the run
    done_unknown_fraction: 0.10      # finished when less than 10 % is unknown
    done_min_consecutive_steps: 3    # ... three steps in a row
    rendezvous_max_wait_sec: 600.0   # a robot out of contact waits at home this long (s)
    rendezvous_finish_at_home: true  # drive back to the start pose when done
    output_csv: "<field folder>/explo_{robot}_{stamp}.csv"
    # The area to explore: a rectangle, which may be rotated.
    roi_yaw_deg: 25.75               # its rotation from map +x
    roi_origin_x: -40.30             # where its own (0, 0) is in map
    roi_origin_y: -31.54
    roi_min_x: 0.0                   # its edges, measured from that (0, 0) (m)
    roi_max_x: 100.0
    roi_min_y: 0.0
    roi_max_y: 25.0
```

The seven `roi_` values are the ones shipped for the `gt_map` site: a
100 × 25 m block. To work a smaller part of it, change only the last four. For
example, `roi_min_x: 15.0` leaves out the open ground at the uphill end. Both
target trees stay inside.

`done_unknown_fraction` is the value to watch on the first run. The
ground-truth map has nothing in about 8 % of this area, most of it one patch at
the uphill end. If the robots cannot see that patch either, the planner's own
default of 0.05 would never be reached, so we start at 0.10. [How a run
ends](#how-a-run-ends) says how to correct it.

The planner's other settings have values for these two robots in the files that
B3 loads: speeds, timeouts, a 5 m stop and 6 m resume distance between the
robots, and 1 m of clearance around obstacles. Leave them for the first run.

### Both robots together

- **Names.** No topic or frame name may be on both robots, except `map`. The
  values above keep them apart. Check once:
  - Topics: with both running, `ros2 topic info <topic>` must show
    `Publisher count: 1` for each cloud, IMU and localiser pose topic.
  - Frames: run `view_frames` on each robot with the other robot switched off,
    and compare the two lists. Only `map` may be on both. With both robots on,
    `view_frames` cannot show a clash.
  - Rename a clash where it is made, on one robot, and change that robot's
    `robot.env` to match.
- **Map.** Both localisers use the same ground-truth map, so `map` is the same
  place for both.
- **Network.** Same subnet. Leave `ROS_DOMAIN_ID` at 0: the
  `hmr_localisation` container is fixed to it.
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

If nav2 and the traversability map run outside this container, source that
workspace and a copy of `robot.env` there instead.

## Part A: map merging

On **each** robot, one terminal per step, in this order.

**A0. Localiser.** It runs in the `hmr_localisation` container. Copy `robot.env`
into that checkout, which is `/ws` in the container, and open three terminals
from there:

```bash
docker compose exec -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ros bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && source /ws/robot.env
```

1. Odometry. It smooths the localiser's pose with the IMU and publishes
   `$ODOM` → `$BODY`:

   ```bash
   sed -e 's|^ekf_filter_node:|/**:|' \
     -e "s|^\( *odom_frame:\).*|\1 $ODOM|" -e "s|^\( *world_frame:\).*|\1 $ODOM|" \
     -e "s|^\( *base_link_frame:\).*|\1 $BODY|" -e "s|^\( *imu0:\).*|\1 $IMU|" \
     -e "s|^\( *pose0:\).*|\1 /$ROBOT/pcl_pose_odom|" \
     /ws/config/ekf_odom.yaml > /tmp/ekf_$ROBOT.yaml
   python3 /ws/scripts/ndt_pose_relay.py --ros-args -r __ns:=/$ROBOT \
     -p input_topic:=/$ROBOT/pcl_pose -p output_topic:=/$ROBOT/pcl_pose_odom \
     -p output_frame:=$ODOM &
   ros2 run robot_localization ekf_node --ros-args \
     -r __ns:=/$ROBOT -r __node:=ekf_filter_node --params-file /tmp/ekf_$ROBOT.yaml
   ```

2. The localiser, which publishes `map` → `$ODOM` and `/$ROBOT/pcl_pose`:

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

3. Load the map, then start it. Terminal 2 prints `Activating end` when it is
   running:

   ```bash
   ros2 lifecycle set /$ROBOT/lidar_localization configure
   ros2 lifecycle set /$ROBOT/lidar_localization activate
   ```

Then check `ros2 run tf2_ros tf2_echo map $BODY`: within 0.5 m of where the robot
stands, and steady while it is parked. If it is off, correct `START_…` and
restart.

- Step 2 follows how we run the localiser on recordings of both robots. Step 1
  is new in this form and has not been run on a robot. If your localiser
  already runs on the robot another way, keep that, start it with `SUBNET`, and
  put its names in `ODOM`, `BODY` and the other robot's `OTHER_POSE`.
- Only step 1 may publish `$ODOM` → `$BODY`. If the robot's base driver does so
  too, turn that off in the driver, or the pose jumps between the two.
- Do not use `run_localization_live.sh`. Its topics, frames and LiDAR mounting
  are those of one particular robot, and its names would clash.

**A1. Map key frame**, in the `scovox` container, as are the steps after it.
The merger tells the two robots' maps apart by it.

```bash
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id ${ROBOT}_map
```

**A2. Merger.**

```bash
ros2 run scovox_mapping dscovox_mapping_node --ros-args \
  -r __ns:=/$ROBOT -r __node:=dscovox_node \
  -p "input_topics:=['/bunker/scovox_node/scovox_bin','/curt/scovox_node/scovox_bin']" \
  -p map_frame:=map -p pointcloud_min_interval_s:=0.5
```

**A3. Mapper.** The quotes around `$DESKEW` are needed: a bare `on` or `off`
is read as true/false and the mapper stops at startup.

```bash
ros2 run scovox_mapping scovox_mapping_node --ros-args \
  -r __ns:=/$ROBOT -r __node:=scovox_node \
  --params-file $(ros2 pkg prefix scovox_mapping)/share/scovox_mapping/config/bunker_jetson.yaml \
  -p integration_frame:=${ROBOT}_map \
  -p input_pointcloud_topic:=$CLOUD -p base_frame:=$BODY \
  -p "deskew_mode:='$DESKEW'" -p imu_topic:=$IMU \
  -p deskew_ref_frac:=$DESKEW_REF -p min_range:=$MIN_RANGE
```

Use `bunker_jetson.yaml` on `curt` too: the map settings must match. Do not
load `dscovox_params.yaml` or `scovox_robot_share.yaml`. They cut the map to a
fixed height band, which does not suit sloping ground.

**A4. Check.** Drive both robots by hand for a minute, then on each robot:

| Check | Expect | If not |
|---|---|---|
| Merger console | `… joined the fused map (now 2 sources)`, then `dscovox_diag: sources=2 …` | Still 1 source: look at the next row. If the updates do arrive, the merger is dropping them, and its warnings say why. Usually the robots have different scovox builds or different map settings. |
| `ros2 topic hz /$OTHER/scovox_node/scovox_bin` | about 2 Hz while that robot moves | The other robot's mapper is not running, `ROBOT` is wrong in a `robot.env`, or the network does not reach it: check `SUBNET` on both. |
| `ros2 topic hz $OTHER_POSE` | a steady rate | Wrong topic name, or the other robot's localiser was started without `SUBNET`. |
| `ros2 run tf2_ros tf2_echo ${ROBOT}_map $BODY` | a pose | Without it there is no map. Check the localiser and A1. |
| Mapper console | no repeated `no exact-stamp TF … using Time(0) (stale pose)` | The localiser's pose comes too late for the scan. The scan is put at the last known pose, which smears the map. |
| RViz, `/<robot>/dscovox_node/pointcloud` | the ground both robots covered, lined up, and still lined up after a few minutes of driving | Two offset copies: one localiser is wrong. A trail along a robot's path: raise its `MIN_RANGE`. |

More checks: [two-robot mapping](../ws/src/scovox/docs/multi_robot_mapping.md#5-check) §5.

## Part B: two-robot exploration

Leave part A running. Put both robots inside the area, within radio range of
each other. A robot that finishes by itself drives back to where it started, so
keep that spot clear.

**B1. Traversability map**, on each robot. It keeps goals off obstacles, and
the planner does not start without it.

```bash
ros2 launch explo_planner traversability_map.launch.py namespace:=$ROBOT \
  input_cloud_topic:=$CLOUD base_frame:=$BODY lidar_frame:=$LIDAR
```

On a Jetson, feed it a 5 Hz copy of the cloud. At 10 Hz its two nodes need a
full core each and fall behind the robot. Leave the mapper on the full cloud.
This needs the `ros-jazzy-topic-tools` package.

```bash
ros2 run topic_tools throttle messages $CLOUD 7.0 ${CLOUD}_5hz   # 7.0 gives 5 Hz from 10 Hz
# then launch with input_cloud_topic:=${CLOUD}_5hz
```

**B2. nav2**, on each robot, in place of your usual nav2 launch:

```bash
ros2 launch explo_planner nav2_namespaced.launch.py namespace:=$ROBOT \
  params_file:=$NAV2_PARAMS
```

Keep the robot's own tuning. These are the values in `$NAV2_PARAMS` that the
planner and the names above depend on:

| nav2 setting | `bunker` | `curt` | Why |
|---|---|---|---|
| `xy_goal_tolerance`, `yaw_goal_tolerance` | 0.25, 0.25 | same | The planner counts a goal as reached within 0.4 m and 0.4 rad, so nav2 must stop closer than that. |
| `robot_base_frame` | `base_link` | `base_link_curt` | Must equal `BODY`. |
| `global_frame` of the local costmap | `odom` | `odom_curt` | Must equal `ODOM`. |
| `odom_topic` | `/bunker_odom` | `/curt/odometry/filtered` | `bunker`'s base driver; on `curt`, the odometry from A0. |
| Global costmap: `rolling_window`, `width` × `height`, `resolution` | true, 200 × 200, 0.1 | same | nav2 refuses goals outside this map. |
| `map_topic` of the costmaps' static layer | `/occupancy_map_local` | same | The ground map from B1. The launch adds the robot's name. |

What else the planner needs from nav2, and how to change the names:
[nav2_config.md](../ws/src/explo_planner/docs/nav2_config.md).

**B3. Planner**, on each robot, ready to e-stop. The robot starts driving on
its own.

```bash
cat > $FIELD/planner_$ROBOT.yaml <<END
/$ROBOT/explo_planner:
  ros__parameters:
    base_frame: "$BODY"
    proximity_peer_pose_topics: ["$OTHER:$OTHER_POSE"]
END
CFG=$(ros2 pkg prefix explo_planner)/share/explo_planner/config
ros2 run explo_planner explo_planner_node --ros-args -r __ns:=/$ROBOT \
  --params-file $CFG/shared_params.yaml \
  --params-file $CFG/exploration_real_robot.yaml \
  --params-file $FIELD/area.yaml \
  --params-file $FIELD/planner_$ROBOT.yaml
```

Keep the files in this order. The first lines write the body frame under the
robot's own name on purpose: `exploration_real_robot.yaml` sets one there, and
neither `-p base_frame:=…` nor a `/**:` block can change it. Do not use
`multi_robot_exploration.launch.py`. It starts both planners on one computer,
for simulation.

**B4. Check the startup lines**, on each robot:

| Line | If it is missing or different |
|---|---|
| `EIG exploration planner ready: max_steps=1000 frame=map base=<BODY> …` | Wrong `max_steps`: `area.yaml` was not loaded. Wrong `base`: `planner_<robot>.yaml` was not loaded, or `ROBOT` is wrong. |
| `ROI: [0.00, 100.00] x [0.00, 25.00] m …` | The area differs from `area.yaml`. It must match on both robots. |
| `Proximity stop: tracking peer '<other>' via <topic>` | `OTHER_POSE` is not set. The robots then track each other only once a second, too coarse to brake on. |
| no repeated `… peer pose topic(s) configured but nothing received …` | The other robot's pose does not arrive. See the `$OTHER_POSE` check in A4. |
| no `Rendezvous inactive …` | `-r __ns:=/$ROBOT` is missing. |
| no `First pose … is OUTSIDE the ROI` | The robot is outside the area, or its localiser is wrong. |
| `Waiting to start: map=… pose=… planning_map=…` stops after a few seconds | The item at 0 is missing: `map` is part A, `pose` is the localiser or `BODY`, `planning_map` is B1. |

**While it runs:**

- `ros2 topic echo /exploration/intents` must show both robots. If not, they
  do not share goals and may pick the same one.
- `curt` stops when `bunker` moves within 5 m of it, and goes on once
  `bunker` is past 6 m or parked. This is coordination, not a safety stop:
  keep someone on the e-stop.
- Progress is in the CSV, in the rows with `row_type` `step`.

### How a run ends

A robot finishes when less than 10 % of the area is unknown, three steps in a
row. A spot counts as known once the joint map has anything there. Follow
`unknown_fraction` in the CSV: it should fall towards 0.10.

Stop the robots by hand after 40 minutes of exploring if they have not finished,
and in any case at 55 minutes, which leaves 5 minutes of battery to drive home.

After the first run, look at where `unknown_fraction` levelled off:

- **Above 0.10:** the area takes in ground no robot can see. Set
  `done_unknown_fraction` about 0.02 above that level, or leave that ground out
  of the area.
- **Still falling when the robots finished:** lower `done_unknown_fraction`, for
  example to 0.05.

Change it on both robots.

A robot that finishes drives back to its start pose and logs
`Exploration finished; idling (done_action=idle)`. If it has lost contact with
the other, it waits there for up to 10 minutes first. Once they reconnect it
checks the joint map and may go back to exploring.

**To stop.** Ctrl-C on the planner does **not** stop the robot: nav2 still
drives to the last goal. E-stop if it is urgent. Otherwise stop the planner
first, then cancel the goal:

```bash
ros2 service call /$ROBOT/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal
```

**After the run**, copy the planner CSV from the field folder on each robot.

Other problems: the
[user manual](../ws/src/explo_planner/docs/user_manual.md#10-troubleshooting) §10.
