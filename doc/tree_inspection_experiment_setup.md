# Tree inspection experiment setup (Coimbra)

How to set up the [tree inspection experiment](tree_inspection_experiment_plan.md)
on `bunker` and `curt`. Mapping, nav2 and the planner files come from the
[two-robot setup](two_robot_exploration_setup.md), which comes first. The Survey3 is
recorded and calibrated with your own camera procedure; this doc only sets
its lens.

## The experiment

1. **Explore.** Both robots explore the plot together on the shared map, as in
   the two-robot runs. Both start from the poses in their `robot.env`, the
   same in every run, inside the area box and in radio range of each other.
   If you move them, note the new poses in the run notes.
2. **Switch to the trees.** The two target trees (T1, T2) are released to both
   robots at the start of the run. The planners hold them until both robots
   have finished exploring: the robot that finishes first waits where it is
   until it hears that the other has finished too, then both turn to the
   trees. A robot that has finished but cannot hear the other one (at once
   when it finishes, or after 30 s of silence while it waits) drives back to
   its start pose and waits there to reconnect. A robot still exploring or
   waiting 40 minutes after its first planning step turns to the trees then.
   No one has to watch for a cue.
3. **Visit.** `curt` is the **exploiter**. For each tree, the planner places
   three viewpoints around the trunk, at 50°, 170° and 290° and 2.5 m from the
   bark. `curt` drives to each one in turn and stops there for 8 s facing the
   trunk, so the Survey3 sees the trunk from three sides. `bunker` is the
   **helper**. It follows the tree `curt` is working on, parks 7.5 m from the
   bark between two viewpoints, and adds its lidar view of the tree to the
   shared map. It never takes a viewpoint and `curt` never waits for it at a
   stop; while both are driving, `bunker` still has right of way.
4. **End.** When both trees are done, or at 55 minutes (battery). **Stop both
   robots by hand** when `curt` logs
   `Target queue empty -> reverting to EXPLORE`. A robot that had finished
   exploring before the trees goes idle after that line, or drives back to its
   start pose if it has lost the other robot. One that switched at the 40-minute
   mark while still exploring goes back to exploring. [How to
   stop](two_robot_exploration_setup.md#how-a-run-ends): Ctrl-C alone does not
   stop the robot.

What is measured, and how, is in the plan's
[Metrics](tree_inspection_experiment_plan.md#metrics) section. The roles are
explained in
[exploit_roles.md](../ws/src/explo_planner/docs/exploit_roles.md).

## Before the first run

- Check that the viewpoints and helper stations are clear. Positions are in the
  map frame, with angles counter-clockwise from map +x:

  | Tree | Viewpoint 50° | Viewpoint 170° | Viewpoint 290° | Clear helper stations |
  |---|---|---|---|---|
  | T1 | (17.71, 18.69) | (13.20, 17.05) | (16.88, 13.97) | 230° (10.94, 10.62), 350° (23.58, 15.22) |
  | T2 | (40.21, 27.44) | (35.81, 25.84) | (39.39, 22.83) | 230° (33.52, 19.47) |

  A viewpoint is clear when the robot can stand there: gentle ground, nothing
  within 1 m, and a clear line from it to the trunk at camera height. A helper
  station needs the same, except the line to the trunk. Find them on the live
  map in RViz, or drive a localised robot to each. They move by a few
  centimetres once the taped radii are in. If a viewpoint of a tree is
  blocked, drop the tree from both target files and note it: the planner
  cannot finish a tree with a blocked viewpoint.
- Tape each trunk at 1 m height (inside the 0–1.5 m band the camera inspects),
  and put the radius, circumference / 2π, in `target_radius` in both target
  files.
- Fit the Survey3 wide lens (87°). The viewpoint distance is set for it.

## 1. Build, configure and start the mapping

Do sections 1 to 3, part A, and steps B1 and B2 of the
[two-robot setup](two_robot_exploration_setup.md) on both robots. That covers
the commits and the build, each robot's topics and frames, map merging, the
traversability map and nav2. Keep its `area.yaml` with the shipped `roi_`
values, since both trees are inside that area.

Then check on both robots:

- each merger has logged `(now 2 sources)`;
- `share_roi_z_max` reads `0.0` on `/<robot>/scovox_node` and
  `/<robot>/dscovox_node`. A height band would cut off the trunk bases, which
  are at z −2.1 m (T1) and −4.3 m (T2).

## 2. Parameters

Add one file per robot, `/scovox/bags/field/tree_curt.yaml` and
`tree_bunker.yaml`. It is loaded last, so it overrides `area.yaml`. The
settings must be the same on both robots, and only the role differs:

```yaml
# tree_curt.yaml
/**:
  ros__parameters:
    exploitation_enabled: true      # area.yaml turns it off
    n_vantages: 3
    min_vantages_required: 3
    vantage_start_angle_deg: 50.0   # fits T1 and T2
    vantage_standoff_m: 2.5         # set for the wide lens
    exploit_dwell_sec: 8.0          # keep below proximity_peer_static_sec (10 s)
    done_action: "idle"
    exploit_after_exploration: true # hold the trees until exploration finishes
    exploit_start_after_sec: 2400.0 # or 40 min after the first planning step
    rendezvous_enabled: true        # finished but out of contact: drive to the start pose
    rendezvous_finish_at_home: false # stop where it is when the other robot is in contact
    max_steps: 1000                 # so the step budget does not end exploration
    exploit_role: "exploiter"
```

```yaml
# tree_bunker.yaml: the same block, with
    exploit_role: "helper"
    helper_standoff_m: 7.5          # station distance from the bark
```

## 3. Target files

One file per robot, holding the same trees and differing only in the topic.
The `/**` key lets each robot's scheduler run under its own node name:

```yaml
# /scovox/bags/field/targets_curt.yaml (targets_bunker.yaml: "/exploration/targets/bunker")
/**:
  ros__parameters:
    use_sim_time: false
    targets_topic: "/exploration/targets/curt"
    frame_id: "map"
    target_ids:         [1,      2]
    target_x:           [15.93,  38.47]
    target_y:           [16.57,  25.37]
    target_z:           [-2.1,   -4.3]    # trunk base from the map, +-0.5 m
    target_radius:      [0.27,   0.2]     # replace with the taped values
    target_height:      [8.0,    11.0]
    target_release_sec: [0.0,    0.0]
```

## 4. Start the planners

Start the two planners within a minute of each other: each robot counts its
40 minutes from its own first planning step. On each robot, in a terminal
opened as in the two-robot setup (section 3). The first lines write the same
`planner_<robot>.yaml` as its step B3:

```bash
cat > $FIELD/planner_$ROBOT.yaml <<END
/$ROBOT/explo_planner:
  ros__parameters:
    base_frame: "$BODY"
    proximity_peer_pose_topics: ["$OTHER:$OTHER_POSE"]
END
CFG=$(ros2 pkg prefix explo_planner)/share/explo_planner/config
mkdir -p /scovox/bags/explo-output
ros2 run explo_planner explo_planner_node --ros-args -r __ns:=/$ROBOT \
    --params-file $CFG/shared_params.yaml \
    --params-file $CFG/exploration_real_robot.yaml \
    --params-file $FIELD/area.yaml \
    --params-file $FIELD/planner_$ROBOT.yaml \
    --params-file $FIELD/tree_$ROBOT.yaml \
    2>&1 | tee -i /scovox/bags/explo-output/planner_${ROBOT}_$(date +%Y%m%d_%H%M).log
```

The `tee` keeps the console log, which we need back, on the robot's disk next
to the planner CSV. Check the startup lines on both robots:

| Robot | Line |
|---|---|
| both | `exploit_after_exploration: targets wait until this robot and its teammates finish exploring, or 2400s after the first planning step.` |
| both | `ROI: [0.00, 100.00] x [0.00, 25.00] m in a frame yawed 25.75 deg about map (-40.30, -31.54); ...` (the area box; if it differs, put the shipped `roi_` values back in `area.yaml`) |
| both | `EIG exploration planner ready: ... base=base_link ...` on `bunker`, `base=base_link_curt` on `curt` |
| both | `Proximity stop: tracking peer 'curt' via /curt/pcl_pose` on `bunker`, `'bunker' via /bunker/pcl_pose` on `curt` |
| `bunker` | `Exploitation role: HELPER ...` |

There must be no `Rendezvous inactive` line and no `First pose ... is OUTSIDE
the ROI` line. The `exploit_after_exploration` and `HELPER` lines appear
only if `tree_<robot>.yaml` was loaded. Four settings have no startup line, so check them on each robot:

```bash
ros2 param get /$ROBOT/explo_planner vantage_start_angle_deg   # 50.0
ros2 param get /$ROBOT/explo_planner vantage_standoff_m        # 2.5
ros2 param get /$ROBOT/explo_planner rendezvous_enabled        # True
ros2 param get /$ROBOT/explo_planner rendezvous_finish_at_home # False
```

## 5. Release the trees

Right after starting the planners, start one scheduler on each robot, each
with its own node name, and leave both running for the whole run. This
replaces the cue-based release in the user manual (§6 step 7 and §7): the
schedulers start at the start of the run, not at the coverage-done cue.

```bash
ros2 run explo_planner target_scheduler_node --ros-args \
    -r __node:=target_scheduler_$ROBOT \
    --params-file $FIELD/targets_$ROBOT.yaml
```

What to expect on the consoles:

| Robot | Line |
|---|---|
| both, at startup | `exploit_after_exploration: targets wait until this robot and its teammates finish exploring, or 2400s after the first planning step.` |
| both, while exploring | `2 target(s) held until exploration finishes (exploit_after_exploration).`, at most every 30 s |
| each, when its exploration finishes | `Exploration finished [coverage-saturated] with 2 target(s) waiting -> EXPLOIT.` |
| the first to finish | `Exploration finished; 2 target(s) held until <teammate> finishes exploring (exploit_after_exploration).`, every 10 s while it waits |
| a robot that has lost the other | `Rendezvous: exploration ended [coverage-saturated], team incomplete (0/1 peers) -> returning home (x, y).` when it finishes, or `Exploration finished; <teammate> silent for Ns while still exploring -> driving home to reconnect (rendezvous).` (N is 30 or more) while it waits; then `Rendezvous: waiting at home for team (0/1 present).` until they reconnect |
| both, at the switch | `Exploration finished here and on 1 teammate(s) -> targets are no longer held.`, or `exploit_start_after_sec (2400s) reached -> targets are no longer held.` (40-minute mark) |
| `bunker`, just after the switch | `Helper: waiting for an exploiter's first claim.` until `curt` claims its first viewpoint |
| `curt` | `Target 1: vantage k/3 selected at ...` (k is 0, 1 or 2, in any order), then `Dwelled 8.xs at vantage k of target 1 ...` at each viewpoint |
| `curt`, if it cannot use a viewpoint | `Target 1: no selectable vantage (...)`, then `no vantage reachable yet -> approaching trunk ...` or `no vantage and no reachable approach yet (waited Ns / 720s) — retrying.` It gives the tree up after 12 minutes. Note it; do not intervene. |
| `curt`, if it stood at a viewpoint but the trunk was hidden | `Target 1: holding vantage k (staged) — ring covered by team; waiting for quota (2/3 clear-LoS dwells).` every 5 s, then after 12 minutes (`exploit_target_timeout_sec`) `Target 1 exploitation PARTIAL ...`. Note it; do not intervene. |
| `bunker` | `Helper: target 1 (exploiter 'curt') -> station at ...`, then `Helper: parked beside target 1 ...` |
| each, after the trees | `Target queue empty -> reverting to EXPLORE.` Stop the robots now. |

The other helper lines and what they mean are in
[exploit_roles.md](../ws/src/explo_planner/docs/exploit_roles.md#what-to-watch-helper-console).
