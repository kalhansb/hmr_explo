# Tree inspection experiment plan (Coimbra)

## Question

Can two robots explore a plot on their own and then get a complete,
close-range multispectral view of chosen trees? `bunker` and `curt` explore
the plot together, then visit two chosen trees: `curt` views each from three
sides with its MAPIR Survey3 (wide lens) while `bunker` maps it. From the
recorded feeds we build a 3D NDVI model of the lower trunk of each tree and
compare it with what exploration alone captured.

The two trees are chosen in advance and nothing is attached to them.

## Hypotheses

1. **Exploration.** The two robots cover the plot without intervention within
   40 minutes: the team coverage time (T_cov, below) is reached before the
   40-minute mark.
2. **Inspection.** A visit gives a complete, close view of each tree that
   exploration alone does not: after the visit at least 90% of the trunk
   surface from the ground to 1.5 m is seen, more than before the visit, and at a
   finer resolution than the best exploration image of that tree.
3. **Helper (exploratory).** `bunker`, parked beside the tree, adds trunk
   points to the shared map that `curt` alone does not. This is not yet known;
   the runs give a first look. (`curt` localises against the fixed
   ground-truth map, not the shared map, so `bunker` cannot change `curt`'s
   localisation.)

## Variables

- **Varied:** the visit. Each tree is measured **before** the visit, from what
  exploration captured, and **after** it, in the same run. Exploration is the
  baseline, so no separate run is needed.
- **Measured:** the metrics below.
- **Kept the same in every run:** the plot and its area box, the start poses,
  the two trees and their order, the viewpoint settings, the robot roles, the
  robots and their sensors, and the planner build.

The area box is the shipped one: the "road frame" at 25.75° to map x, origin
(−40.30, −31.54), x′ 0–100 m, y′ 0–25 m. The start poses are chosen by the
Coimbra team and kept the same in every run, because where the robots start
changes the exploration time, coverage and Waste; they are recorded in the run
notes.

## Metrics

### Exploration

From the planner CSVs (one row per planning step on each robot) and the
recordings. Measures marked † follow the definitions in our RA-L draft on reconnection
planning for multi-robot exploration. This experiment does not study reconnection: the
draft is used only for these definitions, adapted to this plot and planner as listed
under the fixed choices below. A robot that loses the other drives back to its start
pose only so that both can switch to the trees together.

| Metric | What it shows | How it is measured |
|---|---|---|
| Time to explore | How long the plot takes | Per robot, time from start until its exploration finished (or the 40-minute mark); for the team, the later of the two, which is when both switch to the trees. |
| Team coverage time (T_cov) † | When the plot is covered, independently of the planner | First time every 5 m cell of the plot is at most 20% unobserved in the union of both robots' own observations, from the recorded map updates. If it is never reached, the share of cells that got there is reported. |
| Coverage over time | How fast the plot is mapped | Share of the plot mapped and share left unknown, against time, for the team and for each robot. |
| Situation awareness (D) † | How quickly each robot learns what the other has seen | The share of the team's map that a robot does not yet hold, averaged over time and robots (the draft's eq. 2), in %. A square counts as missing for a robot from the team's first sighting of it until the robot holds it, from its own lidar or from the teammate. Also shown over time. D = 0 means every robot has every square the moment either sees it. Rebuilt from the map updates each robot sent and received, using their receive times. |
| Waste † | Time spent on work already done | Per robot: time during which the cell holding its current goal had been finished by the teammate (at most 20% unobserved in the teammate's own observations) at least 10 s earlier, until the robot finishes it itself or its goal moves to another cell. Split into driving towards that cell and time inside it. |
| Contact | How well the link held | Share of time each robot hears its teammate (a beacon from it in the last 5 s, as the planner counts it), from the teammate's beacons each robot received, in its recording; the CSV's `coord_active_peers` samples the same count once per step. Also the number and length of outages of 120 s or more. |
| Distance and efficiency | What the coverage costs | Distance each robot drove, and area mapped per metre driven. |
| Goal success | How reliably the robots reach where they plan to go | Goals reached against goals failed, and nav2 aborts and recoveries per goal. |
| Robot interactions | How often the robots got in each other's way | Proximity stops: how many, and total time held. |
| Map consistency | Whether the shared map lines up with the site | Distance from the shared map's points to the ground-truth map. The robots localise against that same map, so this checks consistency, not absolute accuracy. |
| Interventions | How autonomous the run was | RC moves and stops, from the run notes. |

The run's time is also split into parts: until T_cov, until each robot
finishes exploring, the first robot's wait for the other (including any
drive back to its start pose), then each tree visit.

These choices are fixed before the first run and not changed afterwards:

- a 0.2 m square is observed when any voxel in its column between 0.05 and
  1.0 m above the local ground holds data, as in the draft; the ground comes
  from the ground-truth map;
- exploration measures end at the switch to the trees, so visit driving is
  never counted as exploration. Both robots normally switch together; if they
  switch apart (at the 40-minute mark, for example when the link is not
  restored at the start poses), per-robot measures end at
  that robot's switch, and team measures (T_cov, D) run until the second
  switch, counting each robot's own observations only up to its own switch.
  This replaces the draft's fixed windows;
- T_cov and Waste use 5 m cells in the area-box frame (20 × 5 over the
  100 m × 25 m plot) instead of the draft's 20 m, with squares assigned to
  cells by their centres. A cell counts as covered or finished at 20%
  unobserved, the draft's T_cov threshold. Cells that the ground-truth map
  itself leaves more than 20% unobserved (buildings, dense bushes) are listed
  before the first run and left out;
- Waste uses the cell holding the robot's current goal, as this planner does
  not allocate cells to robots;
- D runs over the same window as T_cov.

### Tree inspection

For each tree, before and after the visit. Images come from the recorded
Survey3 stream (1920 × 1440).

A spot on the trunk counts as **seen** in a frame when it is inside the frame,
not hidden by branches or leaves, and viewed at most 70° from face-on: the
angle between the bark's surface normal and the line to the camera, in 3D.
From each viewpoint the camera sees about ±84° around the trunk, but the edges
of that arc are glancing views that show little. Within 70° each viewpoint
covers about ±64° of the trunk, so three viewpoints 120° apart cover all of it,
with about 8° (about 4 cm of bark) of overlap between neighbours; the tightest
limit that still covers the trunk is about 66°. The overlap absorbs a stop
error of up to about 0.4 m along the ring; two viewpoints reach at most about
70%. The same rule applies to exploration
images, and it is fixed before the first run.

| Metric | What it shows | How it is measured |
|---|---|---|
| Viewpoints reached | Whether the visit worked | Viewpoints `curt` reached and stopped at, out of 3 (planner CSV and log). |
| Trunk coverage | How much of the tree was seen | Share of the trunk surface seen (as defined above) in at least one frame, per height band (0–0.75 m, 0.75–1.5 m, above 1.5 m, measured from the ground at the trunk), and the arc of the trunk seen, in degrees. The trunk surface comes from the ground-truth map. On this uneven ground the frame reaches 1.6–2.0 m up the trunk, depending on the viewpoint. |
| Image detail | How close the views were | Finest bark resolution reached, in mm per pixel, from the camera-to-trunk distance. At the viewpoints the camera is about 2.1 m from the bark, which gives about 2.1 mm/px. |
| NDVI consistency | Whether the NDVI model can be trusted | Spread of NDVI for the same patch of bark seen from two neighbouring viewpoints. Within the 70° limit these are the narrow strips midway between viewpoints (about 4 cm wide), which both views see at about the same angle (62–70°) from opposite sides, so the spread reflects registration, calibration and light rather than viewing angle; the viewing angle is reported with it. A stop error narrows a strip and can remove it; a pair of viewpoints without shared bark is reported as such. Before the visit, the number of patches seen in two or more exploration frames is reported, as most are seen from one side only. |
| Map of the trunk | What `bunker` adds | Trunk points in the shared map before and after the visit, and the share that came from `bunker`. |
| Time | What a visit costs | Time from `curt`'s switch until each tree is done, and the distance `curt` drove. |

For each tree, the result is a 3D NDVI model of the lower trunk, shown side by
side with the model built from exploration images alone, with these numbers
beneath it.

## What else could explain the results

- **Light.** NDVI depends on sun and cloud, and the before and after images of a
  tree can be up to about 55 minutes apart. The run notes record the times and
  the sky, and the before and after models are compared with that in mind.
- **Distance.** During exploration `curt` passes the trees at whatever distance
  its route takes, so part of any gain comes simply from being closer. The image
  detail metric separates this out. Exploration images taken from farther away
  can also show more of the upper trunk, which is why coverage is reported per
  height band.
- **The helper is not varied.** `bunker` is always there during the visits, so its
  contribution is measured only as the trunk points it adds. Hypothesis 3 is a
  first look, not a test.
- **Clocks.** D compares receive times across the two robots' recordings, so
  an offset between their clocks shows up as map lag. The offset is recorded
  per run and removed.
- **Order.** The trees are always visited in the same order, so each is tied to
  a similar time into the run and battery level.
- **Each run explores differently.** The before-visit baseline is measured in
  each run, so runs are compared within themselves, not with each other.
- **The map is older than the visit.** Vegetation may have changed around the
  trees (see Target trees).

## Runs

We want **two good runs**: two explorations of the plot and four tree visits
(two trees in each run). A run is good when `curt` reached all three
viewpoints of every tree still in the experiment and the feeds were recorded
throughout. A run that
switched at the 40-minute fallback still counts for the trees, and is reported
as a partial-coverage run for exploration.

At most four attempts are made. Every attempt is reported, failed ones
included, with the reason. Two runs are enough to show the approach working on
real trees and to see how much results vary between runs, but not to test the
differences statistically. Results are reported per tree and per run.

## What happens in a run

1. **Explore.** Both robots explore the plot with the shared map, as in the
   two-robot runs. The two planners are started within a minute of each
   other; run times count from the first robot's first planning step.
2. **Switch.** The two target trees are released to both robots at the start.
   The planners hold them until both robots have finished exploring: the robot
   that finishes first waits where it is, then both turn to the trees. A robot
   that has finished but cannot hear the other one (when it finishes, or for
   30 s while it waits) drives back to its start pose and waits there to
   reconnect; the start poses are in radio range of each other. A robot still
   exploring or waiting 40 minutes after its first planning step turns to the
   trees then. The planner logs which.
3. **Visit.** `curt` is the **exploiter** and `bunker` the **helper**:
   - For each tree the planner places three viewpoints, at 50°, 170° and 290°
     around the trunk and 2.5 m from the bark. `curt` takes all three and stops
     8 s at each, facing the trunk, so its Survey3 sees the trunk from three
     sides.
   - `bunker` follows the tree `curt` is working on and parks at a station
     beside it, midway between two viewpoints and 7.5 m from the bark, facing
     the trunk, where it adds its lidar view of the tree to the shared map. The
     station is about 6.8 m from the two nearest viewpoints and 10.5 m from
     the third; `curt` passes about 5 m in
     front of it between viewpoints, which the proximity stop allows because
     `bunker` is parked.
   - A tree is done when `curt` has covered its three viewpoints; `bunker` then
     moves on with it.
4. **End.** When both trees are done, or at 55 minutes (battery). A robot
   that switched at the 40-minute mark while still exploring goes back to
   exploring after the trees
   until the run is stopped. Neither drives back to its start pose after the
   trees unless it has lost the other robot.

## Target trees

| Tree | x (map) | y (map) | Radius | Viewpoints clear in the map | Helper stations clear |
|---|---|---|---|---|---|
| T1 | 15.93 | 16.57 | 0.27 m | 3 of 3 | 2 of 3 |
| T2 | 38.47 | 25.37 | ~0.2 m | 3 of 3 | 1 of 3 (230°) |

Both trees come from the ground-truth map, 24 m apart along the same strip. For
each, the three viewpoints were checked for lying inside the area box, on
gentle ground, with nothing in the way at robot height and a clear view of the
trunk. `bunker` needs only one usable station per tree.

No other trunk in the box has all three viewpoints clear at this start angle,
so there is no ready substitute. The viewpoints are checked on site before the
first run (positions in the setup doc); if a tree turns out to be blocked, it is dropped rather than swapped, and
the change is noted. Before the first run, each trunk is taped at 1 m height
(inside the 0–1.5 m band the camera inspects) and
the radius in the target files is updated.

## Risks

- **Disk space.** The Survey3 stream alone records at about 70 MB/s, about
  230 GB in a 55-minute run. The full recordings of the July runs ran at about
  206 MB/s on `curt` (with the RealSense and MapIR) and 127 MB/s on `bunker`
  (with the OAK stereo), which would be about 680 GB and 420 GB for 55
  minutes, well over the 250 GB per robot the user manual asks for. Before each
  attempt, both robots' free space is checked against what is being recorded,
  and disks are offloaded or swapped between attempts. A disk that fills
  mid-run loses the rest of that run's recording.
- **Coverage-done threshold.** A robot finishes exploring when at most 10% of
  the box is unknown to the planner (`done_unknown_fraction`), a value not yet
  checked at this site. It is set above the planner's default of 5% because
  the ground-truth map itself has nothing in about 8% of the box. If buildings
  or dense bushes keep it above 10%, no robot finishes and every run switches
  at the 40-minute mark. The planner's CSV records the level
  (`unknown_fraction`); if it levels off above 0.10 in the first attempt, we
  are sent the CSV before the next. The
  planner's rule is also not T_cov, which uses 5 m cells and a height band,
  so T_cov can be reached after the switch, or not at all.
- **Time after the fallback.** A switch at the 40-minute mark leaves 15
  minutes before the battery limit for both trees: by our estimate 12–16
  minutes of driving and stops. A blocked view at a viewpoint holds `curt`
  there for 12 minutes before the tree closes unfinished, which uses up the
  rest. Such a run counts for the trees it finished.
- **Helper data.** `curt` never waits for `bunker`. If `bunker` reaches a tree
  after `curt` has finished it, or closes its targets after the 40-minute mark
  without hearing from `curt` for 3 minutes, that tree has no helper data. H3
  is reported per tree, with the missing ones noted.

## What we need back

- The recorded feeds from both robots, including the Survey3 stream, and each
  robot's map updates as sent and as received (the D, Waste and T_cov measures
  are rebuilt from them).
- The clock offset between the two robots for each run, and how it was
  measured.
- The planner CSVs and console logs from both robots.
- For each run: the start time, the sky (sun or cloud), and any interventions
  (RC moves, stops). The switch times come from the planner logs.
- The taped trunk radii.
- The site and target files as used, and the commits of both repositories
  on each robot.
- Battery state at the start and end of each run, and any panic stops.
- Survey3 frames with times that can be matched to the robots' clocks.
