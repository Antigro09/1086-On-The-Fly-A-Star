# A* Studio

Studio is a loopback-only Java 17 application. Open the [local editor](http://127.0.0.1:8086/studio) after starting [Open A-Star.command](../Open%20A-Star.command). The original [Field Lab](http://127.0.0.1:8086/) remains available. The planner can run independently with fixed goals. The optional kitbot service loads the same objective-selection source as the practice robot.

```sh
./gradlew --offline -PkitbotStudio=../FRC-Swerve-Kitbot check dashboardContractCheck dashboardHttpCheck studioJar
java -Xmx160m -jar build/libs/AStar-Studio.jar --port 8086
```

## Try the editor

1. Choose **REBUILT sweep** and press Play. Scrub the timeline or click a point on the motion plot. The instantaneous values follow the same time coordinate as the robot. Toggle velocity, total acceleration, angular velocity and angular acceleration in the legend. The displayed degrees are converted from SI radians.
2. Switch the playback selector to **A* search**. The cells appear over 3.2 seconds for inspection. A clear straight line can bypass the grid. Click the **ms solve** number below the field to run 100 local solves of the current layout. The benchmark separates Java planning and browser response. A quick refusal still counts as an attempt.
3. Open **Practice floor**. Click **Compare**. The five-ball patch normally outranks the nearer single. Drag the obstacle at (5.46, 3.42) to approximately (6.88, 3.05) m. The selector switches to the reachable single. Use Undo or change capacity to 1. Choose **Set goal** for a fixed end pose.
4. Use Move (V), Goal (G), Obstacle (O), Fuel (F) and Erase (E). Click the field-layer menu to show Bézier handles, search, clearance and seed geometry. Position inputs allow measured edits. Mouse wheel zooms. Pan the background and use Fit to return. Save the project as JSON to keep the settings and the field image. CSV exports the timed motion at 20 ms intervals and the exact final time, including four module estimates.
5. In **Global constraints**, change speed, acceleration, centripetal acceleration, angular speed and angular acceleration. **Robot configuration** controls mass, inertia, wheelbase, track, wheel radius, gearing, wheel speed, current, voltage and tire friction. **Holonomic PID** changes the feedback experiment. PID tunes tracking error. It does not change the geometric reference. The illustrative response adds initial pose error and a 60 ms velocity lag. Check both the tracking error and swept clearance. The graph cannot substitute for a measured test.
6. Select **Kitbot · low speed** to compare the home envelope. The folder beside the profile accepts PathPlanner `settings.json` for a symmetric four-module Kraken X60 FOC base with a centered bumper. Review the module order and measured footprint. The gains download contains six keys only. It cannot deploy, increase the robot's speed or arm motion.

## Field setup

The field menu accepts a local PNG, JPEG or WebP. Assign the top-left and lower-right pixels of the playable rectangle, then its true length and width in metres. Alternatively import compatible Choreo field calibration JSON for the **same** image. The image stays in the browser and can be saved inside a Studio project. Images are visual references. Draw measured keep-out envelopes separately. A tilt or perspective photo needs orthorectification first.

The provided art comes from [Choreo's 2026 calibration](https://github.com/SleipnirGroup/Choreo/blob/80b705492abf7e96ce48e4330c9938f1b4b720b8/src/components/field/svg/fields/2026-field.json) and its matching PNG, with the [BSD notice](../src/dashboard/resources/dashboard/field-license.txt). The playable corners are (256,113) and (3939,1914) px, over 16.541 × 8.0692 m. Origin is the lower-left playable corner, +X right, +Y up. The example contains two approximate hub envelopes and two training obstacles. Other structures, bump and trench permissions, game states, alliance rules and scoring geometry have no automatic effect. Never send a path based on the background alone to a competition robot.

## From observations to movement

| Stage | Input | Output |
|---|---|---|
| [Kitbot selector](../../FRC-Swerve-Kitbot/src/main/java/frc/robot/kitbot/FuelPlanner.java) | Pose and velocity, observed FUEL, confidence and uncertainty, surveyed and live obstacles, capacity | Stand-off poses at real anchors, ranked by weighted local yield per second |
| [A*](../src/main/java/pathplanning/geometric/GeometricSolver.java) | Start, goal, field bounds, footprint and obstacle envelopes | Eight-connected seed with exact endpoints and checked line-of-sight shortcuts |
| [Spline search](../src/main/java/pathplanning/motion/SplineOptimizer.java) | Simplified seed and measured initial travel tangent | Cubic spans with shared curvature at joins when feasible. A tangent-continuous fallback is labeled C1 |
| [Swept validation](../src/main/java/pathplanning/motion/BezierSmoother.java) | Bézier controls and circumscribed footprint | Subdivided hull and curvature certificates. A blocked curve is rejected |
| [Timing](../src/main/java/pathplanning/motion/TimeParameterizer.java) | Integrated arc length, per-interval curvature bounds and physical envelope | Forward acceleration and reverse braking passes, speed at distance, independent angle profile and analytic sampling in time |
| [Follower](../src/main/java/pathplanning/motion/SwerveFollower.java) | Current and next reference, measured pose and velocity, PID | Bounded chassis velocities. The kitbot applies separate perception, clearance, driver and freshness checks |

A target has weight `confidence / (1 + 4σ)` with σ in metres. A nearby, visible ball inside a compact patch adds 90% of its own weight until capacity is reached. The denominator is trajectory time plus 0.45 s for approaching. The current anchor gets a 12% preference to limit chatter. These weights are heuristic. A lower bound on travel time lets the selector skip dominated candidates. At most six full routes are compared. **Best case** is an optimistic bound. A skipped proposal has no measured trajectory time.

The robot uses a 16 ms deadline from submission and a worker with no backlog. The editor permits 140 ms to collect comparisons and the actual search trace. The readout ends when the decision is available, before display data, the tracking experiment, JSON and drawing. See [timing evidence](../../FRC-Swerve-Kitbot/docs/TIMING.md).

## Design references and limits

The [PathPlanner path implementation](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/pathplannerlib/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java), [trajectory generator](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/pathplannerlib/src/main/java/com/pathplanner/lib/trajectory/PathPlannerTrajectory.java) and [holonomic controller](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/pathplannerlib/src/main/java/com/pathplanner/lib/controllers/PPHolonomicDriveController.java) informed the cubic representation, acceleration and braking passes, and field-relative velocity feedforward with position and continuous yaw feedback. [Choreo's swerve solver](https://github.com/SleipnirGroup/Choreo/blob/80b705492abf7e96ce48e4330c9938f1b4b720b8/trajoptlib/src/swerve_trajectory_generator.cpp) minimizes duration with constrained module velocities and forces. The [PathPlanner editor](https://pathplanner.dev/home.html) and [Choreo editing controls](https://choreo.autos/usage/editing-paths/) informed the field-first workspace, inspector and playback strip.

Studio uses a bounded Java solver. The [model](../src/main/java/pathplanning/motion/SwerveModel.java) assumes a symmetric four-module swerve with equal normal load. For module location `rᵢ` rotated into the field, `J(x,y) = (−y,x)`. Wheel velocity is `v + ω J rᵢ` and force allocation is `ma/4 + Iα J rᵢ / Σ|rⱼ|²`. The model reserves force and speed for rotation and limits remaining translation by traction, stator current, motor back EMF, voltage and total acceleration. The motor constants use [WPILib's Kraken X60 FOC data](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java). The model omits load transfer, steer lag and battery transients. It can reject a physically possible tight maneuver. There is no global time-optimality guarantee.

## Replay and live monitoring

**Replay** starts with an actual Java practice-controller test against a synthetic drive. It holds for an obstruction, resumes and reaches `ARRIVED_NO_INTAKE`. Import a kitbot WPILOG up to 256 MiB, 24,000 display snapshots and 120,000 records per timing stream. Only compact Studio packets go to the loopback decoder. Timing arrays stay in the page. **Log timing** appears when those records exist.

**Target choice** uses [a separate synthetic kitbot test](https://github.com/Antigro09/FRC-Swerve-Kitbot/blob/main/src/test/java/frc/robot/kitbot/DecisionMonitorTest.java). The test supplies observations. The Java controller selects targets and computes paths. Click a ball or a ranking row to see the other IDs counted in that group. The yellow outline marks the selected group. Mint traces the current path to stand-off. Orange traces odometry. Fixed obstacles have solid borders, depth envelopes have dashed borders and the dotted rings add one reported position sigma to the FUEL marker. Sampled paths are for display only.

An ETA appears only after a feasible timed solve. Score is weighted FUEL per second with a 12% bonus for staying on the previous target. A ≤ value is an optimistic bound. A blocked approach, a ball inside stand-off, an edge violation and an occlusion have separate explanations. Target groups can overlap. The plan count includes only changes to the source frame observed by this viewer. Several solves can occur between samples.

Use the lower arrows to step samples, the upper arrows to jump between decisions, or drag on the decision strip. Keyboard shortcuts are Left/Right for samples and Shift+Left/Right for decisions. Open [the test notes](Decision-Monitor.md) for timestamps.

**Robot** reads the team NT4 server via a local bridge. On the Mac connect to the team network and double-click [Watch Kitbot.command](../Watch%20Kitbot.command). It opens [Robot](http://127.0.0.1:8087/studio#robot) and leaves earlier editor instances alone. Keep the terminal open. Control-C stops only the processes launched by that window. Override the address with `STUDIO_SERVER` and port with `STUDIO_PORT` if needed. Studio uses Java 17 and the cached Gradle dependencies. The subscriber needs pyntcore and can use the sibling Custom-Vision virtual environment. With an existing Studio server, run `./tools/robot_bridge.py --server 10.10.86.2 --port 8086` against its port.

| Stage | What crosses the boundary |
| --- | --- |
| Vision to kitbot | Tracked FUEL in metres, uncertainties, capture time, corridor state and obstacle discs. Field conversion uses the pose sampled at capture. A blocked corridor cancels the route. A mapped obstacle is shown only if it has coordinates. |
| Planner to StudioWire | The actual selected path, anchor and companion IDs, timed trials, skipped bounds, rejection reasons, speed, pose and field geometry. The display never requests an extra solve. |
| NT4 to laptop | Prefer `/Kitbot/StudioV2` raw data. V1 remains available for existing installs. For healthy MANUAL V1 frames, recent `/SmartDashboard/Home/PracticeField/Robot` samples supply local odometry only. A V1 log and a V2 log entry with the same FPGA timestamp yield one V2 frame. |
| Laptop to browser | Only loopback HTTP. The subscriber sends snapshots to local Studio and writes nothing to the robot. The viewer drops the whole decision on expiry (at most 110 ms) and drops stale telemetry at 250 ms. The history strip can still show earlier states. **Review last 10 s** opens an in-memory copy in Replay. Return to Robot to see fresh packets. |

There is no field overlay without a measured map and origin. A TRACK frame can show pixel direction and counts without inventing a range. A local position near zero is not evidence that the robot is at a competition field origin. **Drive request** reflects the controller output. Use Driver Station for enable state. In SHADOW the plan is advisory. No Studio control enables the robot.

One V2 snapshot fits 32 KiB. If a complete scene will not fit, the viewer withholds its geometry together and reports the full observation counts. No balls are removed from the controller. The V1 compatibility packet reports `USE_STUDIO_V2` for a dense scene.

## Developer checks

To run a full monitor test, use a separate local server and a fresh file path. These commands assume the sibling kitbot repo is staged, the kitbot-enabled Studio jar has been built and the browser dependencies below are present. Keep real NT bridges off the test port.

```sh
# First terminal, from the Studio checkout
STUDIO_PORT=18088 STUDIO_NO_OPEN=1 "./Open A-Star.command"

# Second terminal, from the same checkout
export STUDIO_LOG="$PWD/build/monitor-test.wpilog" STUDIO_PORT=18088
./gradlew --offline -p ../FRC-Swerve-Kitbot test -Dfrc.studio.export="$STUDIO_LOG"
../Custom-Vision/.venv/bin/python tools/test_robot_bridge.py "$STUDIO_LOG" --port "$STUDIO_PORT"
node tools/studio-monitor.cjs
```

The Python check starts a local NT4 test server and publishes only on that isolated instance. The browser check drives the test server locally. To refresh the built-in synthetic recording, pass `-Dfrc.decisions.export=/absolute/new/path.txt` to the kitbot test and review the result before replacing `src/dashboard/resources/dashboard/decision-demo.txt`. Timing samples can vary across machines. Keep real WPILOGs local.

The main check tasks run geometry, timing, swerve and adapter tests. For the optional browser tests install `playwright-core` locally and set `CHROME` to the Chrome executable. Run `node tools/studio-browser.cjs` and `node tools/studio-latency.cjs` with Studio running. `STUDIO_PORT` defaults to 8086. For the imported recording test set `STUDIO_LOG` to the file exported by the desktop kitbot test. Set `STUDIO_TIMING=1` when it contains the synthetic timing channels. Set `STUDIO_SETTINGS` to a compatible PathPlanner settings file for import checks. `SCREENSHOTS` is an optional existing output directory.
