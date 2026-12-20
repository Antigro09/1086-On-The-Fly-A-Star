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

**Robot** subscribes to the local bridge. From the planner folder, with Studio running and the laptop on the team practice network, use `./tools/robot_bridge.py --server 10.10.86.2` or your configured NT server address. The script uses pyntcore, including the sibling Custom-Vision virtual environment where available. The bridge subscribes to `/Kitbot/StudioV1`. It never sends a command. A route expires before its validity end. Whole snapshots expire after 250 ms. Never diagnose a current robot solely from a paused replay.

## Developer checks

The main check tasks run geometry, timing, swerve and adapter tests. For the optional browser tests install `playwright-core` locally and set `CHROME` to the Chrome executable. Run `node tools/studio-browser.cjs` and `node tools/studio-latency.cjs` with Studio running. `STUDIO_PORT` defaults to 8086. For the imported recording test set `STUDIO_LOG` to the file exported by the desktop kitbot test. Set `STUDIO_TIMING=1` when it contains the synthetic timing channels. Set `STUDIO_SETTINGS` to a compatible PathPlanner settings file for import checks. `SCREENSHOTS` is an optional existing output directory.
