# 1086 live autonomous

**[V5 escape routes and wall pickups vs V4](V5.md)** · Run V5-Mac.command or V5-Windows.bat and import V5-AdvantageScope.json. Try 27051 at 13.64 s or open the decision viewer for 31060 at 1.62 s. Simulation only.

**[V4 accuracy and traffic vs V3](V4.md)** · Start with V4-Mac.command or V4-Windows.bat and V4-AdvantageScope.json. Inspect seed 25188 at 8.58 s, then 27051 at 13.96 s.

**[V3 motion memory vs V2](FREE.md)** · Start with Free-Mac.command or Free-Windows.bat and Free-AdvantageScope.json for roaming robots, rolling FUEL and forecast errors.

**[Lane-based noisy traffic test](STRESS.md)** · Use Stress-Mac.command or Stress-Windows.bat and Stress-AdvantageScope.json for the updated 12-input model. The instructions below cover the earlier clean environment.

[World model comparison, architecture and results](MODEL.md) · Use Compare for two autonomous runs on the same field. Use Start for a single editable field.

Extract the entire folder. Start **Start-Windows.bat** on x64 Windows with WPILib 2026 or **Start-Mac.command** on Apple Silicon with Java 17. Close other localhost NT servers first. No Driver Station, robot or stereo camera required.

1. In AdvantageScope 26, export any layout you want to keep, then File → Import Layout → 1086-AdvantageScope.json. Import again if you're updating from the manual-only layout.
2. File → Connect to Simulator → NetworkTables 4. The default NT4 shortcut is Ctrl+Shift+K or Cmd+Shift+K. Check for 127.0.0.1.
3. Select **FUEL 3D** to see the balls, blue kitbot, red opponents and cyan trajectory. Allow a moment for the 2026 models to load. **1086 Live** shows a top view with yellow markers, purple obstacles and the orange approach goal. The pile printed on the 2D background stays there. The bright markers are the live data.
4. Press **Run** in Live A*. The blue robot picks its own targets. Watch the mint intake at the front. Toggle **World model** to compare learned lookahead with the original selector. The model is enabled by default when its weights load.
5. **Replay** runs that seed again. **Reset** restores the generated layout and pauses. **New field** starts the next seed. **Traffic** toggles two crossing robots. Click to add FUEL, drag individual balls or move purple obstacles. Uncheck **Auto FUEL** to drag the orange goal yourself. Pause before edits to freeze time.

## How the run works

    remaining FUEL → candidate targets → timed A* → traffic → model ranking
                            ↑                                   ↓
                       remove pickups ← front intake ← swerve follower

The selector compares compact patches against travel and turn cost. It plans to a point 0.49 m from the target with the robot facing it. For awkward leftovers the simulator also tries side approaches. The route is checked against two scripted crossing schedules. The robot can yield or choose a faster checked detour. A separate guard checks relative motion on every 20 ms step. If you drop an obstacle on the robot, edit the field or reset after a guard stop.

Pickup requires a visible ball center inside the moving intake window, 0.35–0.59 m forward and within 0.345 m sideways. A pickup removes that ID immediately. After finishing the approach the selector scores the remaining balls again. The predicted pickup is the sum of a [small model's per-ball forecasts](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/SIM_PICKUP.md) at the start of the approach. With World model on, the simulator uses the forecasts to select its route. With it off, the forecast is displayed for comparison only. Neither mode sends robot commands.

The seeded layouts mix three singles with three clusters in three zones, leaving room to stop outside the crossing lanes. These are practice scenarios. The solver knows the exact tracks and future lane schedules. Only the boundaries, purple collision proxies and traffic are checked. The rendered field, ramps and KitBot model are visual references. The sim does not model camera uncertainty, slip, ball bounce, jams, capacity, scoring, full field geometry or CAN devices. It runs idealized desktop kinematics and never deploys.

## Inspect or repeat

NT4 publishes under /Sim1086. Robot, Goal, Route, Obstacles, Fuel, Opponents, CrossingWest and CrossingEast use Pose2d arrays. Fuel3d uses Translation3d arrays. Look for Collected, Remaining, CompletedApproaches, ExpectedPickup (-1 when unavailable), PatchCount, SelectedFuel, SpeedMps, Yields, YieldSeconds (remaining), Detours, GuardStops, Replan, Status, Paused, Seed and Elapsed. TimeSec is the current route clock. SolveMs includes planning, traffic checks and active model ranking. It excludes display, transport and the original policy’s optional shadow inference.

Run these commands inside the extracted package. On Windows replace ./Start-Mac.command with Start-Windows.bat. Use fresh output paths.

```sh
./Start-Mac.command --test
./Start-Mac.command --demo
./Start-Mac.command --batch 2000 600 rollouts.csv > runs.csv
./Start-Mac.command --replay 1086 frames
```

The --batch and --replay commands preserve the original policy for training data and historical replay. Use --compare and --record for paired evaluation. Batch runs stop at 60 simulated seconds and report unfinished runs. The replay writes 25 fps JPEG frames to a new directory. Only the interactive modes start a local server. A seed reproduces the layout and opponent schedules. Planner deadlines use the desktop clock, so timing and choices can vary.

## Rebuild on the Mac

With the personal kitbot and FRC-World-State checkouts beside this planner, cached WPILib 2026.2.1 jars and kitbot desktop JNI libraries, run from the planner root

    ./gradlew --offline -PkitbotStudio=../FRC-Swerve-Kitbot studioJar
    bash tools/live-sim/build.sh

Output is under build/livesim/1086-Live-Sim. The build runs the desktop checks. Windows native libraries come from WPILib Maven. The included pickup-v1.txt is a synthetic-only 97-parameter export trained with the separate FRC-World-Model repository.
