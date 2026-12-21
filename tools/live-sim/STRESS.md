# 1086 · What happens when the other robot changes its mind?

I kept running into the same thing in sim. We could plan around both robots really well if we already knew exactly where they would be. So I took that information away. Watch the second crossing at 4 seconds. Both versions have nine balls and they’re trying to get to the same cluster. One brakes and gets another chance to go through.

## Watch it in AdvantageScope

For the recorded demo, use the extracted 1086-Live-Sim folder. No camera, robot, Driver Station or network connection required. Export any current layout you want to keep first. In AdvantageScope 26 use **File → Import Layout → Stress-AdvantageScope.json**, then **File → Open Log → stress-15004.wpilog**. Click the timeline at 4 s and press Play.

| Tab | What to look for |
|---|---|
| V2 vs previous | Solid blue robot and cyan path are v2. Orange ghost and orange path are v1. Red ghosts are traffic. The yellow balls belong to v2. Both robots play independent copies of the layout. Once one stops, its pose freezes. The traffic clock keeps going for the other. |
| FUEL count | Blue is updated, orange is previous. On 15004, v2 brakes at 4.24 s. The previous robot freezes at 4.76 s with 9. V2 finishes at 14.54 s with 18. |
| Forecast | Red is the actual opponent. Magenta is the position estimated 0.55 s ahead from the last measurements. The two can overlap. |
| Sensing | Orange is the actual number of balls left. Blue is the track count. Red is missed detections in the last camera frame, including opponents. A track survives short outages. |
| Intake & traffic | Blue counts braking interventions and orange counts deflections. Red and purple are terminal guard events for v2 and v1. A guard event ends that robot's run. |

**Stress-Decisions.html** opens offline in a browser. Select 15004, then inspect the first choice, #8. The estimate is 4.97 pickups now and 3.73 additional pickups if the robot follows up with #5. Click a different row to see how all 12 inputs, 32 activations and the score change. The patch heuristic at this pose is the original candidate generator. The orange robot is a separate v1 two-step planner. Rank 1 is a decision, and traffic can still interrupt it. See the [training notes and research](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/STRESS_PICKUP.md).

Try the other logs too. 15085 is an example where v1 wins 19–18. The final test includes 17003 (v2 wins 16–8), 17066 (v1 wins 17–16) and 17006 (v2 times out with one left). These five examples were selected to illustrate different outcomes. Use the whole batch to judge performance.

For a live race close other local simulator servers. Launch **Stress-Mac.command** on Apple Silicon with Java 17 or **Stress-Windows.bat** on x64 Windows with WPILib 2026. Import the stress layout. Use **File → Connect to Simulator → NetworkTables 4** and confirm localhost. Press **Run** in the sim. Change the seed to try another field. The two runs share the seed and tick clock. Manual edits are disabled here. The earlier editable Start and clean Compare launchers are still available with 1086-AdvantageScope.json.

## What goes where

    Hidden scene        two changing opponents + actual rolling FUEL
             ↓          sampled every 60 ms, delivered 60 ms later
    Observed state      noisy centers, velocity estimates, observation age and scatter
             ↓          measured robot pose and known obstacles
    Timed A*            up to 7 first routes, 2 second attempts per first route
             ↓          sample front intake relative to each tracked ball
    Pickup model        12 inputs → 32 tanh → sigmoid → pickup chance per ball
             ↓          score expected first and extra pickups per weighted second
    Execute             first route only, check crossing risk every 20 ms
             ↓          brake, replan or complete the approach
    Simulated roller    contact, grip, crowding, rebound, confirmation → next observation

The fixed six geometry and motion inputs remain. Six more describe closing speed, sideways slip, roller contact time, nearby FUEL, track age and scatter. The shared network has 449 parameters. The [two-step score](MODEL.md) still discounts the follow-up by 0.55. A pickup requires physical contact and roller travel in the simulator. A predicted pickup never awards a point. Other moving balls are re-observed after the first route.

## How hard is the test?

* Each opponent stays in one crossing lane. A hidden seeded process changes target velocity every 0.48–2.22 s and can pause, reverse or accelerate up to 3.4 m/s². The speed target is at most 2.85 m/s. The controller receives estimates from delayed frames. Only the environment, independent collision check and display can query the true path.
* Ball center noise has standard deviation 0.013 m plus 0.0045 times range in meters per axis. Individual ball misses start at 10% and increase with range up to 33%. Lane position noise is 0.023 m with 9% individual misses. Each frame also has a 2.2% chance to start a burst of 2–5 lost frames. Keying the disturbances by seed, time and ID keeps later draws aligned even after the robots diverge. Range and remaining balls can still differ. The setup has 0.36 s of initial observation history.
* Smoothed ball tracks expire after 0.54 s. Confirmation clears delayed duplicates. Opponent position and speed use an alpha-beta filter. Either track older than 0.40 s blocks a new plan. Both stressed controllers initially schedule their crossings with a constant-velocity estimate. The updated controller also checks a range of future positions up to 1.32 s ahead when nearing the last point it can brake outside the lane. It can hold or brake and retry. If a stop is inside the extra A* margin, the simulator checks a 9 cm escape from rest outside the traffic lanes. On each 20 ms tick an independent referee freezes a run if the next swept clearance would go below 25 mm or cross a fixed barrier. This counts as a failure even if the robot already picked up several balls.
* The planar model uses [FIRST’s 15 cm FUEL diameter](https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm) and three contact steps per 20 ms. Approximate roller grip drops with off-center entry and sideways slip. A ball must draw 0.125 m at up to 3.1 m/s to count. Each of three roller zones takes 94 ms to feed again. Balls can bounce off the chassis, walls, posts and other balls. Rolling deceleration is 2.2 m/s². These are test assumptions to measure on our intake. There is no inventory cap.

We still assume known robot pose, a field-wide set of stable track IDs and perfect association of confirmed pickups. No camera frustum, opponent ball handling, sensor image formation, spin, vertical bounce, motor loading, full field mesh or real intake calibration. The render is a reference. The simulation checks three fixed barriers and field boundaries. All results below are desktop-only.

## Final comparison

200 independent layouts (17000–17199), four conditions, 800 runs. Same initial FUEL and pose within each layout. Stress conditions share the same traffic, sensing model and roller. Execution order rotates by layout. Clean uses the old environment as a diagnostic. Previous keeps the old pickup weights and search, with the shared observation adapter replacing privileged inputs. Reactive keeps those weights and adds the crossing response and restart logic. Updated changes the pickup model as well.

| Configuration | FUEL at 5 s | At 10 s | At 15 s | Cleared by 60 s | Guard stops | Timeouts |
|---|---:|---:|---:|---:|---:|---:|
| Clean v1 | 9.29 | 14.74 | 16.30 | 200 | 0 | 0 |
| Previous in stress | 6.75 | 8.99 | 9.39 | 22 | 173 | 5 |
| Reactive with v1 | 6.28 | 10.48 | 13.29 | 165 | 15 | 20 |
| **Updated in stress** | **6.41** | **10.93** | **13.79** | **180** | **7** | **13** |

The robot gives up some early pickups. At 15 s v2 was ahead on 141 layouts, tied on 31 and behind on 28. Mean paired gain over previous was 4.405 FUEL with a 95% paired bootstrap interval of 3.68 to 5.095. Holding reactive behavior fixed, the new pickup head gained 0.50 FUEL (0.145 to 0.85). The biggest change came from reacting to crossings. All seven v2 guard stops were traffic conflicts. All thirteen timeouts had one ball left. Getting that last ball without getting stranded in a lane is still a problem.

The clock stops for each failed run and its last count carries forward. The 15 s point is a comparison checkpoint. The solver has no match clock. Every run gets up to 60 simulated seconds. Mean initial count was 16.47. Results are conditional on this small practice-layout generator. They do not estimate match performance.

Across 7,931 v2 planning attempts on this Mac, p95 was 8.308 ms. One took over 20 ms (20.249 ms). Attempts include retries that did not find a route. This timing covers the planner and ranking, excludes rendering, loop jitter, sensors, the reactive monitor and network transport, and is not a hard deadline. The desktop search budget is 140 ms. Simulation time excludes computation. Do not use this as a roboRIO benchmark.

## Reproduce

Run inside the extracted package with fresh paths. The Windows equivalent is Start-Windows.bat. Use the Python report from the source folder or package.

```sh
./Start-Mac.command --test
./Start-Mac.command --stress-test 17000 200 new-runs.csv
python3 report.py new-runs.csv
./Start-Mac.command --stress-record 15004 win frames
./Start-Mac.command --stress-record 15085 loss
python3 trace.py replay.html win/trace.csv loss/trace.csv
```

The optional frames argument saves 25 fps JPEGs. The report rejects mismatched, missing and duplicate runs. It uses 10,000 paired resamples of layouts for the intervals. Timings and choices can vary with host deadlines. See [raw summary](results/stress-results.json). Development used other seeds, including 15000–15199 where a stop could leave us clear of the wall but inside the extra planner padding. The restart check is covered by a regression test. Model fitting used a separate set of 975 layouts with at least one completed approach.
