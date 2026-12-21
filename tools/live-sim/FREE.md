# 1086 • What happens when the balls move?

The easiest way to see the difference is to watch the orange robot at about 10 seconds in **free-25008.wpilog**. It's heading toward a crossing. V2 trips the traffic guard with 10 balls collected. V3 changes course and finishes all 17 at 22.72 s. Then open **free-25052.wpilog**. V3 gets stuck in traffic with 6 while V2 gets all 14. We need both examples.

## See it in AdvantageScope

1. If you want to keep your current layout, export it. In AdvantageScope 26 use **File → Import Layout → Free-AdvantageScope.json**, then **File → Open Log** and select a free-*.wpilog file. Press Space to play or pause. You can drag the time bar.
2. In **V3 vs V2**, the solid blue robot and cyan route are V3. Orange shows V2. Red ghosts are the two moving opponents. The yellow balls belong to V3's world. The two policies can push different balls, so use the split video to see both worlds. A terminal guard freezes that run while the other keeps going. Ignore later overlaps with a frozen ghost.
3. **FUEL count** compares confirmed pickups. **Ball speed** compares the fastest estimated track with its true speed in m/s. The identity can change. Inspect BallId in the sidebar. **300 ms error** compares two forecasts on V3's exact same camera history. Orange holds the last filtered position, blue rolls it forward and green shows V3's estimated error allowance. At 3.16 s on 25008, the forecast for ball 9 is about 45 cm closer. ScoredId is the earlier selected track, zero when no outcome was scored. Ignore held graph values during those gaps.
4. **Motion** counts opponent impulses, maneuvers and ball retargets. **Opponents** overlays a 550 ms projection. **Sensing** and **Intake & traffic** show observations, misses, deflections and stops. NT:/Sim1086 also includes Tracks, PredictedFuel, DecelMps2, AgeMs, Status, BaselineStatus and Branches.
5. **free-25197.wpilog** shows a close race. Both collect 16, V3 at 16.42 s and V2 at 17.84 s. In **Free-Decisions.html** choose a layout, decision, alternative and individual ball. Look at predicted shift, estimated speed, deceleration, allowance and the change in pickup probability. These are logged inputs and calculations.

For a live comparison, run **Free-Windows.bat** or **Free-Mac.command** in the extracted bundle. Use **File → Connect to Simulator → NetworkTables 4** on localhost and then **Run**. Change Seed or press New field. In the split view cyan circles mark current tracks, mint lines predict 300 ms of travel and mint rings show the allowance. A stationary ball has no line. The yellow pile printed on the 2D background is decorative. The three purple obstacles define this practice arena. The AdvantageScope game model is a visual backdrop. The sim doesn't model ramps, scoring, or the full competition map.

## Why it picks a different route

```mermaid
flowchart LR
  A[Noisy delayed positions] --> B[Per-ball history]
  B --> C[Velocity, drag and allowance]
  A --> D[Opponent XY and velocity]
  C --> E[A* and timed swerve approaches]
  D --> E
  E --> F[12 inputs per ball → 32 tanh → pickup probability]
  C --> G[Uncertainty adjustment]
  F --> G
  G --> H[Compare pickup and follow-up]
  H --> I[Execute first approach]
  D --> J[Brake or evade]
  J --> I
  I --> K[Confirm pickup or observe the miss]
  K --> B
```

* Both policies use the same frozen 449-parameter pickup network and two-step search. V3 adds explicit state estimation and steering. No new neural weights were trained. The separate FRC-World-Model prediction service does not drive the simulated robot.
* V2 originally knew the X coordinate of each crossing. For this test both get delayed, noisy X and Y and the same two-axis alpha-beta opponent filter, route checks and braking logic. V2 keeps its ball smoothing and assumes the smoothed position stays put. The earlier lane experiments are still available via Stress.
* Each world gets the same seed, starting pieces, initial velocities and hidden opponent schedule. The two opponents independently choose speed, direction and pauses every 0.64–2.36 s unless they hit a boundary. They reflect off barriers and each other. They don't react to our robot. Ball motion and range-dependent noise can diverge after different actions. IDs and intake confirmations are idealized. The synthetic sensor sees across the field, samples every 60 ms and delivers 60 ms later. It drops objects and bursts of frames.
* MotionFit uses up to 320 ms of capture-time positions, rejects jitter, resets after large jumps and updates drag on consistent slowing segments. V3 forecasts along the fitted velocity for the shorter of the horizon and the estimated time to stop. With speed v, deceleration a and that shortened time t, distance is v × t − ½ a × t². A missing detection coasts for up to 780 ms from the last sighting. A confirmed intake immediately retires the ID including queued frames.
* The simulator starts some balls rolling, uses three physics steps per 20 ms and models roller contact time, side slip, lane congestion, bumper pushes, ball collisions, wall and post rebounds. Opponents push with a circular bumper approximation. Floor braking starts at 2.2 m/s², the nominal prior also used by the estimator. Restitution is 0.36 for walls and ball pairs. These are assumptions. The estimator clips at the wall, increases uncertainty near a potential impact and fits a new trajectory after a hit. It cannot see a hidden impulse or predict every bounce. No spin or vertical flight is modeled.
* Rough arrival time seeds a moving goal. The actual timed path samples projected ball centers and relative velocity every 40 ms, including wait time and the first leg for follow-ups. A radial allowance uses residuals, age, speed and proximity to robots. Each predicted pickup is multiplied by exp(−1.1 × max(0, allowance in metres − 0.18)). This is a heuristic, not a calibrated probability. A fresh estimate moving the interception point over 37 cm during the middle of a route can trigger braking and replanning.
* The traffic check compares following and stopping. If both look unsafe, the adaptive version checks 16 acceleration directions and three burst lengths, including room to brake after the next control step. The independent referee ends a run before a predicted physical clearance below 25 mm or an invalid static move. A guard is a failed run. This mechanism has access to simulated truth and cannot provide real robot safety.

## Paired test on 200 layouts

Seeds 25000–25199, four policies in rotating order, 800 runs. Each run ends at a clear, guard or 60 s. The 15 s number is a checkpoint, never a strategy timeout. Stops retain the pickups already earned. A timeout can include balls pushed too close to a wall for the modeled intake to reach.

| Policy | Mean at 15 s | Mean at end | Cleared | Guards | Timed out |
|---|---:|---:|---:|---:|---:|
| V2 with 2D traffic | 10.645 | 11.275 | 42 | 147 | 11 |
| Ball memory and scoring only | 11.260 | 11.895 | 45 | 148 | 7 |
| Adaptive evasion only | 12.200 | 14.020 | 73 | 75 | 52 |
| V3 with both | 12.165 | 14.330 | 65 | 78 | 57 |

V3 gained 1.52 FUEL at 15 s over V2. A paired bootstrap resampling 200 layouts 10,000 times gave a 95% interval of +0.91 to +2.14. V3 was ahead on 86, behind on 59 and tied on 55. Against evasion alone, the difference was −0.035 with an interval of −0.46 to +0.395. Keep the evasion-only comparison. There is no clear 15 s benefit to adding memory over that policy yet. Earlier development runs exposed static stops during evasions, so the final comparison includes the new next-step braking test. All final guard failures were traffic related.

V3 took 4.48 ms at p95, 8.79 ms at p99 and up to 19.79 ms for 15,542 desktop planning calls. These include short no-route checks. The planning deadline remains 140 ms. The timing excludes the rest of the loop, perception, live rendering and network delay. This is not a hard 20 ms guarantee or a roboRIO timing test.

## Tracking measured separately

The accuracy replay feeds both estimators the same V2 drive, with the same camera draws, and scores their frozen forecasts 300 ms later. Of 336,725 possible samples, 220 lacked a paired track and 16,572 ended with pickup or termination before scoring. Rows overlap and repeated frames are correlated. Rolling means truth speed above 0.35 m/s at prediction time. Missed means at least 120 ms since capture. Stationary means below 0.01 m/s. Coverage counts how often the actual center landed within the V3 allowance.

| Set | Samples | V2 position RMSE | V3 position RMSE | V3 coverage |
|---|---:|---:|---:|---:|
| All | 319,933 | 12.8 cm | 11.0 cm | 98.4% |
| Rolling | 17,661 | 49.6 cm | 37.7 cm | 78.5% |
| Missed | 85,520 | 13.7 cm | 12.6 cm | 98.1% |
| Rolling and missed | 4,192 | 56.7 cm | 47.2 cm | 70.1% |
| Stationary | 297,490 | 5.4 cm | 6.6 cm | 99.6% |

Rolling speed RMSE fell from a zero-speed baseline of 1.42 to 1.03 m/s. Stationary accuracy got worse and moving-ball errors are still large relative to the mouth. Reacquire before committing to contact. Fit drag, collision and age parameters from real clips before increasing network size. See [vision capture plan](https://github.com/Antigro09/Custom-Vision/blob/main/docs/MOTION.md) and [Java motion API](https://github.com/Antigro09/FRC-World-State/blob/main/docs/MOTION.md).

## Reproduce

Build as in README with FRC-World-State checked out alongside the planner and kitbot. Run from the extracted bundle with Java 17. Choose fresh output paths. Windows uses Start-Windows.bat. The previous Stress and Compare launchers remain independent.

```sh
./Start-Mac.command --test
./Start-Mac.command --free-test 25000 200 paired-free.csv ablate
./Start-Mac.command --accuracy 25000 200 predictions.csv
python3 free_report.py paired-free.csv
./Start-Mac.command --free-record 25008 sample25008 frames
python3 trace.py decisions.html sample25008/trace.csv
```

The results folder includes the original paired CSV, summary and accuracy table. Timing and search cutoffs can vary between machines. This is a desktop exercise with a practice layout. No physical robot or stereo camera was used.
