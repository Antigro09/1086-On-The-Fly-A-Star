# 1086 · What changed when the model got to choose

I wanted to see if it would actually pick a different ball once it knew what would be left after the first pickup. My favorite part of this run is at 1.36 seconds. It was planning to go to #5 next. After the first four pickups it went for #3 instead.

## Watch it

1. Import **1086-AdvantageScope.json** in AdvantageScope 26. Export any layout you want to keep first. Open **compare-8107.wpilog** from the example files and select **Model vs original**. Press Play or drag the timeline. No robot, camera, server or Driver Station needed for a recorded run.
2. The solid blue kitbot follows cyan. The orange ghost follows the original selector. Magenta is the model's tentative second route. Red ghosts are traffic. Both selectors face the same traffic on separate copies of the layout. They can't collide with each other or steal each other's balls. Yellow balls in this overlay belong to the model's copy.
3. Switch to **FUEL count**. Blue is the model and orange is the original. On 8107 both get 18. The model completes the last approach at 9.60 s and the original at 12.54 s. The count rises as soon as contact occurs, slightly before the robot settles. Try **compare-1086.wpilog** too. The original wins that one, 14.06 s to 14.64 s.
4. Open **Decision-Replay.html** in a browser. Change the layout, decision, candidate and ball. The colors and numbers come from recorded model activations. The original recommendation shown here uses the model robot’s pose at that decision. After their paths diverge, the independent orange robot can be somewhere else.
5. For a live comparison close other local simulator servers, then launch **Compare-Mac.command** or **Compare-Windows.bat**. In AdvantageScope use File → Connect to Simulator → NetworkTables 4, then select the comparison tab. Press **Run** in the simulator. Change the seed to repeat a field or try New field. Each side stops its own clock on completion. Use Start instead of Compare for live field edits and the World model toggle.

## What it's predicting

    Robot pose + remaining ball centers + obstacles + scripted traffic
                         ↓
    Original candidate + alternative approach points
                         ↓
    Timed A* routes → crossing checks, wait or detour
                         ↓
    For each ball, 6 features → 12 tanh units → 1 sigmoid probability
                         ↓
    Project remaining balls → check follow-ups → rank first actions
                         ↓
    Execute one → observe actual intake sweep → repeat

The predictor uses the frozen 97-parameter [pickup network](https://github.com/Antigro09/FRC-World-Model/blob/main/docs/SIM_PICKUP.md). One forward pass takes closest distance, absolute lateral offset, signed forward offset, speed, absolute turn rate and end distance. Features come from 40 ms route samples plus the endpoint relative to an intake point 0.47 m ahead of center. Position is in meters, speed in m/s and turn rate in rad/s. It estimates the probability of collecting this ball on this route. Summing over tracked balls estimates pickups. The network has no direct motor output.

The search checks up to seven feasible first routes including the original choice when feasible. It prioritizes distinct patches and then tries alternative anchors. Each first route gets up to two follow-up attempts from its predicted stopped pose at the predicted arrival time. The traffic clock advances through both waiting and driving. No ball-count limit is imposed. Planning has a 140 ms desktop budget with a 90% cutoff for expansion. If search runs out of time with a checked incumbent, the original choice survives. Missing weights also leave the original selector in control.

For each ball, let p be the first pickup probability and q the follow-up probability. A ball with p ≥ 0.5 can't be a follow-up anchor. Its remaining probability still contributes to extra pickups. The model assumes a missed ball stays put. Choose the follow-up with the highest extra pickup rate. Score the first route and that follow-up together.

    now = sum(p)
    extra = sum((1 − p) × q)
    cost = drive time + wait time + 0.18 seconds per approach
    score = (now + 0.55 × extra) / (first cost + 0.55 × second cost)

Omit second terms if there's no follow-up. The discount and overhead are design choices. The overhead discourages very short trips and is only part of scoring. The simulator executes the winning first route using the swerve follower with the collision guard active. It discards the forecast after each approach. The separate GRU drive model isn't part of this experiment.

## Decision 1 on seed 8107

| First → tentative next | Expected now | Extra next | Weighted FUEL/s |
| --- | ---: | ---: | ---: |
| #11 → #5 | 3.99 | 6.38 | 2.28 |
| #5 → #17 | 6.00 | 5.00 | 2.14 |
| #9 → #11 (original first choice) | 1.98 | 2.02 | 1.75 |

The original ranked #9 highest by patch value and ETA. The model estimated nearly four on the first pass toward #11, with a 1.32 s drive and no traffic wait. It picked #11 even though #5 offered more balls up front. Only the first action was committed.

## Test results

200 paired layouts, seeds 8100–8299. Training used different seeds. Each policy started with the same balls, pose, two crossing schedules, controller and simulated intake. Execution order rotated. Clearing ends after the last completed approach. The benchmark limit is 60 simulated seconds. All 600 runs cleared with zero guard stops.

| Selector | Mean clear time | Mean picked by 5 s | Mean picked by 10 s | Mean approaches | p95 planning |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original | 16.20 s | 6.77 | 13.26 | 8.46 | 1.27 ms |
| Lookahead with a geometric pickup test | 13.81 s | 8.74 | 14.76 | 6.22 | 11.14 ms |
| Lookahead with the learned pickup model | 13.59 s | 8.86 | 14.78 | 6.10 | 11.22 ms |

The model finished faster than the original on 179 layouts, tied on 4 and lost on 17. The mean saving was 2.61 s (16.1%). Swapping a closest-sample rectangle for the network with the same search saved 0.23 s on average, with 66 wins, 86 ties and 48 losses. Most of the improvement came from searching more routes and comparing follow-ups. The full comparison changes both candidate generation and scoring.

The slowest measured model decision was 19.845 ms on this warmed Mac run. SolveMs covers planning including rollout inference, excluding transport, rendering, loop jitter and the original selector's optional shadow forecast. Earlier development runs exceeded 20 ms. Simulation time excludes CPU time. This is no guarantee of a 20 ms robot loop. The scenes have perfect tracks, known traffic schedules, constrained layout zones and synthetic front intake contact. Field physics and real pickup reliability still need measurement.

## Reproduce

From the extracted package use fresh output names. Replace ./Start-Mac.command with Start-Windows.bat on Windows.

```sh
./Start-Mac.command --test
./Start-Mac.command --compare 8100 200 paired.csv
./Start-Mac.command --record 8107 win
./Start-Mac.command --record 1086 loss
```

The optional final argument frames on --record saves side-by-side frames at 25 fps. The trace stores every scored first action and its best follow-up, with per-ball inputs, probabilities and hidden activations. In the source checkout use Python 3 with `python3 tools/live-sim/trace.py Decision-Replay.html win/trace.csv loss/trace.csv`. The generator verifies the expected totals and ranking formula. In AdvantageScope see /Sim1086/Branches for the ranked alternatives, /Next for the tentative route and /BaselineRobot, /BaselineRoute and /BaselineCollected for the independent reference run.
