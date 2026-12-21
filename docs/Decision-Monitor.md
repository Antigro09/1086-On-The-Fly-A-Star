# 1086 auto notes, why skip the closest ball?

ok so say there’s one ball right by us and 4 a little farther back. i wanted to see when it’s actually worth going for the 4. also if the bot randomly changes its mind i wanna know why.

## the part to look at

open A* Studio, go to **Replay → Target choice** and pause around **0.96 s**. this one's a desktop test. the inputs are made up and the kitbot’s actual Java planner makes the choice.

- **0.96 s** — click #2. it counts #3, #4 and #5 with it. 3.17 m of driving, 9.86 s ETA at the practice settings. score is 0.363. #1 is closer but even its best case is only 0.263. that's why there's no ETA for #1. it already lost before we spent time on a full path.
- **1.40 s** — something crosses in front. the route disappears and the controller holds. the orange box is a depth measurement in the test. we don’t know what the object is.
- **2.16 s** — now it actually wants the single. click #2 again. all 4 places we’d have to stop to reach that group are blocked.
- **3.54 s** — the obstacle clears and it picks the group again. it goes around the fixed obstacle and stops short at 12.12 s. no intake on this base so 0 confirmed pickups.

btw #2 and #5 can both say 4. same balls, 2 different ways to go at them. we don’t have 8 balls.

## how it gets there

the Jetson gives us distance and direction for each tracked ball with valid depth. the kitbot looks up where it was **when the picture was taken**. otherwise if we turn while the image is processing the whole group moves on the map. same idea for the depth obstacles.

it scores a group by how much FUEL is in reach and how long it’ll take to get there. lower confidence or more position uncertainty hurts the score. it gives the current choice a 12% bonus so it won’t keep flipping between two almost identical options. that’s why 0.324 value/sec turns into 0.363 in the ranking. this is the hand-coded planner. no trained world model made this choice.

## what actually ran on the robot

i connected the Mac through the DS port and left the robot disabled. we got 168 Studio packets and 84 local position updates in about 10 seconds. MANUAL, DISARMED, no field origin and no FUEL detections in that recording. this checked the connection and replay. we still need a real camera run and a drive test.

on the Mac the slowest of 3,500 planner trials took 6.77 ms. that’s just the planner test. still need to measure it on the roboRIO 2 with everything running.

## next time

- double-click **Watch Kitbot.command** with the robot disabled. **Review last 10 s** freezes a copy. click **Robot** to get back to live.
- tape out the start, one ball, the group and the obstacle. measure from the same corner every time. check the camera positions against the tape first.
- once the real setup is calibrated and checked, repeat the layout in [SHADOW](https://github.com/Antigro09/FRC-Swerve-Kitbot/blob/main/docs/COMMISSIONING.md). save the WPILOG. i want to see if it picks the same group, how far off the map is in cm, and if it drops the route every time the lane gets blocked.

[Setup, colors and how to reproduce the test](Studio.md#replay-and-live-monitoring)
