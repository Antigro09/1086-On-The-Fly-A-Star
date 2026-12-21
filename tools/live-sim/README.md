# 1086 live replanning

Extract the whole folder. Use Start-Windows.bat on x64 Windows with WPILib 2026 or Start-Mac.command on Apple Silicon with Java 17. Close other local NT servers before starting. No DS required.

1. In AdvantageScope 26, export any layout you want to keep, then File → Import Layout → 1086-AdvantageScope.json.
2. File → Connect to Simulator → NetworkTables 4. The default NT4 shortcut is Ctrl+Shift+K or Cmd+Shift+K. Check for 127.0.0.1.
3. In Live A*, press Run. While the robot moves, click near the lower right corner about a meter inside the field. Drag the orange goal back across the field. The cyan trajectory in AdvantageScope should change while the blue robot keeps its current position.
4. Drag a red obstacle into the route. An unreachable goal clears the route. Move the goal or obstacle away to recover. Pause lets you edit without advancing time. Reset restores the starting scene and pauses.
5. Try Choose FUEL. Click to add balls or drag a yellow ball. The kitbot selector picks an approach on each edit. This tests one approach at a time. Reset to repeat. There's no simulated intake.

The field art is a backdrop. Only boundaries and red circles count for collision checks. AdvantageScope shows centers as ghost robots, so use the editor for obstacle sizes. NT4 /Sim1086 carries Robot, Goal, Fuel, Obstacles and Route as Pose2d arrays, plus SpeedMps, Replan, SolveMs, SelectedFuel, TimeSec and Status. SolveMs measures planning only. TimeSec restarts on replans.

The editor supplies ground truth in meters. A* and the timed swerve follower run against idealized 20 ms kinematics. This skips camera inference, wheel slip, motor electronics and the robot program. No robot connection or deploy step. A learned model can later score candidate actions against this baseline.

## Rebuilding on the Mac

With the personal kitbot checkout beside the planner, cached WPILib 2026.2.1 jars and kitbot desktop JNI libraries, run from the planner root:

    ./gradlew --offline -PkitbotStudio=../FRC-Swerve-Kitbot studioJar
    bash tools/live-sim/build.sh

Output is under build/livesim/1086-Live-Sim. The build runs the desktop checks. Windows native libraries come from WPILib Maven.
