#!/bin/bash
cd "$(dirname "$0")" || exit 1
exec java -Djava.library.path=mac -cp 'lib/*' frc.robot.kitbot.LiveSim "$@"
