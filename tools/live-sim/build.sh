#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
base=build/livesim
dest=$base/1086-Live-Sim
mkdir -p "$dest"/{mac,win,lib} "$base/classes"
cache=$HOME/.gradle/caches/modules-2/files-2.1
v=2026.2.1
cp build/libs/AStar-Studio.jar "$cache"/us.hebi.quickbuf/quickbuf-runtime/1.4/*/*.jar "$dest/lib/"
for m in wpimath wpiunits; do
  cp "$cache/edu.wpi.first.$m/$m-java/$v"/*/*.jar "$dest/lib/"
done
for m in wpiutil wpinet ntcore; do
  cp "$cache/edu.wpi.first.$m/$m-java/$v"/*/*.jar "$dest/lib/"
  cp ../FRC-Swerve-Kitbot/build/jni/release/lib"$m"{,jni}.dylib "$dest/mac/"
  zip="$base/$m.zip"
  test -s "$zip" || curl -fsSL "https://frcmaven.wpi.edu/artifactory/api/download/release/edu/wpi/first/$m/$m-cpp/$v/$m-cpp-$v-windowsx86-64.zip" -o "$zip"
  unzip -joq "$zip" '*.dll' -d "$dest/win"
done
unzip -joq "$zip" LICENSE.md ThirdPartyNotices.txt -d "$dest/lib"
cp NOTICE LICENSE "$dest"
cp tools/live-sim/{STRESS.md,report.py,trace.html,trace.py,Stress-Mac.command,Stress-Windows.bat,Stress-AdvantageScope.json,Compare-Mac.command,Compare-Windows.bat,Start-Mac.command,Start-Windows.bat,1086-AdvantageScope.json,MODEL.md,README.md} src/*/resources/dashboard/field-license.txt "$dest/"
mkdir -p "$dest/results"
cp tools/live-sim/results/stress-results.json "$dest/results/"
javac --release 17 -cp "$dest/lib/*" -d "$base/classes" tools/live-sim/*.java
cp tools/live-sim/pickup-v{1,2}.txt "$base/classes/"
jar --create --file "$dest/lib/LiveSim.jar" -C "$base/classes" .
cd "$dest"
java -Djava.library.path=mac -cp 'lib/*' frc.robot.kitbot.LiveSim --test
