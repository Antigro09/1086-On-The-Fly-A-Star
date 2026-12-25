#!/usr/bin/env bash
# Use the same planner and world-state dependencies as the 2026 robot.
set -euo pipefail
cd "$(dirname "$0")"
root=../../build/observed-v5
kit=../../../FRC-Swerve-Kitbot
fit=../../../FRC-World-State/src/main/java/org/frcworldstate/core
cache="${GRADLE_USER_HOME:-$HOME/.gradle}/caches/modules-2/files-2.1"
mkdir -p "$root"
temp=$(mktemp -d)
trap 'rm -rf "$temp"' EXIT
deps="$kit/.gradle/kitbot-shadow"
cmp "$kit/scripts/motion.sha256" "$deps/motion.sha256"
cp="$deps/a-star.jar:$deps/world-state.jar"
for mod in wpimath wpiutil wpiunits ntcore wpinet; do
  for jar in "$cache/edu.wpi.first.$mod/$mod-java/2026.2.1"/*/*.jar; do cp="$cp:$jar"; done
done
for jar in "$cache"/com.fasterxml.jackson.core/jackson-annotations/*/*/*.jar; do cp="$cp:$jar"; done
for jar in "$cache"/us.hebi.quickbuf/quickbuf-runtime/1.4/*/*.jar; do cp="$cp:$jar"; done
javac --release 17 -cp "$cp" -d "$temp" ./*.java "$fit"/{TrackFit,MotionFit,RollingFit}.java \
    "$kit"/src/main/java/frc/robot/kitbot/{Arena,FuelPlanner}.java
cp pickup-v{1,2}.txt "$temp/"
jar --create --file "$root/policy.jar" --main-class frc.robot.kitbot.V5Worker -C "$temp" .
cp "$deps"/{a-star,world-state}.jar "$root/"
java -cp "$root/policy.jar:$cp" frc.robot.kitbot.LiveSim --test
java -Djava.awt.headless=true -cp "$root/*" frc.robot.kitbot.V5Worker </dev/null
java -Djava.awt.headless=true -cp "$root/*" frc.robot.kitbot.ObservedV5Test
