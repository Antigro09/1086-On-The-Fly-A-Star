#!/bin/bash
# The editor stays offline. Watch Kitbot.command opts in to the display-only NT4 subscriber.
set -euo pipefail
cd "$(dirname "$0")"
port="${STUDIO_PORT:-8086}"
case "$port" in ''|*[!0-9]*) echo "Invalid STUDIO_PORT" >&2; exit 2;; esac
url="http://127.0.0.1:$port"
watch="${STUDIO_WATCH:-0}"
server="${STUDIO_SERVER:-10.10.86.2}"
page="$url/studio"
if [[ "$watch" == 1 ]]; then page="$page#robot"; fi
ready() { curl -q --max-time 1 --noproxy '*' -fsS "$url/api/studio/info" 2>/dev/null | grep -q '"monitor":2'; }
view() { echo "$page"; if [[ "$(uname)" == Darwin && "${STUDIO_NO_OPEN:-0}" != 1 ]]; then open "$page"; fi; }
pid=; bridge=; runtime=; marker="build/watch-$port.pid"
cleanup() {
  if [[ -n "$bridge" ]]; then
    kill "$bridge" 2>/dev/null || true
    if [[ -f "$marker" && "$(cat "$marker")" == "$bridge" ]]; then unlink "$marker"; fi
  fi
  if [[ -n "$pid" ]]; then kill "$pid" 2>/dev/null || true; fi
  if [[ -n "$runtime" && -f "$runtime" ]]; then unlink "$runtime"; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
serve() {
  if [[ "$watch" == 1 ]]; then
    if [[ -f "$marker" ]]; then
      prior=$(cat "$marker")
      if [[ "$prior" =~ ^[0-9]+$ ]] && ps -p "$prior" -o command= | grep -Fq -- "robot_bridge.py --server $server --port $port"; then
        view; exit 0
      fi
    fi
    mkdir -p build
    "${STUDIO_PYTHON:-python3}" tools/robot_bridge.py --server "$server" --port "$port" &
    bridge=$!
    echo "$bridge" > "$marker"
  fi
  view
  if [[ -n "$bridge$pid" ]]; then
    echo 'Keep this window open. Press Control-C to stop.'
    wait "${bridge:-$pid}"
  fi
}
if ready; then serve; exit 0; fi
if [[ -z "${STUDIO_PORT:-}" && "$watch" == 0 ]] &&
   curl -q -s --noproxy '*' --max-time 1 "$url/api/studio/info" | grep -q '"studio":2'; then
  # Keep an older editor running. Use the monitor's port for the updated UI.
  port=8087
  url="http://127.0.0.1:$port"
  page="$url/studio"
  if ready; then serve; exit 0; fi
fi
if curl -q -s --noproxy '*' --max-time 1 "$url/api/studio/info" >/dev/null; then
  echo "Port $port already in use. Close the older Studio window or choose another STUDIO_PORT." >&2
  exit 1
fi
jar=build/libs/AStar-Studio.jar
if [[ ! -f "$jar" || "${STUDIO_REBUILD:-}" == 1 || build.gradle -nt "$jar" ||
      -n "$(find src/dashboard src/main -type f -newer "$jar" -print -quit)" ||
      ../FRC-Swerve-Kitbot/src/main/java/frc/robot/kitbot/FuelPlanner.java -nt "$jar" ]]; then
  if [[ -f ../FRC-Swerve-Kitbot/src/studio/java/frc/robot/kitbot/KitbotSelector.java ]]; then
    ./gradlew --offline -PkitbotStudio=../FRC-Swerve-Kitbot studioJar
  else
    ./gradlew --offline studioJar
  fi
fi
# Java loads some classes lazily. Rebuilding the shared jar while a viewer is open
# must not swap out its classes or mix a newly built UI with an older decoder.
runtime=$(mktemp "build/astudio-$port.XXXXXXXX")
cp "$jar" "$runtime"
java -Xmx160m -jar "$runtime" --port "$port" &
pid=$!
for ((count=0;count<100;count++)); do
  if ready; then serve; exit 0; fi
  if ! kill -0 "$pid" 2>/dev/null; then wait "$pid"; exit 1; fi
  sleep .1
done
echo 'A* Studio did not start. Check Java 17 and the local port.' >&2
exit 1
