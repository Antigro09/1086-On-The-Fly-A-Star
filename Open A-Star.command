#!/bin/bash
# Local viewer only. No hardware connection, no deploy.
set -euo pipefail
cd "$(dirname "$0")"
port="${STUDIO_PORT:-8086}"
case "$port" in ''|*[!0-9]*) echo "Invalid STUDIO_PORT" >&2; exit 2;; esac
url="http://127.0.0.1:$port"
ready() { curl -q --max-time 1 --noproxy '*' -fsS "$url/api/studio/info" 2>/dev/null | grep -q '"studio":2'; }
view() { echo "$url/studio"; if [[ "$(uname)" == Darwin ]]; then open "$url/studio"; fi; }
if ready; then view; exit 0; fi
jar=build/libs/AStar-Studio.jar
if [[ ! -f "$jar" || "${STUDIO_REBUILD:-}" == 1 ]]; then
  if [[ -f ../FRC-Swerve-Kitbot/src/studio/java/frc/robot/kitbot/KitbotSelector.java ]]; then
    ./gradlew --offline -PkitbotStudio=../FRC-Swerve-Kitbot studioJar
  else
    ./gradlew --offline studioJar
  fi
fi
java -Xmx160m -jar "$jar" --port "$port" &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
for ((count=0;count<100;count++)); do
  if ready; then view; echo 'Keep this window open. Press Control-C to stop.'; wait "$pid"; exit; fi
  if ! kill -0 "$pid" 2>/dev/null; then wait "$pid"; exit 1; fi
  sleep .1
done
echo 'A* Studio did not start. Check Java 17 and the local port.' >&2
exit 1
