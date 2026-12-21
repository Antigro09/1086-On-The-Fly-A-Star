#!/bin/bash
# macOS Finder entry point. Launch Studio with the NT4 subscriber, never a deploy.
set -euo pipefail
cd "$(dirname "$0")"
export STUDIO_WATCH=1
export STUDIO_PORT="${STUDIO_PORT:-8087}"
exec "./Open A-Star.command"
