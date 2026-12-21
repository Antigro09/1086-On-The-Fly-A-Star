#!/bin/bash
cd "$(dirname "$0")" || exit 1
exec ./Start-Mac.command --v5 "${1:-27051}"
