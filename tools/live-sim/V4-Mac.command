#!/bin/bash
cd "$(dirname "$0")" || exit 1
exec ./Start-Mac.command --v4 "${1:-25188}"
