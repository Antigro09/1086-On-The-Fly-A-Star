#!/bin/bash
cd "$(dirname "$0")" || exit 1
exec ./Start-Mac.command --free "${1:-25008}"
