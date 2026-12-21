#!/bin/bash
cd "$(dirname "$0")" || exit 1
exec ./Start-Mac.command --versus "${1:-8107}"
