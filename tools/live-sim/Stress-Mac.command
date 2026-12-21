#!/bin/bash
cd "$(dirname "$0")" || exit 1
exec ./Start-Mac.command --stress "${1:-15004}"
