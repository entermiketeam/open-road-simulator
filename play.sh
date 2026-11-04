#!/usr/bin/env bash
# Starts Open Road Simulator in your web browser.
#   ./play.sh                       # proving ground, sedan
#   ./play.sh -map valley -vehicle suv
cd "$(dirname "$0")/sim"
export PATH="/opt/homebrew/bin:/usr/local/go/bin:$PATH"
exec go run ./cmd/orplay "$@"
