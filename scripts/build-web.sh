#!/usr/bin/env bash
# Build the web UI into sim/web/dist (served by `ward-sim serve`).
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/node-env.sh
cd sim/web
[ -d node_modules ] || npm install --no-audit --no-fund
npm run build
