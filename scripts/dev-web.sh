#!/usr/bin/env bash
# Hot-reloading UI on http://localhost:5173 (proxies /api to `ward-sim serve` on :8000).
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/node-env.sh
cd sim/web
[ -d node_modules ] || npm install --no-audit --no-fund
npm run dev
