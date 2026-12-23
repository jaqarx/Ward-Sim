# Source this to put the project-local Node.js (from the nodejs-wheel dev dependency) on PATH.
#   source scripts/node-env.sh
_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
_nb="$(ls -d "$_root"/.venv/lib/python3*/site-packages/nodejs_wheel/bin 2>/dev/null | head -1)"
if [ -z "$_nb" ]; then
  echo "project Node.js not found: run 'uv sync' first" >&2
  return 1 2>/dev/null || exit 1
fi
_nm="$(cd "$_nb/../lib/node_modules" && pwd)"
_wrap="$_root/.venv/node-bin"
mkdir -p "$_wrap"
# The wheel's npm/npx launchers resolve their CLI with a wrong relative path, so wrap them.
printf '#!/bin/sh\nexec "%s/node" "%s/npm/bin/npm-cli.js" "$@"\n' "$_nb" "$_nm" > "$_wrap/npm"
printf '#!/bin/sh\nexec "%s/node" "%s/npm/bin/npx-cli.js" "$@"\n' "$_nb" "$_nm" > "$_wrap/npx"
chmod +x "$_wrap/npm" "$_wrap/npx"
export PATH="$_wrap:$_nb:$PATH"
