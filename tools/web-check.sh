#!/usr/bin/env bash
# The check in a browser: build/web/ (make wasm) served (tools/serve.mjs),
# opened in headless Chromium with WebGPU on, what the page prints written
# to OUT and shown.
#
#   tools/web-check.sh ["scene.json out.png --webgpu"] [OUT]
#
# Inside nix develop. No window opens (headless).
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
args=${1:-tools/data/scenes/hump.json out.png --webgpu}
out=${2:-out/web-check.txt}
port=${PORT:-8123}
mkdir -p "$(dirname "$out")"
rm -f "$out"
node tools/serve.mjs build/web "$port" "$out" &
server=$!
profile=$(mktemp -d)
# (Headless Chromium draws with SwiftShader, on the CPU, unless told to use
# the GPU through Vulkan.)
chromium --headless=new --no-sandbox --user-data-dir="$profile" --enable-unsafe-webgpu \
    --enable-features=Vulkan --use-angle=vulkan \
    --ignore-gpu-blocklist --enable-logging=stderr --log-level=0 \
    "http://127.0.0.1:$port/?args=${args// /%20}" >"$profile/chromium.log" 2>&1 &
browser=$!
# The server ends when the page has posted its result.
for _ in $(seq 1 "${TIMEOUT:-600}"); do
    kill -0 "$server" 2>/dev/null || break
    sleep 1
done
kill "$browser" "$server" 2>/dev/null || true
wait "$browser" 2>/dev/null || true
if [ ! -s "$out" ]; then
    echo "no result; Chromium said:" >&2
    tail -20 "$profile/chromium.log" >&2
    exit 1
fi
rm -rf "$profile" 2>/dev/null || true
cat "$out"
