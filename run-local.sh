#!/usr/bin/env bash
# Run everything the course serves, on this laptop.
#
# House convention: every 3VN product ships a run-local.sh plus a
# .claude/launch.json pointing at it.
#
#   course site   http://localhost:8109/   the rendered course, served by the
#                                          production nginx config
#   learner       behind the site at /api/ sign-in and saved progress; only
#                                          when Google credentials are set
#   fleet view    http://localhost:8091/   robots that report in
#   robot         http://localhost:8106/vnc.html   the SO-101 in headless
#                                          Gazebo, with RViz
#   dashboard     http://localhost:8107/   the robot's live dashboard
#   monitoring    http://localhost:3000/   Grafana, with --monitoring
#
# Options:
#   --site-only     the site (and learner) only: no Docker image for ROS
#   --no-robot      skip Gazebo, RViz and the dashboard
#   --monitoring    also start the OpenTelemetry collector, VictoriaMetrics
#                   and Grafana (monitoring/compose.yml)
#   --world NAME    the Gazebo world (default so101_bench: the cube and the
#                   overhead camera)
#
# Ctrl-C stops everything this script started.
#
# Settings live in .env.local (git-ignored). For sign-in, add
#   GOOGLE_CLIENT_ID=...  GOOGLE_CLIENT_SECRET=...
# from a Google OAuth client whose redirect URI includes
#   http://localhost:8109/api/auth/google/callback
# The learner's two keys are generated into .env.local the first time.
# Without the Google pair the site runs without the Sign in button, which
# is how the course behaves when the learner service does not answer.
set -euo pipefail
cd "$(dirname "$0")"
ROOT="$PWD"

SITE_PORT=8109
LEARNER_PORT=8090
FLEET_PORT=8091
SITE_CONTAINER=threevn-site-local
LOCAL="$ROOT/.local"
LOGS="$LOCAL/logs"

SITE_ONLY=0
ROBOT=1
MONITORING=0
WORLD=so101_bench
while [ $# -gt 0 ]; do
  case "$1" in
    --site-only) SITE_ONLY=1; ROBOT=0 ;;
    --no-robot) ROBOT=0 ;;
    --monitoring) MONITORING=1 ;;
    --world) WORLD="${2:?--world needs a name}"; shift ;;
    -h|--help) sed -n '2,36p' "$0"; exit 0 ;;
    *) echo "unknown option: $1 (try --help)" >&2; exit 2 ;;
  esac
  shift
done

mkdir -p "$LOGS" "$LOCAL/bin" "$LOCAL/learner"

if [ -f .env.local ]; then
  set -a
  # shellcheck disable=SC1091
  source .env.local
  set +a
fi

say() { printf '  %s\n' "$*"; }

port_free() {
  if lsof -nP -iTCP:"$1" -sTCP:LISTEN >/dev/null 2>&1; then
    echo "port $1 is already in use ($2). Stop whatever holds it, or run ./run-local.sh --help." >&2
    lsof -nP -iTCP:"$1" -sTCP:LISTEN >&2 || true
    exit 1
  fi
}

# -- cleanup on exit ----------------------------------------------------
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo ""
  say "stopping..."
  for pid in "${PIDS[@]:-}"; do
    [ -n "$pid" ] && kill "$pid" 2>/dev/null || true
  done
  docker rm -f "$SITE_CONTAINER" >/dev/null 2>&1 || true
  if [ "$ROBOT" = 1 ]; then make --no-print-directory stop >/dev/null 2>&1 || true; fi
  if [ "$MONITORING" = 1 ]; then docker compose -f monitoring/compose.yml down >/dev/null 2>&1 || true; fi
  say "stopped. Logs are in .local/logs/."
}
trap cleanup INT TERM EXIT

# -- Docker ---------------------------------------------------------------
if ! docker info >/dev/null 2>&1; then
  say "starting Docker Desktop..."
  open -a Docker
  until docker info >/dev/null 2>&1; do sleep 2; done
fi

# -- course site ------------------------------------------------------------
port_free "$SITE_PORT" "the course site"
say "building the course site (make site)..."
make --no-print-directory site >"$LOGS/site-build.log" 2>&1 \
  || { echo "make site failed; see .local/logs/site-build.log" >&2; tail -20 "$LOGS/site-build.log" >&2; exit 1; }
grep -E "course ok|pages ->" "$LOGS/site-build.log" | sed 's/^/    /' || true

# The production nginx config and headers, plus the laptop-only /api/
# location (docker/nginx/local/). `make site` recreates site/, so the
# container mounts the directory, not a copy.
docker rm -f "$SITE_CONTAINER" >/dev/null 2>&1 || true
docker run -d --rm --name "$SITE_CONTAINER" \
  -p "127.0.0.1:$SITE_PORT:80" \
  --add-host host.docker.internal:host-gateway \
  -v "$ROOT/site:/usr/share/nginx/html:ro" \
  -v "$ROOT/docker/nginx/default.conf:/etc/nginx/conf.d/default.conf:ro" \
  -v "$ROOT/docker/nginx/headers.conf:/etc/nginx/snippets/headers.conf:ro" \
  -v "$ROOT/docker/nginx/local:/etc/nginx/snippets/local:ro" \
  nginx:1.30-alpine >/dev/null

# -- Go services (learner, fleet) -----------------------------------------
# Built to a binary rather than `go run`, so stopping it stops it (go run
# leaves its child behind). On macOS, two fixes for this Go: link
# externally, because Go's internal linker emits no LC_UUID and dyld
# refuses the binary; then sign it again ad hoc, because the external
# link leaves an invalid signature and the kernel kills it (SIGKILL).
GO_LDFLAGS=""
[ "$(uname)" = "Darwin" ] && GO_LDFLAGS="-linkmode=external"
build_go() { # dir, cmd, output
  (cd "$1" && go build -ldflags="$GO_LDFLAGS" -o "$3" "./cmd/$2") >"$LOGS/$2-build.log" 2>&1 \
    || { echo "building $2 failed; see .local/logs/$2-build.log" >&2; tail -20 "$LOGS/$2-build.log" >&2; exit 1; }
  if [ "$(uname)" = "Darwin" ]; then codesign -s - -f "$3" >>"$LOGS/$2-build.log" 2>&1; fi
}
new_key() { openssl rand -base64 48 | tr -d '\n'; }

LEARNER_STATE="off: set GOOGLE_CLIENT_ID and GOOGLE_CLIENT_SECRET in .env.local"
if [ -n "${GOOGLE_CLIENT_ID:-}" ] && [ -n "${GOOGLE_CLIENT_SECRET:-}" ]; then
  if ! command -v go >/dev/null; then
    LEARNER_STATE="off: Go is not installed"
  else
    port_free "$LEARNER_PORT" "the learner service"
    # The ID key names each learner's file and must never change, so it is
    # generated once and kept; the session key may be rotated freely.
    for k in LEARNER_SESSION_KEY LEARNER_ID_KEY; do
      if [ -z "${!k:-}" ]; then
        printf '%s=%s\n' "$k" "$(new_key)" >>.env.local
        export "$k=$(grep "^$k=" .env.local | tail -1 | cut -d= -f2-)"
      fi
    done
    build_go vps/learner learner "$LOCAL/bin/learner"
    LEARNER_PUBLIC_URL="http://localhost:$SITE_PORT" LEARNER_ALLOW_HTTP=1 \
      LEARNER_DATA_DIR="$LOCAL/learner" PORT="$LEARNER_PORT" \
      "$LOCAL/bin/learner" >"$LOGS/learner.log" 2>&1 &
    PIDS+=($!)
    LEARNER_STATE="on, behind the site at /api/ (data in .local/learner/)"
  fi
fi

FLEET_STATE="off: Go is not installed"
[ "$SITE_ONLY" = 1 ] && FLEET_STATE="off: --site-only"
if [ "$SITE_ONLY" = 0 ] && command -v go >/dev/null; then
  port_free "$FLEET_PORT" "the fleet view"
  build_go vps/fleet fleet "$LOCAL/bin/fleet"
  FLEET_INGEST_TOKEN="${FLEET_INGEST_TOKEN:-$(new_key)}" PORT="$FLEET_PORT" \
    "$LOCAL/bin/fleet" >"$LOGS/fleet.log" 2>&1 &
  PIDS+=($!)
  FLEET_STATE="http://localhost:$FLEET_PORT/"
fi

# -- the robot -------------------------------------------------------------
# Run through `docker compose exec -T`: the Makefile's run targets ask for
# a terminal, which a background job does not have. `-o build` because the
# workspace was just built once, here.
NO_TTY='docker compose -f docker/compose.yml exec -T ros bash -lc'
if [ "$ROBOT" = 1 ]; then
  # The dev container publishes 8106 and 8107 itself and stays up between
  # runs, so they are only checked when it is not already running.
  if [ -z "$(docker compose -f docker/compose.yml ps -q ros 2>/dev/null)" ]; then
    port_free 8106 "noVNC (RViz)"
    port_free 8107 "the dashboard"
  fi
  if ! docker image inspect threevn-robotics-dev:local >/dev/null 2>&1; then
    say "first run: building the ROS image (make setup). This takes a while."
    make --no-print-directory setup
  fi
  say "starting the dev container and building the workspace..."
  make --no-print-directory up >"$LOGS/up.log" 2>&1
  make --no-print-directory build >"$LOGS/build.log" 2>&1 \
    || { echo "make build failed; see .local/logs/build.log" >&2; tail -20 "$LOGS/build.log" >&2; exit 1; }
  make --no-print-directory -o build play WORLD="$WORLD" RUN_TTY="$NO_TTY" >"$LOGS/robot.log" 2>&1 &
  PIDS+=($!)
  say "waiting for Gazebo and the arm controller..."
  for _ in $(seq 1 90); do
    grep -q "Configured and activated arm_controller" "$LOGS/robot.log" 2>/dev/null && break
    sleep 2
  done
  make --no-print-directory -o build dash RUN_TTY="$NO_TTY" >"$LOGS/dashboard.log" 2>&1 &
  PIDS+=($!)
fi

if [ "$MONITORING" = 1 ]; then
  say "starting monitoring (collector, VictoriaMetrics, Grafana)..."
  docker compose -f monitoring/compose.yml up -d >"$LOGS/monitoring.log" 2>&1
fi

# -- where everything is ------------------------------------------------
echo ""
say "course site   http://localhost:$SITE_PORT/"
say "learner       $LEARNER_STATE"
say "fleet view    $FLEET_STATE"
if [ "$ROBOT" = 1 ]; then
  if grep -q "Configured and activated arm_controller" "$LOGS/robot.log"; then
    say "robot         http://localhost:8106/vnc.html  (world: $WORLD)"
  else
    say "robot         still starting, or failed: see .local/logs/robot.log"
  fi
  say "dashboard     http://localhost:8107/"
  say "              then, in another terminal: make grasp | make camera | make drive"
fi
[ "$MONITORING" = 1 ] && say "grafana       http://localhost:3000/"
echo ""
say "logs in .local/logs/. Ctrl-C stops everything."

# Stay up until Ctrl-C. A bare `wait` returns at once when nothing here
# runs in the background -- --site-only, where the site is a container --
# and the exit trap would then stop what was just started.
while :; do sleep 86400 & wait $!; done
