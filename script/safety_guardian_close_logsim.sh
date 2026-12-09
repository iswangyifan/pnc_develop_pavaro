#!/bin/bash

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SCRIPT_DIR" || exit 1

# Canonical closed-loop topic ownership. Fields: topic|policy|consumers|requirement|note
# policy: transform, world_passthrough, discrete, origin_only, live_only.
SAFETY_CLOSE_TOPIC_MANIFEST=(
  '/localization/output|transform|planning,control,guardian|runtime|ego pose'
  '/data_interface/chassis/chassis_info|transform|planning,control,guardian|runtime|ego chassis'
  '/data_interface/chassis/vehicle_body|discrete|planning,control,guardian|runtime|ego body state'
  '/perception/em/prediction|transform|planning,guardian|runtime|obstacles'
  '/pnc/safety/virtual_scene/prediction|transform|guardian|warning|recorded virtual obstacles'
  '/perception/em/lanes|transform|planning,guardian|warning|lane geometry'
  '/perception/em/inner/lidar_trailer_detection|transform|planning,guardian|capability|trailer angle'
  '/perception/em/predictionleadervehicle|transform|planning,guardian|warning|platoon lead vehicle'
  '/perception/em/occ_polygons|transform|planning,guardian|warning|OCC obstacles'
  '/map/routing|world_passthrough|planning|capability|reference-line route'
  '/perception/nn/tlr|transform|planning|warning|traffic lights'
  '/perception/nn/tan|world_passthrough|planning|warning|toll gate'
  '/pnc/panel_cmd|origin_only|planning|origin|recorded panel command disabled; live input only'
  '/psc/state_output|discrete|planning|warning|platoon state'
  '/v2v/localization/output|world_passthrough|planning,guardian|warning|V2V pose'
  '/v2v/data_interface/chassis/chassis_info|world_passthrough|planning|warning|V2V chassis'
  '/v2v/data_interface/chassis/vehicle_body|discrete|planning|warning|V2V body'
  '/v2v/perception/em/inner/lidar_trailer_detection|world_passthrough|guardian|warning|V2V trailer'
  '/pnc/planning|live_only|control,guardian|origin|hybrid replay/live selected at simulation gateway'
  '/pnc/ref_lines|live_only|guardian|origin|hybrid replay/live selected at simulation gateway'
  '/pnc/control|live_only|planning,guardian|origin|hybrid replay/live selected at simulation gateway'
  '/pnc/control_debug|origin_only|debug|origin|recorded debug output'
  '/pnc/safety_control|origin_only|planning|origin|old Safety disabled'
  '/pnc/safety_monitor|origin_only|debug|origin|old monitor disabled'
  '/pnc/safety_guardian|origin_only|debug|origin|recorded Guardian output'
)

safety_close_manifest_maps() {
  local mode="$1" entry topic policy
  for entry in "${SAFETY_CLOSE_TOPIC_MANIFEST[@]}"; do
    IFS='|' read -r topic policy _ <<< "$entry"
    case "$policy" in
      transform|world_passthrough|discrete)
        printf '%s=%s%s\n' "$topic" '/safety_replay' "$topic" ;;
      live_only)
        if [ "$mode" = "hybrid" ]; then
          printf '%s=%s%s\n' "$topic" '/safety_replay' "$topic"
        else
          printf '%s=%s%s\n' "$topic" '/origin' "$topic"
        fi ;;
      origin_only)
        printf '%s=%s%s\n' "$topic" '/origin' "$topic" ;;
    esac
  done
}

safety_close_manifest_preflight() {
  local baginfo_text="$1"
  local entry topic policy consumers requirement note missing_runtime=0
  for entry in "${SAFETY_CLOSE_TOPIC_MANIFEST[@]}"; do
    IFS='|' read -r topic policy consumers requirement note <<< "$entry"
    [[ "$policy" =~ ^(transform|world_passthrough|discrete)$ ]] || continue
    if ! grep -Fq "topic : $topic / count :" <<< "$baginfo_text"; then
      case "$requirement" in
        runtime) echo "Missing full runtime input: $topic ($note; consumers=$consumers)" >&2; missing_runtime=1 ;;
        capability) echo "Warning: full-scenario capability input missing: $topic ($note; consumers=$consumers)" >&2 ;;
        *) echo "Warning: optional/scenario input missing: $topic ($note; consumers=$consumers)" >&2 ;;
      esac
    fi
  done
  return "$missing_runtime"
}

MODE="hybrid"
INPUT_FRAME="vehicle"
EBAG_PATH=""
JUMP_FROM_START="0"
PLAY_SPEED="1.0"
LOOPING="false"
SWITCH_ON_WARNING="false"
HOLD_HNP="false"
CLOSE_AT=""
CLOSE_AT_SEC="-1"
RUN_ID=""
LONGITUDINAL_TAU_SEC="${SAFETY_CLOSE_LONGITUDINAL_TAU_SEC:-0.13}"
INJECT_GUARDIAN_BRAKE=""
INJECT_GUARDIAN_STEER=""
INJECT_START_SEC="5"
INJECT_END_SEC="10"
REINSTALL_ASSETS="false"
MANAGE_NGINX="false"
STOP_NGINX_ON_EXIT="false"
WEB_PORT="8082"
WS_PORT="8765"
CLEAN_STALE="true"
RECORD="false"

usage() {
  echo "Usage: bash script/safety_guardian_close_logsim.sh -b <ebag> [options]"
  echo "  --mode hybrid|full            default: hybrid"
  echo "  (hybrid prewarms planning/control; Guardian uses replay until handoff)"
  echo "  --input-frame vehicle|world   default: vehicle"
  echo "  --switch-on-warning"
  echo "  --hold-hnp                    after SG activation, keep HNP_CONTROL"
  echo "  --close-at 'YYYY-MM-DD HH:MM:SS'  enter closed loop at Beijing bag time"
  echo "  (SG may enter earlier; implies --hold-hnp and ignores recorded driver overrides)"
  echo "  --longitudinal-tau <seconds>   first-order time constant; default 0.13 (90% in ~0.3s), 0 disables"
  echo "  (steer/brake execute on first valid Guardian command; debounce default 0)"
  echo "  --inject-guardian-brake <m/s2>  Guardian deceleration injection"
  echo "  --inject-guardian-steer <deg>   Guardian instantaneous steering injection"
  echo "  --inject-start <seconds>     default: 5"
  echo "  --inject-end <seconds>       default: 10"
  echo "  -s <seconds>                  jump from start"
  echo "  -r <speed>                    playback speed"
  echo "  -l                            loop playback"
  echo "  --reinstall                   reinstall local web assets (optional)"
  echo "  --no-nginx                    do not manage nginx (default)"
  echo "  --stop-nginx-on-exit          stop nginx on exit"
  echo "  --web-port <port>             default: 8081"
  echo "  --ws-port <port>              default: 8765"
  echo "  --clean-stale                 stop stale pavaro processes and clean shared memory before start (default)"
  echo "  --no-clean-stale              refuse to start when stale pavaro exists"
  echo "  --record                      record all local topics to <repo>/_closed_loop_record (opt-in, full ebag)"
}

while [ $# -gt 0 ]; do
  case "$1" in
    -b|--bag) EBAG_PATH="$2"; shift 2 ;;
    --mode) MODE="$2"; shift 2 ;;
    --input-frame) INPUT_FRAME="$2"; shift 2 ;;
    --switch-on-warning) SWITCH_ON_WARNING="true"; shift ;;
    --hold-hnp) HOLD_HNP="true"; shift ;;
    --close-at)
      [ $# -ge 2 ] || { echo "--close-at requires Beijing date/time" >&2; exit 1; }
      [ -n "$2" ] || { echo "--close-at requires Beijing date/time" >&2; exit 1; }
      CLOSE_AT="$2"; shift 2 ;;
    --run-id)
      [ $# -ge 2 ] && [[ "$2" =~ ^[0-9a-f-]{32,36}$ ]] || {
        echo "Invalid internal --run-id" >&2; exit 1;
      }
      RUN_ID="$2"; shift 2 ;;
    --longitudinal-tau) LONGITUDINAL_TAU_SEC="$2"; shift 2 ;;
    --inject-guardian-brake) INJECT_GUARDIAN_BRAKE="$2"; shift 2 ;;
    --inject-guardian-steer) INJECT_GUARDIAN_STEER="$2"; shift 2 ;;
    --inject-start) INJECT_START_SEC="$2"; shift 2 ;;
    --inject-end) INJECT_END_SEC="$2"; shift 2 ;;
    -s) JUMP_FROM_START="$2"; shift 2 ;;
    -r) PLAY_SPEED="$2"; shift 2 ;;
    -l|--loop) LOOPING="true"; shift ;;
    --reinstall) REINSTALL_ASSETS="true"; shift ;;
    --no-nginx) MANAGE_NGINX="false"; shift ;;
    --stop-nginx-on-exit) STOP_NGINX_ON_EXIT="true"; shift ;;
    --web-port) WEB_PORT="$2"; shift 2 ;;
    --ws-port) WS_PORT="$2"; shift 2 ;;
    --clean-stale) CLEAN_STALE="true"; shift ;;
    --no-clean-stale) CLEAN_STALE="false"; shift ;;
    --record) RECORD="true"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if [ -n "$CLOSE_AT" ]; then
  [[ "$CLOSE_AT" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}[[:space:]][0-9]{2}:[0-9]{2}:[0-9]{2}(\.[0-9]+)?$ ]] || {
    echo "--close-at requires YYYY-MM-DD HH:MM:SS (Beijing time)" >&2; exit 1;
  }
  CLOSE_AT_SEC=$(TZ=Asia/Shanghai date -d "$CLOSE_AT" +%s.%N) || exit 1
  CLOSE_AT_EPOCH=${CLOSE_AT_SEC%%.*}
  if (( CLOSE_AT_EPOCH < 946684800 || CLOSE_AT_EPOCH >= 4102444800 )); then
    echo "--close-at must be a bag timestamp between 2000 and 2099" >&2
    exit 1
  fi
  if [ "$LOOPING" = "true" ]; then
    echo "--close-at requires single playback; loop playback is not supported" >&2
    exit 1
  fi
  HOLD_HNP="true"
fi

if [ -z "$EBAG_PATH" ] || [ ! -e "$EBAG_PATH" ]; then
  echo "A valid Pavaro ebag path is required."
  exit 1
fi
if [ "$MODE" != "hybrid" ] && [ "$MODE" != "full" ]; then
  echo "--mode must be hybrid or full"
  exit 1
fi
if [ "$INPUT_FRAME" != "vehicle" ] && [ "$INPUT_FRAME" != "world" ]; then
  echo "--input-frame must be vehicle or world"
  exit 1
fi

is_strict_number() {
  [[ "$1" =~ ^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$ ]]
}

if ! is_strict_number "$LONGITUDINAL_TAU_SEC" ||
    ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(not (math.isfinite(v) and v >= 0))' "$LONGITUDINAL_TAU_SEC"; then
  echo "--longitudinal-tau must be a nonnegative finite decimal number" >&2
  exit 1
fi

if ! is_strict_number "$INJECT_START_SEC" ||
    ! is_strict_number "$INJECT_END_SEC"; then
  echo "Injection window values must be finite decimal numbers" >&2
  exit 1
fi
awk -v start="$INJECT_START_SEC" -v end="$INJECT_END_SEC" \
  'BEGIN { exit !(start >= 0 && end > start) }' || {
  echo "Injection window requires 0 <= --inject-start < --inject-end" >&2
  exit 1
}
if [ -n "$INJECT_GUARDIAN_BRAKE" ]; then
  is_strict_number "$INJECT_GUARDIAN_BRAKE" || {
    echo "--inject-guardian-brake must be a finite decimal number" >&2
    exit 1
  }
  awk -v value="$INJECT_GUARDIAN_BRAKE" 'BEGIN { exit !(value <= 0) }' || {
    echo "--inject-guardian-brake must be <= 0 m/s2" >&2
    exit 1
  }
fi
if [ -n "$INJECT_GUARDIAN_STEER" ] && ! is_strict_number "$INJECT_GUARDIAN_STEER"; then
  echo "--inject-guardian-steer must be a finite decimal number" >&2
  exit 1
fi

PNC_HOME="output/acu-linux-x86_64/debug/pnc"
PLAYER_CONFIG="$PNC_HOME/conf/pnc/simulator/simulator_play_ebag.config"
PLAYER_BACKUP="${PLAYER_CONFIG}.safety_close.bak"
MESSAGE_CONFIG="$PNC_HOME/message/message_buffer.config"
MESSAGE_BACKUP="${MESSAGE_CONFIG}.safety_close.bak"
MIDDLEWARE_TARBALL="middleware.tar.gz"
HTML_ZIP="html.zip"
MIDDLEWARE_ROOT="/middleware"
NGINX_CONF="$MIDDLEWARE_ROOT/nginx/nginx.conf"
FOXGLOVE_DIR="$MIDDLEWARE_ROOT/nginx/foxglove"
DAG_NAME="safety_guardian_close_guardian.dag"
[ "$MODE" = "full" ] && DAG_NAME="safety_guardian_close_full.dag"

# Opt-in full-topic recording (--record). Staging dir lives at the repo root so the
# host-side workbench can collect it; DAG/config are backed up and restored on exit.
DAG_FILE="$PNC_HOME/dag/$DAG_NAME"
DAG_BACKUP="${DAG_FILE}.record.bak"
RECORD_CONFIG="$PNC_HOME/conf/base/record_ebag.config"
RECORD_BACKUP="${RECORD_CONFIG}.record.bak"
RECORD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/_closed_loop_record"

REMAPPER_BIN="$PNC_HOME/bin/ebag_topic_remapper"
if [ ! -x "$REMAPPER_BIN" ]; then
  for candidate in \
    "dependency/linux-x86_64/debug/bin/ebag_topic_remapper" \
    "build/pavaro_alog/build/modules/simulator/safety_guardian_close_loop/ebag_topic_remapper"; do
    if [ -x "$candidate" ]; then
      REMAPPER_BIN="$candidate"
      echo "Using ebag topic remapper fallback: $REMAPPER_BIN"
      break
    fi
  done
fi

for required in "$PNC_HOME/bin/pavaro" "$PLAYER_CONFIG" \
  "$PNC_HOME/dag/$DAG_NAME" \
  "$PNC_HOME/module/safety_guardian_close_loop.module" \
  "$PNC_HOME/lib/libsafety_guardian_close_loop_component.so" \
  "$REMAPPER_BIN"; do
  if [ ! -e "$required" ]; then
    echo "Missing build artifact: $required"
    echo "Run ./build.sh -q -a -t Debug in x86_dev_pnc_container first."
    exit 1
  fi
done
if [ "$MODE" = "hybrid" ]; then
  for required in \
    "$PNC_HOME/module/planning.module" \
    "$PNC_HOME/module/control.module"; do
    if [ ! -e "$required" ]; then
      echo "Missing build artifact: $required"
      echo "Run ./build.sh -q -a -t Debug in x86_dev_pnc_container first."
      exit 1
    fi
  done
fi

remap_ebag() {
  local source_stat cache_key cache_dir remapped_ebag entry
  local -a remap_entries remap_args
  mapfile -t remap_entries < <(safety_close_manifest_maps "$MODE")
  remap_args=()
  for entry in "${remap_entries[@]}"; do
    remap_args+=(--map "$entry")
  done
  source_stat=$(stat -c '%s:%Y' "$EBAG_PATH") || exit 1
  cache_key=$( {
    printf '%s\n' "$EBAG_PATH" "$source_stat"
    printf '%s\n' "${remap_entries[@]}"
  } | sha256sum | awk '{print $1}')
  cache_dir="/tmp/pnc_safety_close/$cache_key"
  remapped_ebag="$cache_dir/remapped.ebag"
  if [ -f "$remapped_ebag" ]; then
    echo "Reusing remapped ebag cache: $remapped_ebag"
    REMAPPED_EBAG="$remapped_ebag"
    return
  fi
  mkdir -p "$cache_dir" || exit 1
  echo "Creating isolated replay ebag: $remapped_ebag"
  "$REMAPPER_BIN" \
    --input "$EBAG_PATH" --output "$remapped_ebag" "${remap_args[@]}" || exit 1
  REMAPPED_EBAG="$remapped_ebag"
}

check_stale_runtime() {
  local stale_pids zombie_pids port_line
  # A killed Pavaro can remain as <defunct> until its parent shell reaps it.
  # Zombies own no sockets or runtime resources and must not block a new run.
  stale_pids=$(ps -eo pid=,stat=,comm= | awk \
    '$3 == "pavaro" && $2 !~ /^Z/ {print $1}')
  zombie_pids=$(ps -eo pid=,stat=,comm= | awk \
    '$3 == "pavaro" && $2 ~ /^Z/ {print $1}')
  if [ -n "$zombie_pids" ]; then
    echo "Ignoring defunct pavaro PID(s): $(echo "$zombie_pids" | tr '\n' ' ')"
  fi
  if [ -n "$stale_pids" ]; then
    if [ "$CLEAN_STALE" != "true" ]; then
      echo "Refusing to start: stale pavaro process found (PID(s): $(echo "$stale_pids" | tr '\n' ' '))."
      echo "Stop it first, or rerun with --clean-stale to stop stale pavaro and clean shared memory."
      exit 1
    fi
    echo "Stopping stale pavaro PID(s): $(echo "$stale_pids" | tr '\n' ' ')"
    kill $stale_pids 2>/dev/null || true
    sleep 1
    stale_pids=$(ps -eo pid=,stat=,comm= | awk \
      '$3 == "pavaro" && $2 !~ /^Z/ {print $1}')
    if [ -n "$stale_pids" ]; then
      echo "Force stopping stale pavaro PID(s): $(echo "$stale_pids" | tr '\n' ' ')"
      kill -9 $stale_pids 2>/dev/null || true
      sleep 1
    fi
  fi
  if [ "$CLEAN_STALE" = "true" ]; then
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
    rm -f /dev/shm/pavaro_inter /dev/shm/sem.pavaro_inter* 2>/dev/null
  fi
  port_line=$(ss -ltnp 2>/dev/null | awk -v port=":$WS_PORT" '$4 ~ port "$" {print; exit}')
  if [ -n "$port_line" ]; then
    echo "Refusing to start: WebSocket port $WS_PORT is already occupied."
    echo "$port_line"
    exit 1
  fi
}

ensure_web_assets() {
  [ "$MANAGE_NGINX" = "true" ] || [ "$REINSTALL_ASSETS" = "true" ] || return 0
  local need_install="false"
  if [ "$REINSTALL_ASSETS" = "true" ] || [ ! -f "$NGINX_CONF" ] || \
     [ ! -f "$FOXGLOVE_DIR/index.html" ]; then
    need_install="true"
  fi
  if [ "$need_install" = "true" ]; then
    [ -f "$MIDDLEWARE_TARBALL" ] && [ -f "$HTML_ZIP" ] || {
      echo "Missing $MIDDLEWARE_TARBALL or $HTML_ZIP; cannot install web assets."
      exit 1
    }
    sudo -n true 2>/dev/null || {
      echo "Passwordless sudo is required to install web assets under $MIDDLEWARE_ROOT."
      exit 1
    }
    echo "Installing Lichtblick web assets under $MIDDLEWARE_ROOT ..."
    sudo tar xzf "$MIDDLEWARE_TARBALL" -C / || exit 1
    sudo mkdir -p "$FOXGLOVE_DIR"
    sudo unzip -o -q "$HTML_ZIP" -d "$FOXGLOVE_DIR" || exit 1
  fi
}

ensure_nginx() {
  [ "$MANAGE_NGINX" = "true" ] || return 0
  if pgrep -f "nginx.*$NGINX_CONF" >/dev/null 2>&1; then
    return 0
  fi
  sudo nginx -t -c "$NGINX_CONF" >/dev/null || exit 1
  sudo nginx -c "$NGINX_CONF" || exit 1
}

configure_message_buffer() {
  [ -f "$MESSAGE_CONFIG" ] || return 0
  cp "$MESSAGE_CONFIG" "$MESSAGE_BACKUP"
  if ! grep -qE '^[[:space:]]*#[[:space:]]*allow_addrs' "$MESSAGE_CONFIG"; then
    sed -i -E 's/^([[:space:]]*)(allow_addrs[[:space:]]*:.*)$/\1#\2/' "$MESSAGE_CONFIG"
  fi
  if ! grep -q 'history : 1' "$MESSAGE_CONFIG"; then
    sed -i -E '/^[[:space:]]*#[[:space:]]*allow_addrs/i\    history : 1' "$MESSAGE_CONFIG"
  fi
}

enable_recording() {
  mkdir -p "$RECORD_DIR"
  cp "$DAG_FILE" "$DAG_BACKUP"
  cp "$RECORD_CONFIG" "$RECORD_BACKUP"
  if ! grep -q 'module/base/record_ebag.module' "$DAG_FILE"; then
    sed -i '0,/^}/s//    module : "module\/base\/record_ebag.module"\n}/' "$DAG_FILE"
  fi
  sed -i -E "s|^([[:space:]]*ebag_name[[:space:]]*:).*|\1 \"closed_loop_record\"|" "$RECORD_CONFIG"
  sed -i -E "s|^([[:space:]]*save_path[[:space:]]*:).*|\1 \"$RECORD_DIR\"|" "$RECORD_CONFIG"
  sed -i -E "s|^([[:space:]]*time_threshold[[:space:]]*:).*|\1 3600|" "$RECORD_CONFIG"
  echo "Recording all local topics to: $RECORD_DIR"
}

PAVARO_PID=""
CLEANUP_DONE="false"

restore_terminal() {
  stty sane 2>/dev/null || true
  printf '\033[?1000l\033[?1002l\033[?1003l\033[?1006l\033[?1015l\033[?1007l\033[?25h\033[?1049l\033>\033[?1l' \
    2>/dev/null || true
}

cleanup() {
  if [ "$CLEANUP_DONE" = "true" ]; then
    return
  fi
  CLEANUP_DONE="true"

  if [ -n "$PAVARO_PID" ] && kill -0 "$PAVARO_PID" 2>/dev/null; then
    echo "Stopping pavaro (PID $PAVARO_PID) ..."
    kill "$PAVARO_PID" 2>/dev/null || true
    sleep 1
    if kill -0 "$PAVARO_PID" 2>/dev/null; then
      kill -9 "$PAVARO_PID" 2>/dev/null || true
    fi
    wait "$PAVARO_PID" 2>/dev/null || true
  fi
  if [ -f "$PLAYER_BACKUP" ]; then
    cp "$PLAYER_BACKUP" "$PLAYER_CONFIG"
    rm -f "$PLAYER_BACKUP"
  fi
  if [ -f "$MESSAGE_BACKUP" ]; then
    cp "$MESSAGE_BACKUP" "$MESSAGE_CONFIG"
    rm -f "$MESSAGE_BACKUP"
  fi
  if [ -f "$DAG_BACKUP" ]; then
    cp "$DAG_BACKUP" "$DAG_FILE"
    rm -f "$DAG_BACKUP"
  fi
  if [ -f "$RECORD_BACKUP" ]; then
    cp "$RECORD_BACKUP" "$RECORD_CONFIG"
    rm -f "$RECORD_BACKUP"
  fi
  if [ "$MANAGE_NGINX" = "true" ] && [ "$STOP_NGINX_ON_EXIT" = "true" ]; then
    sudo nginx -c "$NGINX_CONF" -s quit 2>/dev/null || true
  fi
  restore_terminal
}

handle_signal() {
  local signal_name="$1"
  local exit_code="$2"
  echo "Received $signal_name, stopping Safety Guardian closed-loop simulation ..."
  cleanup
  exit "$exit_code"
}

trap cleanup EXIT
trap 'handle_signal INT 130' INT
trap 'handle_signal TERM 143' TERM
trap 'handle_signal HUP 129' HUP

check_stale_runtime

set +u
source "$PNC_HOME/setup.bash"
set -u
if [ "$MODE" = "full" ]; then
  echo "Checking full closed-loop topic manifest ..."
  BAGINFO_OUTPUT=$(baginfo -f "$EBAG_PATH") || exit 1
  safety_close_manifest_preflight "$BAGINFO_OUTPUT" || {
      echo "Full mode refused: the bag does not provide the required runtime inputs." >&2
      exit 1
    }
fi

ensure_web_assets
ensure_nginx
configure_message_buffer
cp "$PLAYER_CONFIG" "$PLAYER_BACKUP"
remap_ebag

escaped_bag=$(printf '%s' "$REMAPPED_EBAG" | sed 's/[&|]/\\&/g')
sed -i -E "s|^([[:space:]]*ebag_name[[:space:]]*:[[:space:]]*).*$|\\1\"$escaped_bag\"|" "$PLAYER_CONFIG"
sed -i -E "s/^([[:space:]]*jump_from_start[[:space:]]*:).*/\\1 $JUMP_FROM_START/" "$PLAYER_CONFIG"
sed -i -E "s/^([[:space:]]*play_speed[[:space:]]*:).*/\\1 $PLAY_SPEED/" "$PLAYER_CONFIG"
sed -i -E "s/^([[:space:]]*looping[[:space:]]*:).*/\\1 $LOOPING/" "$PLAYER_CONFIG"

# The live Guardian output must never be mixed with the recorded output.
for topic in /pnc/safety_control /pnc/safety_guardian; do
  escaped_topic=$(printf '%s' "$topic" | sed 's|/|\\/|g')
  sed -i -E "s|^([[:space:]]*)#[[:space:]]*(\"$escaped_topic\",?)|\\1\\2|" "$PLAYER_CONFIG"
done
if [ "$MODE" = "full" ]; then
  for topic in /pnc/planning /pnc/ref_lines /pnc/control /pnc/control_debug; do
    escaped_topic=$(printf '%s' "$topic" | sed 's|/|\\/|g')
    sed -i -E "s|^([[:space:]]*)#[[:space:]]*(\"$escaped_topic\",?)|\\1\\2|" "$PLAYER_CONFIG"
  done
fi

export SAFETY_CLOSE_MODE="$MODE"
export SAFETY_CLOSE_INPUT_FRAME="$INPUT_FRAME"
export SAFETY_CLOSE_SWITCH_ON_WARNING="$SWITCH_ON_WARNING"
export SAFETY_CLOSE_HOLD_HNP="$HOLD_HNP"
SAFETY_CLOSE_RUN_ID="$RUN_ID"
if [ -z "$SAFETY_CLOSE_RUN_ID" ]; then
  SAFETY_CLOSE_RUN_ID=$(cat /proc/sys/kernel/random/uuid) || exit 1
fi
export SAFETY_CLOSE_RUN_ID
export SAFETY_CLOSE_AT_SEC="$CLOSE_AT_SEC"
export SAFETY_CLOSE_IGNORE_DRIVER_OVERRIDE="false"
[ -n "$CLOSE_AT" ] && export SAFETY_CLOSE_IGNORE_DRIVER_OVERRIDE="true"
export SAFETY_CLOSE_ACTIVATION_FILE="$SCRIPT_DIR/$PNC_HOME/log/safety_close_activation.json"
export SAFETY_CLOSE_HANDOFF_FILE="$SCRIPT_DIR/$PNC_HOME/log/safety_close_handoff.json"
export SAFETY_CLOSE_GUARDIAN_APPLIED_FILE="$SCRIPT_DIR/$PNC_HOME/log/safety_close_guardian_applied.json"
printf '{"state":"pending","run_id":"%s"}\n' "$SAFETY_CLOSE_RUN_ID" > "$SAFETY_CLOSE_HANDOFF_FILE" || exit 1
printf '{"state":"pending","run_id":"%s"}\n' "$SAFETY_CLOSE_RUN_ID" > "$SAFETY_CLOSE_GUARDIAN_APPLIED_FILE" || exit 1
# A pending marker prevents a missed scheduled switch from falling back to a
# later unrelated Guardian command during evaluation. Always replace stale data.
printf '{"schema":"safety_close.activation.v1","state":"pending","requested_timestamp_sec":%s,"run_id":"%s"}\n' \
  "$CLOSE_AT_SEC" "$SAFETY_CLOSE_RUN_ID" > "$SAFETY_CLOSE_ACTIVATION_FILE" || exit 1
export SAFETY_CLOSE_LONGITUDINAL_TAU_SEC="$LONGITUDINAL_TAU_SEC"
export SAFETY_CLOSE_TRIGGER_DEBOUNCE_SEC="${SAFETY_CLOSE_TRIGGER_DEBOUNCE_SEC:-0}"
if [ -n "$INJECT_GUARDIAN_BRAKE" ]; then export SAFETY_CLOSE_INJECT_GUARDIAN_BRAKE="$INJECT_GUARDIAN_BRAKE"; fi
if [ -n "$INJECT_GUARDIAN_STEER" ]; then export SAFETY_CLOSE_INJECT_GUARDIAN_STEER="$INJECT_GUARDIAN_STEER"; fi
export SAFETY_CLOSE_INJECT_START_SEC="$INJECT_START_SEC"
export SAFETY_CLOSE_INJECT_END_SEC="$INJECT_END_SEC"

WEB_URL="https://traffic-viewer.deepway-inc.com/?ds=foxglove-websocket&ds.url=ws://localhost:${WS_PORT}"
echo "Safety closed-loop mode=$MODE input_frame=$INPUT_FRAME hold_hnp=$HOLD_HNP longitudinal_tau=$LONGITUDINAL_TAU_SEC ebag=$EBAG_PATH replay=$REMAPPED_EBAG inject_brake=${INJECT_GUARDIAN_BRAKE:-off} inject_steer=${INJECT_GUARDIAN_STEER:-off} window=${INJECT_START_SEC}-${INJECT_END_SEC}s"
printf 'Closed-loop web visualization: \033]8;;%s\033\\%s\033]8;;\033\\\n' \
  "$WEB_URL" "$WEB_URL"
echo "WebSocket source: ws://127.0.0.1:$WS_PORT"
echo "Interactive controls: i/f/b/r/l/o/q; press Ctrl+C to force stop."
[ "$RECORD" = "true" ] && enable_recording
"$PNC_HOME/bin/pavaro" -c "dag/$DAG_NAME" <&0 &
PAVARO_PID=$!
wait "$PAVARO_PID"
EXIT_CODE=$?
PAVARO_PID=""
exit "$EXIT_CODE"
