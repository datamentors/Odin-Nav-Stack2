#!/bin/bash
# AGX ORIN. Starts an external localiser of the Go2 localiser contract (dm-voice_robot_demo docs/GO2_CONTRACT.md 3c):
# a node that owns TF map -> odom and publishes /localiser/status. The Go2 supervisor calls it after the Odin1 driver is
# up in ODOMETRY mode (custom_map_mode 0) and before ONS2 (whose gate 2 waits for the map TF).
#   ~/odin_test/start_localiser_agx.sh <name> <map>        e.g.  merloc restaurant
#   stop: ~/odin_test/stop_localiser_agx.sh
# One block per localiser below. A new localiser = one more block here + one class in go2_nav_providers.py.
D=$HOME/odin_test; . $D/agx_lib.sh
NAME=${1:?usage: $0 <name> <map>}; MAP=${2:?usage: $0 <name> <map>}
agx_alive driver || { echo "First run: ~/odin_test/start_odin_agx.sh go2"; exit 1; }
grep -Eq '^\s*custom_map_mode:\s*0' "$AGX_CONFIG" || echo "WARNING: $AGX_CONFIG is not in odometry mode (custom_map_mode 0): two nodes may publish map -> odom"
WAIT=${LOC_WAIT_S:-90}

case "$NAME" in
  merloc)
    A=$D/maps/merloc/$MAP
    [ -f "$A/manifest.json" ] || { echo "ERROR: no MERLoc assets for map $MAP ($A/manifest.json; merloc/merloc_build.sh makes them)"; exit 1; }
    # GPU service (same pattern as Florence-2): odin-gpu when its image exists, else the host venv
    PY=${MERLOC_PY:-$HOME/merloc/.venv/bin/python}
    if gpu_in_container; then
      gpu_ensure || { echo "Container $GPU_CTR failed to start"; exit 1; }
      SLOG=$(gpu_log merloc)
      gpu_start merloc "cd $D/merloc && exec ${MERLOC_PY:-$(gpu_perc)/.venv/bin/python} merloc_service.py --assets $A" \
        || { echo "MERLoc service did not start: tail $SLOG"; exit 1; }
    else
      SLOG=$D/logs/merloc_service.log; mkdir -p $D/logs
      pkill -u $(id -u) -f "[m]erloc_service.py" 2>/dev/null; sleep 1
      (cd $D/merloc && setsid nohup $PY merloc_service.py --assets $A > $SLOG 2>&1 < /dev/null &)
    fi
    for i in $(seq 1 60); do sleep 2; curl -sf -m 2 http://127.0.0.1:8760/health >/dev/null && break; done
    curl -sf -m 2 http://127.0.0.1:8760/health >/dev/null || { echo "MERLoc service not ready: tail $SLOG"; exit 1; }
    agx_cp $D/merloc/merloc_relay.py /merloc_relay.py
    ARGS=""; [ -n "${MERLOC_INIT_POSE:-}" ] && ARGS="_init_pose:=$MERLOC_INIT_POSE"   # "x,y,yaw[,z]" of the camera in the map
    agx_start localiser "exec python3 /merloc_relay.py $ARGS" || { echo "relay did not start: tail $(agx_log localiser)"; exit 1; }
    ;;
  *) echo "ERROR: unknown localiser $NAME (known here: merloc)"; exit 1 ;;
esac

# wait for the first accepted fix (the robot must see the mapped area; it may stand still)
for i in $(seq 1 $((WAIT / 2))); do
  sleep 2
  s=$(docker exec $AGX_CTR bash -c 'source /opt/ros/noetic/setup.bash; timeout 3 rostopic echo -n 1 /localiser/status 2>/dev/null' | sed -n 's/^data: //p')
  echo "$s" | grep -q '\\"localised\\": true\|"localised": true' && { echo "OK: localiser $NAME localised on map $MAP"; exit 0; }
done
echo "WARNING: localiser $NAME running but not localised yet after ${WAIT}s: $s"
exit 0
