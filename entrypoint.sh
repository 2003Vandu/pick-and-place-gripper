#!/usr/bin/env bash
# Starts broker, dashboard, gripper, vision, orchestrator. Clean shutdown on Ctrl+C / docker stop / end of demo.
source "/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash"
cd /app
export PYTHONPATH=/app:$PYTHONPATH PYTHONUNBUFFERED=1 MQTT_HOST=127.0.0.1
echo "[entrypoint] ROS_DISTRO=$ROS_DISTRO  dashboard: http://localhost:8080"
PIDS=()

cleanup() {
  trap - INT TERM EXIT
  echo "[entrypoint] shutting down children..."
  kill -TERM "${PIDS[@]}" 2>/dev/null
  ( sleep 5; kill -KILL "${PIDS[@]}" 2>/dev/null ) & wd=$!      # watchdog: never hang
  wait "${PIDS[@]}" 2>/dev/null
  kill "$wd" 2>/dev/null
}
trap 'exit 130' INT TERM
trap cleanup EXIT

mosquitto -c config/mosquitto.conf & PIDS+=($!)
python3 -m http.server 8080 -d web >/dev/null 2>&1 & PIDS+=($!)
sleep 1
python3 -m ur5e_pick_place.gripper_iodd_node & PIDS+=($!)
python3 -m ur5e_pick_place.vision_publisher_node & PIDS+=($!)
sleep 2
python3 -m ur5e_pick_place.pick_place_node & PICK=$!; PIDS+=($PICK)

wait $PICK; rc=$?                      # `wait` is interruptible by the traps above
if [ "$KEEP_ALIVE" = "1" ]; then
  echo "[entrypoint] demo finished; KEEP_ALIVE=1 -> dashboard stays up, Ctrl+C to quit"
  while true; do sleep 1 & wait $!; done
fi
echo "[entrypoint] demo finished (exit code $rc)"
exit $rc
