# UR5e Pick & Place — ROS 2 Lyrical, IODD Gripper, MQTT
 
A simulated **UR5e** robot picks objects found by a simulated camera and places them in a bin.
The gripper (**TwoGrip TG-200**) is controlled over **MQTT**, and its bit layout and parameters are **read from the IODD XML file at startup** (nothing is hardcoded).
Everything runs in **one Docker container with one command**.
 
## 1. Run it
 
```bash
docker compose up --build
```
Then open the live dashboard: **http://localhost:8080**
 
* The demo takes about 1 minute and ends with the line `DONE picked=['obj_1', 'obj_2', 'obj_6'] failed=[] misses=1 retries=2`.
* After the demo the container stays up so you can look at the dashboard (`KEEP_ALIVE=1`). Press **Ctrl+C** to stop; all processes are shut down cleanly (SIGTERM to children, 5 s watchdog).
* Options (environment variables in `docker-compose.yml`): `SPEED=4` (faster), `INJECT_MISS=0 INJECT_DROP=0` (no faults), `KEEP_ALIVE=0` (exit when done).
* Without compose: `docker build -t ur5e-pp . && docker run --rm -it --init -p 8080:8080 -p 9001:9001 ur5e-pp`
 
**ROS version:** ROS 2 **Lyrical Luth**. Base image `ros:lyrical-ros-base`; the container prints `ROS_DISTRO=lyrical` on start.
A real run is saved in `run_log.txt`.
 
> Tip: do not click the dashboard test buttons while the demo is running — they send gripper commands that interfere with the robot.
 
## 2. How it works
 
```
vision_publisher_node ── /vision/detections + TF (camera_link) ──▶ pick_place_node ── /joint_states, TF tool0
                                                                         │  ▲
                                                           MQTT topics   ▼  │
                                                              gripper_iodd_node  (reads iodd/*.xml)
                                                                         ▲
                                                                  web dashboard (MQTT over websocket)
```
 
| Node | What it does |
|---|---|
| `vision_publisher_node` | Publishes 6 candidate objects in `camera_link` with confidence + valid flag, and the static TF `base_link → camera_link`. Three are deliberately bad: low confidence, out of reach, invalid. |
| `gripper_iodd_node` | Parses the IODD, simulates the gripper, and exposes process data and parameters on MQTT. |
| `pick_place_node` | Filters detections, transforms them to `base_link` (TF), computes the arm motion, runs the pick-and-place state machine and talks to the gripper only via MQTT. |
 
**Pick-and-place sequence:** `Home → Pre-Grasp → Grasp → Close → Verify Grip → Lift → Place → Open → Retreat → Home`
 
## 3. IODD mapping (all read from the XML)
 
| Process data | Name | Subindex | Bit |
|---|---|---|---|
| Out (command) | `CmdClose` | 1 | 0 |
| Out (command) | `CmdOpen` | 2 | 1 |
| In (status) | `PartGripped` | 1 | 0 |
| In (status) | `GripperOpen` | 2 | 1 |
| In (status) | `GripperClosed` | 3 | 2 |
 
| Parameter | Index | Access | Default |
|---|---|---|---|
| `GrippingForce` (UInt8) | 64 | rw | 50 |
| `CycleCounter` (UInt32) | 65 | **ro** | 0 |
| `SystemCommand` (130 = restore factory defaults) | 2 | wo | – |
| `VendorName`, `ProductName`, … | 16, 18, … | ro | from XML |
 
Names come from the IODD ids (`TI_CmdClose` → `CmdClose`). The indexes of the IO-Link *standard* variables (`SystemCommand`, `VendorName`, …) are only referenced in the IODD, so they are taken from the IO-Link specification (small table in `ur5e_pick_place/iodd.py`).
 
## 4. MQTT topics
 
| Topic | Direction | Payload example |
|---|---|---|
| `gripper/pdout/set` | command in | `{"CmdClose":1,"CmdOpen":0}` |
| `gripper/pdout/raw` | command in | `1` = close, `2` = open, `3` = conflict (bits placed using IODD offsets) |
| `gripper/pdout` | echo out | `{"CmdClose":1,"CmdOpen":0,"raw":1,"accepted":true}` |
| `gripper/pdin` | status out (retained) | `{"PartGripped":0,"GripperOpen":1,"GripperClosed":0,"raw":2,"pos":0.0,"cycles":3}` |
| `gripper/param/<name or index>/set` | command in | `70` (e.g. `gripper/param/GrippingForce/set` or `.../64/set`) |
| `gripper/param/<name>` | value out (retained) | `70` |
| `gripper/ack` | result out | `{"param":"CycleCounter","value":5,"ok":false,"error":"read-only parameter"}` |
| `gripper/event` | event out | `{"type":"conflict","msg":"..."}` |
| `gripper/info` | out (retained) | the parsed IODD layout |
| `gripper/sim/part_present` | sim input | `1` / `0` — is an object between the fingers (set by the orchestrator) |
| `pickplace/state`, `pickplace/event` | out | state machine state / log lines |
 
ROS topics: `/vision/detections`, `/vision/picked`, `/gripper/pd_in`, `/pick_place/state`, `/joint_states`, TF `base_link→camera_link`, `base_link→tool0`.
 
## 5. Edge cases and how they are handled
 
| Edge case | Behaviour |
|---|---|
| **Close + Open at the same time** | Rejected: motion stops, status unchanged, `gripper/event` type `conflict`, `accepted:false`. |
| **Actuator settling** | Fingers need 1 s for a full stroke; `GripperOpen` / `GripperClosed` / `PartGripped` only assert when the fingers arrive. |
| **Missed grasp** | Fingers close fully with nothing between them: `GripperClosed=1`, `PartGripped=0`. Robot does **not** lift: it reopens, logs `MissedGrasp`, moves up and retries (up to 3 attempts per object). |
| **Part lost while carrying** (any point, any location) | `PartGripped` is checked every 20 ms during Lift and Place. If it drops, the move is aborted where the arm is, the gripper reopens, the arm lifts straight up from its current position and the pick is retried. |
| **Write to read-only parameter** | `CycleCounter` write is rejected (`ack ok:false`, `param_rejected` event). Out-of-range values are rejected too. |
| **Bad detections** | Skipped and logged: `valid=false`, confidence < 0.6, radius outside 0.25–0.85 m, or no IK solution. |
| **Weak grip force** | `GrippingForce < 10` makes the part slip (simulation rule). |
 
Faults are injected on purpose so the demo shows recovery: `INJECT_MISS=1` (first grasp misses) and `INJECT_DROP=2` (part slips during the 2nd carry).
 
## 6. How to test and verify
 
1. **Full run:** `docker compose up --build`. Success looks like this in the log:
   ```
   skip obj_3: low confidence ...      skip obj_4: out of reach ...      skip obj_5: validity flag false
   MissedGrasp on obj_1 attempt 1 ... abort, reopen, retry   -> obj_1 placed (attempt 2)
   [fault injection] part slips out ... GripLost on obj_2 ... -> obj_2 placed (attempt 2)
   obj_6 placed (attempt 1)
   DONE picked=['obj_1', 'obj_2', 'obj_6'] failed=[] misses=1 retries=2
   ```
2. **Unit tests** (no ROS or broker needed):
   ```bash
   docker run --rm --entrypoint python3 -w /app ur5e-pick-place-app -m unittest -v tests.test_core
   ```
   They cover the IODD mapping, conflict handling, settling delay, missed grasp, access rights and arm reach.
3. **Manual gripper tests** (after the demo has finished, dashboard buttons or MQTT): *Close+Open* → `conflict` event; *Write CycleCounter* → rejected; *Write force* → ok.
 
## 7. Design notes and extra files
 
* **Arm simulation:** the UR5e is simulated with its real DH parameters (`ur5e_kin.py`: forward kinematics + damped-least-squares inverse kinematics, tool pointing down). Motion is smooth joint-space interpolation published as `/joint_states` and TF. There is **no Gazebo/MoveIt and no collision checking** — chosen to keep the image small and start-up reliable.
* **World model:** "an object is under the gripper" is a simple rule in `pick_place_node.py` (true unless a fault is injected), not physics.
* **Small size:** `ros-base` image, `--no-install-recommends`, no colcon build (nodes run with `python3 -m`), only `numpy`, `paho-mqtt` and `mosquitto` added.
* **Vision messages** are JSON in `std_msgs/String` to avoid a custom message package.
* **Extra files and why:** `entrypoint.sh` (starts and stops all processes cleanly), `docker-compose.yml` (one-command run), `config/mosquitto.conf` (TCP + websocket listener), `web/index.html` (bonus dashboard; loads `mqtt.js` from jsDelivr in the browser), `tests/test_core.py`, `run_log.txt` (proof of a successful run), `git_history.txt`, `INTERVIEW.md` (my prep notes).
 
## 8. Repository layout
 
```
Dockerfile  docker-compose.yml  entrypoint.sh
iodd/TwoGrip-TG200-IODD1.1.xml     config/mosquitto.conf     web/index.html     tests/test_core.py
ur5e_pick_place/
  iodd.py                  IODD parser
  gripper_model.py         gripper simulation (settling, conflicts, access rights)
  ur5e_kin.py              UR5e forward/inverse kinematics
  mqtt_util.py             MQTT helper
  vision_publisher_node.py gripper_iodd_node.py pick_place_node.py
```
 