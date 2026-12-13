# Interview prep (likely questions)

**Why parse the IODD instead of hardcoding?** Device variants change bit layouts/indexes; `iodd.py` reads `RecordItem bitOffset/subindex` and `Variable index/accessRights/defaultValue`. Names come from the ids (`TI_CmdClose`→`CmdClose`).
**Which IODD parts are not in the XML?** Standard variables (SystemCommand=2, VendorName=16, ProductName=18...) are only referenced; their indexes come from the IO-Link spec (table in `iodd.py`).
**How is a missed grasp detected?** After Close: `PartGripped==0` (fingers reached `GripperClosed=1` with nothing between them). No lift; reopen, log, go up from the current pose, retry (3 attempts total).
**What if the part is lost mid-transport?** `carry_guard` checks `PartGripped` on every 20 ms control step; loss raises `GripLost` -> same `recover()` -> retry. Works at any pose because recovery lifts from the current TCP.
**Conflicting commands?** Both bits set -> rejected, motion stopped, status unchanged, `gripper/event` conflict, `accepted:false`.
**Settling?** `pos` moves at 1/travel per second; status bits assert only on arrival (open: pos=0, closed: pos=1, gripped: pos=0.6 with part).
**Frames?** Vision publishes in `camera_link`; static TF `base_link->camera_link` (180 deg about x); orchestrator does `lookup_transform` and applies R,t.
**Why not MoveIt/Gazebo?** Image size and start-up reliability; the task is about system design/edge cases. Cost: no collision checking, analytic IK, joint-space motion.
**How does IK work?** Damped least squares on UR5e DH FK; goal = TCP position + tool-z pointing down (5-DOF constraint); returns None if unreachable (also used for reach filtering).
**Why MQTT for gripper commands?** Spec requirement: gripper node is the IO-Link master/device bridge; orchestrator only knows topics.
**Clean exit?** `entrypoint.sh` traps INT/TERM, sends SIGTERM to children, waits, 5 s watchdog SIGKILL; `docker compose` uses `init: true`.
**Why Lyrical?** Required; image `ros:lyrical-ros-base`, `ROS_DISTRO=lyrical`. Lyrical removed `logger.warn` (use `.warning`).
**Known limitations?** Simple world model for part presence; fault injection via env vars; vision is deterministic; no collision checking.
