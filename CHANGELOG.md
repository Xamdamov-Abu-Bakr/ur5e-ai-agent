# Changelog

## v3.0 — more capability, same safety model

The deterministic validator remains the authority. Every new feature goes through it. The physical limits
(`MAX_TCP_SPEED`, `MAX_TCP_ACCELERATION`, workspace box, HOME pose) were **not** changed: they are specific to the
original cell. Raise them with `/limit` (session) or in `limits.py` only after checking your cell.

### New abilities
- **`touch` (tool contact).** Probing move with the built-in UR5e force/torque sensor: `speedl` slices plus a force
  threshold, `stopl` on contact, then back to the start (`after: return`) or a retract off the contact (`after: stay`).
  The whole stroke is validated (workspace, base keep-out, reach) and shortened automatically to the available room.
  The result is reported after execution (RTDE output registers int 1 / float 1) and stored in the session memory.
- **`if` / `else` (decisions at run time).** Conditions: `touched`, `touch_distance_lt/gt_m|mm`,
  `gripper_width_lt/gt_mm` (for example "is an object in the fingers?"), `digital_in` (read only). Branches hold any
  steps (moves, shapes, gripper, touch, repeat, nested if up to 3 deep). The validator walks **every** execution path,
  plus five contact positions for `touch` with `after: stay`, and prunes impossible combinations.
- **`shape` (complex figures).** `rectangle` (optional rounded corners), `ellipse`, `star`, `spiral`, `helix` (3D screw
  motion), `zigzag` (raster scan), `figure8`, `heart`, `polyline` (custom points: letters, outlines). Software computes
  every point. Smooth curves use a small blend radius, so the arm flows through the points.
- **Blended `movel`** (`blend_m`): checked against both neighbouring segments and refused before a stop.
- **Nested `repeat`** (2 levels). Shapes, touch and if are now allowed inside a repeat.
- **Self-understanding.** New planner action `answer`: questions are answered without any motion. New planner tool
  `get_self_report` and command `/self`: abilities, position, room per direction, arm stretch, limits, readiness,
  named poses, last touch and last task. Session memory: "again" or "undo" use `pose_ref: last_task_start`.
- **Named poses.** `/pose save|list|del|go NAME` (stored in `poses.json`). Plans can use `{"pose_ref": "NAME"}`.

### Fixes
- **RTDE stream loss was permanent.** One timeout, cable glitch or controller reboot left the program blind until it
  was restarted. The reader now reconnects automatically. While the stream is down, motion is still refused.
- **Programs ending with `movej`** (for example `base_rotate`) could never be confirmed without the end-marker
  register, so a fault was always latched. They are now confirmed against the exact joint target.
- **Branch-dependent end points** without an end marker report `COMPLETED_TIMED` after the estimated time at rest,
  instead of latching a fault.
- **The advisory AI review could throw away a valid program.** An Ollama error during the review is now reported as a
  warning on the approval screen. The deterministic validator and operator approval still decide.
- **No Ollama meant no program.** `/home`, `/robot`, `/pose`, `/status`, `/self` and `/stop` now work without the
  model, and AI tasks become available as soon as Ollama answers. Nothing restarts.
- Capacity limits that only restricted the planner were raised: `MAX_PROGRAM_LINES` 40 → 300, `MAX_PLAN_STEPS` 15 → 40,
  `MAX_REPEAT_COUNT` 20 → 100, `MAX_SLEEP_SECONDS` 10 → 60, polygon sides 12 → 36, `LLM_NUM_CTX` 16k → 32k.
- Removed the unused setting `GRIPPER_SETTLE_SLEEP_SECONDS`.

### Tests
`python -m unittest discover -s tests -v`: 24 offline tests (no robot, no Ollama).
