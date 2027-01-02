# goaway_ui

Dashboard for the goaway Go2 stack: React + Vite + Tailwind, talking
to ROS through rosbridge (`ws://<page host>:9090`, started by `goaway_master operation.launch.py`).

Dashboard: Lichtblick on the left (60%, drag the divider), quadruped control on the right.
- **Lichtblick:** `goaway_lichtblick` on `:8080` (see `app/goaway_lichtblick`), auto-connected to
  rosbridge, with `dashboard_layout.json`. The robot model comes from `go2_visual.urdf`.
- **Top:** gear shift (SIT, STAND LOCK, WALK), the `UNITREE | HTX` switch (only in SIT), and in
  HTX the skill cards: RECOVERY (always first), DONKEY KICK, QUICK BUCK, and SIDE FLIP (one card,
  `◀ LEFT` | `RIGHT ▶` = the robot's own side; its clip alternates the two flips).
- **Middle:** the SPEED slider (LOW, MID, HIGH; `<` / `>` keys) and driving: joystick, rotation
  knob, or the keyboard (arrows, ⇧+←→ to turn); the SAFETY switch on its own row below them.
- **Bottom:** joint temps.
- **Header:** connection, ping, C2, battery, clock.

The frame is the C2's (`src/components/shell/`): a left rail with Dashboard and Mapping, and the chat and
Settings (theme, restarts) at the bottom. The footer holds the E-stop (damp) and PAUSE / UNPAUSE, and no dialog, editor
or chat covers it (`ABOVE_FOOTER` in `src/lib/layout.js`). Icons: `src/components/ui/Icons.jsx`, the C2's
set, no emoji.

Speed limits (all inside HTX perceptive_v2's trained ranges):

| Level | forward/back (m/s) | strafe (m/s) | turn (rad/s) |
|---|---|---|---|
| LOW | 0.3 | 0.3 | 0.5 |
| MID | 0.7 | 0.4 | 0.7 |
| HIGH | 1.0 | 0.5 | 1.0 |

The keyboard only drives while the control panel has focus: after clicking inside Lichtblick,
click the panel again.

Skill clips (`public/skills/*.mp4`) are recorded offscreen in MuJoCo (mjlab) from the deployed
checkpoints: muted H.264 loops, so they also play on iPad/Safari.

Everything goes through `goaway_quadruped_controller`:
- `/goaway_quadruped_controller/quadruped_cmd` (htxgrrt_msgs/StringTrigger)
- `quadruped_main_status`
- `/quadruped_cmd_vel_ui` (SAFETY off, and always while upright)
- `/safety_quadruped_cmd_vel_ui` (SAFETY on): nav2's assisted_teleop checks it against the local
  costmap first; `/teleop_obstacle` (Bool) shows "OBSTACLE AHEAD" and holds driving until every
  key / stick is released. `/goaway_quadruped_controller/safety_ready` false = nav2 isn't up, the
  amber banner says so (turn SAFETY off to drive). SAFETY starts ON on every load and unpause.

## Mapping page

Lichtblick with the live map (`mapping_layout.json`) | the MAPPING card above the quadruped
widget (drag the bar between them). The map store is `~/.htxgrrt/maps` (C2 reads `png/`).
- **Session (top):** `NEW MAP` opens the name box (today's `YYMMDD_`) and
  `START`; while mapping, `EDIT & SAVE` (`/mapping_manager/start_mapping` / `stop_mapping`).
  Stopping saves `png/<name>.png` + yaml (and an untouched copy + the pose graph in `slam/`), then
  opens the map editor on it.
- **Maps (always shown):** every `png/` map with Edit, Download (zip of the pair), Delete
  (also its `slam/` files), and Upload of a `.png` + `.yaml` pair.
- **Map editor:** pencil, eraser, line, rect, circle, crop, undo; Save overwrites
  `png/<name>`, Save as writes a new name.

ui_backend serves the files (`/api/maps2d`), `GOAWAY_MAPS_DIR` (default
`~/.htxgrrt/maps`); the goaway_ui compose mounts the store read-write. Without the mount every
map route answers 503 "map store … not found (not mounted?)" and the card shows it.

## Navplan tester (`/navplan_tester`)

Not linked from the dashboard any more: the C2 makes the routes. Still there for testing, by its address.

A standalone page (its own Vite entry, `navplan_tester.html`), 2D maps only, no POIs. The
map canvas shows a `png/` map with the live `/utlidar/scan` and the robot (AMCL pose).
- **Map + RELOCALIZE:** pick a map, place the pose pin, drag its heading ring, then Send pose:
  `/relocalize` (localization_manager) loads the map if needed and converges AMCL.
- **Waypoints** (sidebar): click the map to add, click a pin for its type (simple, home, map
  switch). A map switch is a pair, one pin per map: where it stops, then where it relocalizes.
  Kept in this browser. **Send navplan** shows the plan, then `/navigation_plan`
  (navplan_processor) checks it and goaway_yasmin drives it, segment by segment.
- **Robot card:** state, map, localization, plan + segment; RELOCALIZE, ▶ UNPAUSE / ⏸ PAUSE,
  ✕ CANCEL (`/cancel_goal`).

Unpause (nav drives) is refused unless the robot already walks (WALK in HTX, balance stand in
Unitree), never upright or while mapping; the controller pauses it again if it stops walking
(a fall, the E-stop). While nav drives, the dashboard and Mapping page show "Teleop disabled"
with Pause Robot. The amber PAUSE / UNPAUSE in the footer works on every page.

Lichtblick's pose estimate and goal go through the same nodes (`/lichtblick_initialpose`,
`/lichtblick_navgoal` in both layouts).

## Chat (left rail)

Goaway Assistant answers questions about the robot, shows the front camera's picture, guides on
screen where to click, and proposes skills on a card. It never drives the robot or sends it on a
trip (trips belong to the C2), and it is not the emergency stop: the ESTOP stays clickable next to it.
- **Skills:** the LLM only names them. `server/skills.js` works out the steps (stand up first,
  switch to HTX first, ...), and every step needs its own click (`Perform <Skill>` / `Cancel`). The
  page sends the same commands as the buttons and judges each step by the reported mode. A failed
  step ends the card. Only pausing runs at once.
- **Screenshots:** paste up to 3 into the chat to ask about what is on the screen. They go to the LLM only
  and aren't stored.
- **Its texts:** `app/goaway_llm/`, read again for every message, no restart needed:
  `system_prompt.txt` (who it is), `rules.md`, `knowledge.md`, `guides.json` (the on-screen guides:
  `at` is a `data-guide` mark in `src/`), `skills.json` (which skills are allowed).
- **Settings** (in the compose files): `GOAWAY_SKILLS` picks the list in `skills.json`: `robot` (no
  tricks, no upright, the default) or `sim` (all, Sim2Sim only). `GOAWAY_LLM_URL` (Ollama, default
  `http://127.0.0.1:11434`), `GOAWAY_LLM_MODEL`, `GOAWAY_LLM_THINK`, `GOAWAY_LLM_CONTEXT`,
  `GOAWAY_LLM_DIR`, `GOAWAY_TZ`.
- **LLM off:** the chat says so, every button keeps working.
- Tricks are blocked while a mission is unfinished. After a robot restart without the C2 the page
  can't know about one until the C2 is back.

## Run
```bash
npm install
npm run backend    # ui_backend.js on :3001 (/api/health, /api/maps2d)
npm run dev        # Vite on :5173, proxies /api to the backend
```
Open `http://<this machine>:5173`.

**Sim2Sim:** the simulator publishes `/lowstate`, not `/lf/lowstate`. Open
`http://<this machine>:5173/?lowstate=/lowstate` to see the joint temps.

## Build
```bash
npm run lint
npm test                                   # the chat: steps, guides, server
npm run build                              # -> dist/
NODE_ENV=production node ui_backend.js     # serves dist/ and /api on :3001
```
