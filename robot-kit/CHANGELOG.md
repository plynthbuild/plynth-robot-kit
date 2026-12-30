# Changelog: the Plynth robot kit

## 0.6.11, 2026-12-30

- The sandbox now also runs the kit's MCP server for you at `/mcp`, so an AI app can connect with nothing downloaded:
  see [MCP server](https://sandbox.plynth.build/docs/mcp). `plynth.ask` and its tools work as before.
  `plynth-sandbox.env` has one more line, `PLYNTH_MCP_KEY`, which the kit doesn't use.

## 0.6.10, 2026-12-29

- `plynth.inmap`: the building's zones, route network and keep-out mask written in your robot's own map, bend and all,
  for a robot that keeps its own map. Run `plynth.lineup` with `--bend FILE` once, then
  `python3 -m plynth.inmap --bend FILE --out DIR` each time the building's versions change. Load what it writes with no
  transform. An area covers where the bend puts it, where the turn and shift alone put it, and all between, so it only
  ever gets wider; the areas robots are sent to (holding, charging, drop and home) are bent and no wider. On 36 public
  maps of real floors, a half-meter square kept out round a place covered it 91 times in 100, from 66 by the turn and
  shift alone. Go on staying `may_be_off_m` farther away.
- `plynth.lineup --bend FILE` writes the turn, shift and bend. Nothing your map shows is in it, and nothing is sent.
- The MCP server, `plynth.ask`, calls itself `plynth` in your AI app, with the kit's version. It was `ask-the-building`.

## 0.6.9, 2026-12-29

- `plynth.lineup` follows the bend in your robot's map. Where each door and landing is on your map now comes from the
  walls of the whole floor, bent to fit, not from the ones round it alone. On 36 public maps of real floors, half the
  places came out within 0.12 m, from 0.17, and 95 in 100 within 0.36 m, from 0.44. The turn and shift it prints are
  the same as before, and can't bend: near a door, go by its own spot. A map that doesn't line up is never bent.

## 0.6.8, 2026-12-26

- A key that changes itself: `RobotClient(..., key_file="...")` keeps the robot's one-way key in that file, and
  `online()` replaces it every 30 days (`key_days=`), or at half the building's maximum key age where that's sooner.
  `fresh_key()` does it on its own. The old key works a day more, and a change cut off halfway is carried on at the next
  try. It needs the `cryptography` library, and a gateway from December 26, 2026 on; without `key_file`, nothing changes.

## 0.6.7, 2026-12-25

- `plynth.lineup`: lines your robot's own map up with the building's, by the walls both have. Give it your map's YAML
  and one spot you know on both; it prints the turn and shift between the two, how much of your walls land on the
  building's, how much your map bends, and where each door and landing is on your map. Your map stays on your computer.
  Take the floor from the elevator, never from the match: floors of one outline can both line up.

## 0.6.6, 2026-12-25

- `through(place, move, ...)`: through one door, one crossing or one elevator ride by the status's new `next` alone.
  Your robot brings one function, `move(step)`, that drives to a spot; the call asks, waits in line, reads clearances
  back, reports, and says how it ended. It needs a gateway that gives `next` (from December 25, 2026).
- The ROS 2 node's README installs this version's wheel.

## 0.6.5, 2026-12-07

From running a real Nav2 stack on the building's files.

- `building_position(floor, x_m, y_m)`: where your robot is in the building's own metres, for one that runs on the
  building's frame as its map (no map of its own to place). `plynth.watch` takes it as a
  `("building", floor, x_m, y_m)` pose, and the ROS 2 node as `-p frame:=building`. Before, the guide said to send
  `x_m` and `y_m` and the kit had no call for them.
- `plynth.watch` sends `loaded`: set `watch.loaded` to the floor files your robot drives by, and it tells the
  building at once and every 30 seconds. The ROS 2 node takes it as JSON on `/plynth/loaded`.
- `online(loaded=...)`'s floor entry from `layers` needs `floor` added (`{"floor": "2", **layers["2"]}`): the entry
  alone names no floor and is refused. The docstring now says so.
- The ROS 2 node's README installs this version's wheel.

## 0.6.4, 2026-12-07

- `own_route(to, passages)`: a fleet that works in the building and plans its own way tells the building the route
  before it drives (`POST /v1/directions`). The answer names each step the building would refuse now. If a step
  closes later, `notices()` says `own route blocked`, with the step.
- `online(loaded=...)`: the floor files your robot drives by, each by the version the building gave it
  (`{"floor": "2", "keepout": "<version>", "zones": "<version>"}`, or the floor's whole entry from
  `GET /v1/ros/floors`' `layers`), so the building's people see it has the rules in force. A gateway older than it
  ignores the field.
- The ROS 2 node's README installs this version's wheel.
- Nothing else the kit sends or does changes.

## 0.6.3, 2026-11-12

- `plynth.watch`: `pose()` may end with `{"heading": radians, "speed": metres a second}`, each optional, and the watch
  sends them with the position. A gateway older than them takes the position and ignores both.
- The ROS 2 node `plynth_node` sends them: which way the robot faces, from its pose's orientation (its yaw, turned by
  the `yaw` parameter onto the plate where its frame is set by hand, and as it stands in its own map where the building
  has placed that), and from odometry how fast it's going. The building's screen draws a robot facing the way it says.
- The ROS 2 packages' Dockerfile no longer names a robot maker.
- Nothing else the kit sends or does changes.

## 0.6.2, 2026-11-12

- `plynth.hello` says what the building has from your robot beyond its trips, and what it hasn't yet: a live
  position, its battery, its software version, its size, that it confirms emergencies, a one-way key and a serial
  signed for. From `GET /v1/me`'s new `shares`; against an older gateway it prints neither line.
- `position()` and `map_position()` take `heading` (radians, anticlockwise from east seen from above; with
  `map_position()`, in your own map, as VDA 5050's theta) and `speed` (metres a second). Each optional, and live only.
- `online()`'s state may be `manual` (a person is driving it) or `stopped` (its stop is pressed, or its own safety has
  stopped it), beside idle, working, charging and error.
- `plynth.grade` prints what your robot shares, beside the level: its position as it moves, a heartbeat with its
  battery and software version, and its size on file. A certificate says `visible` when all three passed.
- A sandbox test key may send its robot's position, one a second, so `plynth.watch` with `pose=` runs with one. Its
  position shows on its own page and nowhere else: no trail, and no hold in a keep-out zone. Drills, help, the profile
  and grading still come with a company's own keys. The ROS 2 node's README says so.

## 0.6.1, 2026-10-31

- `position()` and `map_position()` say what the building keeps. They said "Never logged." A position is live on the
  owner's screen for 15 s, and since 2026-10-31 it's also kept as the robot's trail (a point each metre it moves or
  floor it changes to, with its time), outside the record, until the owner deletes it or the period they set ends; the
  owner can switch it off. Your company sees its own robots' trails, no other company's. A sandbox test key's positions
  are refused (403), as before.
- The ROS 2 node's README installs this version's wheel. The sandbox serves only the current version's, so its link to
  0.6.0's would answer 404 beside 0.6.1.
- Nothing the kit sends or does changes.

## 0.6.0, 2026-10-30

- Signing. `RobotClient` signs each call with a new nonce and the gateway's host as its audience (`X-Nonce`,
  `X-Audience`, in the signed string between the timestamp and the body), with a shared secret or a one-way key alike.
  A building set up from a site file requires both, and refuses a copy of a call and a call signed for another
  building; the sandbox takes calls without them too. Against a gateway older than them, which answers
  `signature_mismatch` without the `nonces` a newer one's 401 carries, the client signs once more without them, as
  0.5.0 and older do, and so does every call after; a wrong key stays a mismatch.
- `call(..., key=...)` sends an `Idempotency-Key` with a call that makes something (help, a report, a charger, a permit,
  an incident, a booking, a handoff, a pass, the front desk's form), and keeps it when it signs the call again: sent
  again within the day, it's answered as the first was and nothing is made twice.
- Crossings. `report(passage_id, "going", clearance=status["clearance"]["token"])` reads a crossing's clearance back
  by its token, as a building requires; move only once the answer is `GOING`. Any other answer raises `GatewayError`
  409, with the passage's `state`, `reason_code`, `retry` and `retry_after` in its `body`. `request(...,
  approach="west")` names the side of a crossing the robot waits on.
- The stream. `stream()`'s timeout is 5 s by default (it was 30): a gateway of this release sends a keep-alive every
  2 s, so 5 s of silence means the connection is gone. Against an older gateway, which sends one every 15 s, pass
  `timeout=20`.
- `plynth.watch` reopens a stream that goes 5 s without a byte (`READ_S`), and reads its notices at once when an
  answer's `hold` says otherwise than its stream did. "Clear and hold" is clear, then hold: the robot clears any doorway,
  car or no-stop area it's in under its own navigation, then says so with `watch.holding()`, which tells the building
  and holds it; `watch.clearing` says what it's clearing for meanwhile. One that hasn't said so within the notice's
  `clear_in_s` (10 s at most, `watch.CLEAR_S`) is held anyway. A hold or a stay put still holds at once. A robot whose
  stream the building refuses (suspended, or its company stopped) is held until a stream opens again.
  `Watch(..., on_passage=...)` is called with each step of the robot's passages. A position the gateway refuses is
  logged once and is still word from the gateway; a 5xx, a gateway up but failing, is no answer.
- `plynth.ask` answers as data too (`structuredContent`, from MCP 2025-06-18 on). With `--acts`, its report tool sends
  a crossing's clearance token, and its words tell a model that a clearance lasts 20 seconds, to move at a crossing
  only once the answer to its `going` is `GOING`, and to leave crossings to the robot's own motion software when it
  takes more than a few seconds a turn.
- `plynth.conformance` records a check it couldn't run as skipped, with `passed` null, never as passed; a run where
  nothing ran neither passed nor failed (exit 1), and the sandbox is told only of runs where something ran.
- The ROS 2 node (`plynth-ros2.zip`). In a building, `plynth_node` sends your localizer's pose in your own map by
  default (`amcl_pose`, a `PoseWithCovarianceStamped`, frame `map`), which the building places from spots you both
  know; started at a building with odometry or the floor plate's calibration (`origin_x`, `origin_z`, `yaw`), it
  refuses to start, since wheel odometry drifts a robot into a false "lost" hold. On the sandbox its defaults are
  0.3.0's, odometry on the plate, with a warning. It follows the floor its ride arrives at. Holds go out on
  `/plynth/hold`; `/plynth/stop`, the old name, says the same for now and will be retired. A clear and hold waits for
  true on `/plynth/holding`, or its `clear_in_s`. `vendor:=unitree` has left the node, which refuses it at start: the
  kit sends no maker's motion or posture commands, so act on `/plynth/hold` in your own software (Plynth keeps the old
  code as an example for a maker or company to adapt and own: ask support@plynth.build).

## 0.5.0, 2026-10-30

- High-security doors. `RobotClient.ask_grant(doors, work_order=..., note=..., minutes=...)` asks for one trip through
  doors that ask for a grant per trip, and `grants()` lists this robot's, waiting or in force; a person at the building
  approves, and each door opens once on it. `presence(passage_id, code)` sends the door's code, as its beacon shows it,
  for a passage waiting in `AWAITING_PRESENCE`; or send `door_code=` in `request()` itself.
- ECDSA P-256 keys. `RobotClient`'s secret may also be a P-256 private key in PEM, the curve TPMs and security chips
  use and a maker's device certificate (IEEE 802.1AR) carries: signed over SHA-256, the signature DER. A signing
  function may return DER or r and s side by side (64 bytes), as a chip gives them.

## 0.4.0, 2026-10-25

- The building for a model: `plynth.ask` (`plynth-ask`), an MCP server over stdio that reads a robot's places,
  directions, notices and every rule (`GET /v1/rules`) for its own model. With `--acts` the model also asks for doors,
  elevator rides and crossings and reports what the robot did; without it, it never acts.
- One-way keys. `RobotClient`'s secret may be the robot's Ed25519 private key, as `ssh-keygen` writes it or in
  PEM (this needs the `cryptography` library), or a function that signs bytes and returns the 64-byte signature, such as the robot's key store or
  security chip, so the private key never sits in Python. The same string is signed, the signature sent in hex.
  `plynth.conformance` takes `--key robot.pem` (or `GATEWAY_ROBOT_KEY`) instead of a secret, and its bad-signature
  check forges an Ed25519 signature for a robot that uses one. Shared secrets work as before, standard library only.

## 0.3.1, 2026-10-25

- `plynth.hello`, `plynth.conformance` and `plynth.grade` say in one line when the `--env` file isn't there, with
  where they looked for it, rather than a traceback; `hello` says when the file doesn't set the robot ID, the secret
  or the address.
- The commands everywhere run from inside `robot-kit`, with `plynth-sandbox.env` saved beside it:
  `--env ../plynth-sandbox.env`.

## 0.3.0, 2026-10-23

- `plynth.watch`: a robot kept connected and held when the building says so. `Watch(robot, on_hold=..., pose=...)`
  keeps the stream open (reopened from its last event), sends the robot's position every second (or a heartbeat),
  confirms each hold it's told of, and calls `on_hold(held, why)` when what the robot must do changes: a hold notice
  (the building's Hold, a keep-out zone it's inside), a `stop`, an emergency that holds, or the link lost past the grace
  time where the owner's rule says hold (`lost_link` in `GET /v1/me`, or a `lost link` notice where the robot is; by
  default robots keep going). A hold in force when the link drops stays until all clear. `watch.help(kind, ...)` asks
  for a person. The ROS 2
  node `plynth_node` runs on it. An error in your own `on_hold` or `on_notices` is logged (`plynth.watch`) and never
  closes the stream or stops the watch's decisions; `on_hold` is called again a quarter second later until it takes
  what the robot must do.
- The conformance check, against the sandbox, tells the sandbox at its end whether every check passed: true or false,
  nothing else. The sandbox counts how many runs pass, so Plynth can see where people get stuck.

## 0.2.2, 2026-10-21

- The client waits out a 429 for you: it sends the call again after its `Retry-After`, up to `wait_429` seconds a
  call (10 by default; 0 raises at once), and a stream's connecting does the same. The conformance check waits up
  to 60, so a busy sandbox slows a run rather than failing it.

## 0.2.1, 2026-10-21

- `GatewayError.retry_after`: the seconds a 429 asks you to wait, from its `Retry-After`.
- No answer raises `URLError`, an `OSError`, never `GatewayError`: a timeout, a cut-off or garbled answer, or a 502,
  503 or 504 that isn't the gateway's own (a proxy's, the site's network's). Reconnect and send again, as the stream
  example does.
- `plynth.hello`'s next step keeps your `--env`.

## 0.2.0, 2026-10-21

- The kit is a package, `plynth`: `plynth.client`, `plynth.conformance` and `plynth.hello`. The old name, `gateway`,
  still works.
- A version, this changelog, a README and the Apache License 2.0. A wheel to `pip install`, and SHA-256 sums, on `/docs`.
- `plynth.hello` checks a key in one step.
- The conformance check reads `GATEWAY_URL`, `GATEWAY_ROBOT_ID` and `GATEWAY_ROBOT_SECRET`, or `--env` with the file
  your company's page gives you. Against the sandbox it uses the sandbox's door and elevator unless you name others.
- Its report records the kit's version, the gateway's release and the API version. It says when the kit answered a
  drill for your robot, and it skips a check your key may not run, saying why.
- The client signs the path it sends, a path in the gateway's address included.
- `plynth.grade`: the sandbox grades your own software on what it saw your robot do, and every check passed gives a
  certificate, sandbox-verified. The client's `test_run=` sends `X-Test-Run`, and the conformance check marks its
  own trips with it, so a building's record shows them as a test and the grade leaves them out.

## 0.1.0, 2026-10-15

- The reference client and the conformance check, as the sandbox's `/docs` first served them.
