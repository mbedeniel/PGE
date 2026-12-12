# HMI of the cell

A web page for the operator, on top of the orchestrator: START of the J1 cycle with its parameters,
Stop and Reset, the state of the cycle on a synoptic of the right cell, the sequence with the
duration of each step, cycle counters and a journal. An offline demo mode shows the page without
ROS.

The HMI talks to the orchestrator only. The orchestrator drives the right HC10 and the right
Montrac; the HMI never reaches them.

```text
operator
  │  page, in a browser                              http://localhost:8080
  │  WebSocket, rosbridge v2 messages                ws://localhost:8080/ws
hmi_bridge (pge_hmi): the orchestrator's state topic and services, nothing else
  │  ROS 2
orchestrator (pge_orchestrator)
  ├── HC10 right: pick and place action
  └── Montrac right: shuttle supervision
```

Nothing in `orchestrator/`, `yaskawa/` or `montrac/` was changed for the HMI: it uses the
interfaces the orchestrator already offers for an HMI (orchestrator README, "Interfaces for the
HMI").

## Origin

The page is built from the team HMI of Room 315 (repository
`5A-SRI-PGE-USINE4-0-2026/ihm-orchestrateur`), keeping what applies to our cell:

| Kept | Left out |
|---|---|
| The look: graphite and steel palette (ISA-101 style), dark and light themes, top bar, alarm banner, synoptic with a 310 px rail (order, sequence, journal), demo bar; the way the Montrac is drawn (outer loop, central branches, switches) | Its own orchestrator (`mfja_orchestrator`: supervisor, scenarios J1 to J3, PDDL domain): ours is `pge_orchestrator` |
| The rosbridge v2 message format between the page and the bridge | Zones A and B, TIAGo, KUKA, Stäubli, cameras, natural language tab, pause, batch quantity, quality check, rework |
| A WebSocket server with the Python standard library | React, TypeScript and the Vite build: the page is plain HTML, CSS and JavaScript modules, installed by colcon, with no Node.js on the PCs |

## Package `pge_hmi`

| Path | Content |
|---|---|
| `pge_hmi/bridge_node.py` | Node `hmi_bridge`: serves the page, subscribes to `/orchestrator/state`, calls the orchestrator's services for the page |
| `pge_hmi/gateway.py` | The page's messages (`subscribe`, `unsubscribe`, `call_service`), limited to the orchestrator's names; any other topic, service or operation is refused |
| `pge_hmi/server.py`, `websocket.py` | HTTP and WebSocket on one port, with asyncio and the standard library only |
| `pge_hmi/client.py` | Small WebSocket client, used by the tests |
| `web/` | The page: `index.html`, `css/`, `js/` (`model.js`: what the page makes of the states; `synoptic.js`; `montrac_right.js`: geometry of the right Montrac, from `montrac_description`; `cell_geometry.js`: places and ways on it, place of the HC10; `demo.js`: the offline stand-in of the orchestrator; `connection.js`; `main.js`) |
| `config/hmi.yaml`, `launch/hmi.launch.py` | Settings and launch of the bridge |
| `test/` | Tests (below) |

### Interfaces of the orchestrator used

| Name | Type | Use on the page |
|---|---|---|
| `/orchestrator/state` | topic `pge_orchestrator_interfaces/msg/CycleState`, reliable, transient local, depth 10 (same QoS as the publisher) | everything shown: state, function, parameters, error, message |
| `/orchestrator/start` | service `pge_orchestrator_interfaces/srv/StartCycle` | Start |
| `/orchestrator/stop` | service `std_srvs/srv/Trigger` | Stop cycle |
| `/orchestrator/reset` | service `std_srvs/srv/Trigger` | Reset |
| `/orchestrator/orchestrator/get_parameters` | service `rcl_interfaces/srv/GetParameters` | choices of the Start form: `table_spots`, `stations`, `max_shuttle` of `config/orchestrator.yaml` |

The bridge gives a page that connects the last 10 states (as a transient local subscription would),
so durations are known even for a page opened during a cycle.

## Running

Build, in the workspace of the root README (sourced):

```bash
colcon build --symlink-install --packages-up-to pge_hmi
```

Two terminals:

1. the orchestrator, in one of its usual ways:
   - without hardware: `ros2 launch pge_orchestrator orchestrator.launch.py fake_cell:=true`;
   - in Gazebo: `ros2 launch pge_gazebo room315_cycle.launch.py`;
   - on the real cell: `real_cell.launch.py` of `pge_bringup` (orchestrator README);
2. the HMI:
   ```bash
   ros2 launch pge_hmi hmi.launch.py
   ```
   then open <http://localhost:8080> in a browser.

On the PC that drives the robots, `pge_hmi` is built in the `(pge)` shell with the line of the root
README. Start the HMI in a terminal of the same kind as the cell (a normal terminal with
`source ~/pge_ws/install/local_setup.bash`), so that both use the same `ROS_DOMAIN_ID`.

Checked with the fake cell, with the whole cycle in Gazebo (10/12/2026) and on the real cell (11/12/2026, three
cycles started from the page).

Launch arguments: `port` (8080), `host` (`localhost`), `orchestrator_namespace` (`orchestrator`),
`params_file`.

**Demo without ROS:** the Connection tab of the page switches to Demo. Without the bridge, any static
server shows the page in demo mode, for example

```bash
python3 -m http.server 8000 -d src/PGE/hmi/pge_hmi/web
```

then <http://localhost:8000>. The demo follows the orchestrator's state machine (same states,
functions, START checks and answers) with the durations measured on the real cell on 10/12/2026,
sped up (×8 by default), and can make the next cycles fail in a chosen state.

## Using the page

- **Start**: cube taken at (`YR<n>`), cube put at (`YR<n>`), Montrac station (`MR<n>`), shuttle
  (closest free or `NAV_<n>`). The choices are those of the orchestrator's configuration; the
  orchestrator checks every START again and its answer is shown. Start needs the box "The cell is
  clear and an emergency stop is at hand", unticked after each START. On the real cell, start with
  MR2 as long as the sensors of post P1 do not work (montrac README).
- **Stop cycle** (top bar): software stop of the running cycle (`ABORTED`): the orchestrator
  cancels the arm's motion and stops the shuttles. It is not an emergency stop.
- **Reset**: in ERROR, once the cell is safe. The banner gives the error, the state where it
  happened and the orchestrator's message.
- **Synoptic**: the right Montrac seen from above, as the team HMI draws it and from its
  geometry (`montrac_description`): outer loop, central branches A11 -> A12 and A1 -> A2,
  switches, posts P1 to P4. Below it the HC10 faces P2 (MR2, the first after A11) and P1 (MR1),
  placed from the places taught on the real cell, with its table spots. The places of the running
  pick and place are highlighted. The cube and the shuttle are drawn where the state of the cycle
  puts them (CALLING_SHUTTLE: from stop ST20 to the station; LOADING: from the source to the
  station; CIRCULATING: round through the central branch A1 -> A2, the supervision's shortest
  way), not where a sensor sees them; the way of a moving shuttle is drawn in blue. After an error
  in a state that moves them, the page says their place is unknown.
- **Sequence**: the six steps with their durations, from the stamps of the state messages.
- **Counters**: cycles done, failed, stopped since the page opened; duration of the last cycle and
  mean of the last 10.
- **Connection** tab: live or demo, address of the bridge, the interfaces used with their last
  activity.

## Safety of the access

- The bridge listens on `localhost` by default: only a browser on the same PC opens the page.
  `host:=0.0.0.0` makes it reachable from the network, where anyone who can open the page can start
  a cycle: closed network only. The page has no login.
- A page from another site, open in the same browser, could try to send commands to the bridge:
  the bridge refuses a WebSocket whose `Origin` is not the bridge's own page (`allowed_origins` to
  add others).
- The page loads its own files only (Content-Security-Policy), with no font or script from the
  internet: it works on the robot PC without internet.

## Tests

```bash
colcon test --packages-select pge_hmi --executor sequential && colcon test-result --verbose
```

| Test | What |
|---|---|
| `test_websocket.py` | Handshake (RFC 6455 example), frames of every length, masking, fragmented messages, refused frames |
| `test_server.py` | Page files served and nothing outside `web/`; states given on subscription then live; service calls; only the orchestrator's names accepted; a Stop not held behind a slow START; orchestrator absent; foreign Origin refused; ping, binary and unmasked frames |
| `test_web_logic.py` | `node --test test/web/*.test.mjs`: the page's logic (sequence, durations, counters, places, history replayed, page opened during a cycle), the demo stand-in (states, START checks, Stop, Reset, failures) and the geometry of the synoptic (rail continuous, posts where Gazebo stops the shuttle, loop of about 29 s, HC10 reaching every place). Skipped without Node.js |
| `test_bridge_with_orchestrator.py` | The bridge with the real `pge_orchestrator` node and its fake cell: parameters read, a nominal cycle through the bridge, Stop then Reset, a refused START, the arm and the conveyor refused |

`test_bridge_with_orchestrator.py` and `test_with_fake_cell.py` of `pge_orchestrator` both start an
orchestrator: run the tests with `--executor sequential`.
