# III-Drone-Mission

`iii_drone_mission` contains the mission-layer logic that sits above control primitives and below operator workflows. It is responsible for turning mission specifications and behavior definitions into concrete runtime actions.

## Package Role

This package owns:

- mission specification loading and lookup
- mission execution orchestration
- behavior-tree related type integration
- PX4-facing mission support code used by the mission layer

## Module Map

### `src/mission`

- `mission_specification.cpp`: loads YAML mission definitions, expands paths, and exposes mission entries by key
- `mission_executor.cpp`: runtime mission execution/orchestration logic

This is the center of the package. If you are changing mission sequencing or how operators describe missions, start here.

### `src/behavior`

- `port_types.cpp`: behavior-tree port type integration and conversion helpers

This module keeps the mission package compatible with the behavior-tree layer without leaking those details into the rest of the runtime.

### `src/px4`

- `px4/px4_handler.cpp`: PX4 integration helpers used by the mission layer
- `px4_mode_test.cpp`: local PX4 mode experimentation/test utility source

These files handle the boundary between mission intent and PX4-specific runtime interaction.

## Mission Specification Format

The package currently expects mission YAML with:

- `executor_owned_mode`: the mode owned by the mission executor itself
- `entries`: a list of named mission entries

Each entry can include:

- `key`
- `mode_name`
- `behavior_tree_xml_file`
- `next_mode` (optional)
- `allow_activate_when_disarmed` (optional)

The loader expands `~` in behavior-tree paths and defaults omitted optional fields to safe values.

Point-queue ports (for example `FollowWaypointPath` `waypoints`, `LoopPoint`
`queue`) also accept a literal list `"x,y,z;x,y,z;..."` in the tree XML or
through `SetBlackboard`. Whitespace around numbers and separators is ignored;
an empty list, an empty entry, a point without exactly three coordinates or a
non-finite coordinate fails when the tree is loaded.

## Runtime Profiles and the opti_track Rules

A node's runtime profile is its `iii_runtime_profile` ROS parameter when that
is set, else `III_SYSTEM_PROFILE` (set by supervision for every entity). An
empty or unknown profile restricts nothing.

`opti_track` is the OptiTrack-lab profile: flight basics without cable,
gripper or perception. It is commissioned and onboard, so every catalog that
carries it needs exactly one default mission: `opti-track-hover`.

Under `opti_track` only these III behavior nodes are available, besides the
BehaviorTree.CPP built-ins: `FlyToPosition`, `FollowWaypointPath`, `Hover`,
`ModeExecutorAction`, `WaitForPX4Airborne`, `VerifyDisarmed`,
`StoreCurrentState`, `LogMessage`, `SetBlackboardBool`, `BlackboardBool`,
`SetBlackboardString`, `BlackboardStringEquals`, `StringEquals`,
`ApplyPendingIntentUpdates`, `RetryUntilSuccessfulOnAborted`, `LoopPoint`, `SplitPointQueue`, `PartitionPointQueue`, `QueueHasPoints`
(`src/mission/profile_restrictions.cpp`). Every layer rejects the rest with
"<thing> is not available in the opti_track profile":

- the catalog build fails when a tree of a mission registered for
  `opti_track` uses another node or includes other tree files; the
  behavior-node contract exporter publishes the allowlist the build checks;
- the mission executor refuses to configure or select such a mission;
- the custom operation node rejects every operation except `hover`,
  `fly_to_position` and `follow_waypoint_path` before it sends a goal; the
  reason is on `/mission/custom_operation/mode_status`.

## OptiTrack Missions

Registered for `opti_track`, `sim` and `hil`. World targets use the III world
frame `world`, yaw is in radians, and no world target lies below 1.1 m
(FlyToPosition rejects targets below
`/control/maneuver_controller/minimum_target_altitude`, 1.0 m in the real
parameter set). Each tree defines its geometry with `SetBlackboard` at the top,
to adapt to the cage. A mission that ends selects
`/mission/mission_done_select_mode` (PX4 Hold).

| Mission | Classification | Modes | Flight |
| --- | --- | --- | --- |
| `opti-track-hover` | production, default | OT Hover | hold 10 s, centre at 1.2 m, climb to 1.5 m, return to 1.2 m, hover |
| `opti-track-maneuvers` | experimental | OT Maneuvers | centre at 1.2 m, stop-and-go and blended 1 m box, yaw steps, height step to 1.5 m, waypoint path |
| `opti-track-cycle` | experimental | OT Takeoff, OT Shuttle, OT Land | take off, hover until Proceed, shuttle across the cage along y, land |
| `opti-track-mode-loop` | experimental | OT Loop Takeoff, four rectangle modes | take off, then loop stop-and-go and blended laps at 1.2 m and 1.6 m |

`opti-track-hover` is production because the qualified and field-candidate
catalogs carry no test entries (and no experimental ones unless explicitly
included), yet need a default for every commissioned onboard profile.

- **opti-track-hover and opti-track-maneuvers**: select them only while the
  vehicle hovers; the pilot hands over from a steady hover in the cage. Their
  modes may not run disarmed, so the mode executor
  activates only while the vehicle is armed and never arms it.
- **opti-track-cycle**: OT Takeoff takes off unless PX4 reports the vehicle
  airborne, flies to the centre and hovers until the operator calls
  `/mission/opti_track/proceed` (`std_srvs/SetBool`, accepted in OT Takeoff
  only), for at most 60 s. Without Proceed it sets
  `opti_track.cycle_land_now`; OT Shuttle then skips the shuttle and OT Land
  lands.
- **opti-track-mode-loop**: loops OT Lower Stop-and-Go, OT Upper Stop-and-Go,
  OT Lower Blended, OT Upper Blended until the pilot or the ground control
  changes mode.
- Without a global position PX4 takes off to its default takeoff altitude
  (`MIS_TAKEOFF_ALT`) instead of the requested 1.2 m: set it for the cage.

## Field Flight-Basics Missions

The outdoor counterparts of the OptiTrack missions, registered for `real`,
`sim` and `hil`, experimental (the local and field-candidate catalogs carry
them; the real default stays `inspection-production`). They declare no
required capabilities, so they run when payload, perception or overview
entities are missing (see Mission Capabilities below).

Every target is relative to the **mission origin** the first mode stores
(`StoreMissionOrigin`, from `/control/maneuver_controller/combined_drone_awareness`):
the ground point under the vehicle when the mission starts (the take-off point
for a mission that takes off) at the ground-altitude estimate, and the
vehicle's heading. Offsets are `forward,left,up` in metres in that heading
frame (`OffsetFromOrigin`, `OffsetPathFromOrigin`); up is above the take-off
point. Multi-mode missions keep the origin in the executor's global blackboard
(`@field_origin`, cleared when the executor's run ends): a later mode selected
on its own has no origin and fails.

Conservative limits, stated in each specification: 3.0 m to 4.0 m above the
take-off point, every target within 2.5 m horizontally of the origin,
FlyToPosition and waypoint paths at the parameter set's trajectory
interpolation limits (`/control/trajectory_interpolator/interpolation_*`;
trees set no speed, acceleration, jerk or yaw rate of their own), waypoint
paths with 0.5 m blending. FlyToPosition still rejects targets below
`/control/maneuver_controller/minimum_target_altitude` (1.0 m).

| Mission | Modes | Flight (offsets from the origin) |
| --- | --- | --- |
| `field-hover` | Field Hover | hold 10 s, vertically to 3 m above the handover point, climb to 4 m, back to 3 m |
| `field-maneuvers` | Field Maneuvers | centre at 3 m, stop-and-go and blended 3 m x 3 m box, yaw steps +90/180/-90/0 degrees, height step to 4 m, waypoint path (3.0 m to 3.5 m) |
| `field-cycle` | Field Takeoff, Field Shuttle, Field Land | take off to 3 m, hover until Proceed (at most 60 s), shuttle 2 m forward and 2 m back facing the travel direction, land at the take-off point |
| `field-mode-loop` | Field Loop Takeoff, four rectangle modes | take off, then loop stop-and-go and blended laps of a 3 m x 4 m rectangle centred on the take-off point at 3 m and 4 m |
| `field-endurance-hover` | Field Endurance | take off unless airborne, hover 3 m above the take-off point until PX4's low-battery warning (`PX4BatteryWarning`, `/fmu/out/battery_status` warning >= 1; at most 30 min), land there |

- **field-hover, field-maneuvers**: the pilot hands over from a steady hover
  (armed, airborne); their modes never run disarmed.
- **field-cycle**: Proceed is `/mission/field/proceed` (`std_srvs/SetBool`,
  Field Takeoff only; the GUI's Proceed sends it in that mode). Without Proceed
  within 60 s it sets `field.cycle_land_now`, Field Shuttle skips the shuttle
  and Field Land lands.
- **field-mode-loop**: loops until the pilot or the ground control changes mode.
- **field-endurance-hover**: the field test's F9 flight; it only reads PX4's
  warning, PX4's own low-battery action and the pilot stay in charge.
- In `real`, select the mission on the ground (selection needs a disarmed,
  landed vehicle); III Mission on the RC switch's Mission position starts it
  only while armed. The PX4 takeoff goes to 3 m above the ground's GNSS
  altitude.

The selection is drone state: the executor stores it in
`<state dir>/selection.json` (`III_MISSION_STATE_DIR`, else
`~/.local/state/iii/mission`) and restores it at every start while the entry
is installed with the same entry hash; otherwise the profile default runs and
the status says why. Selection holds arming at the arming authority
(`mission_executor/mission_selection/<n>`, an operation hold that ends after
60 s at the latest) and is refused while PX4 reports the vehicle armed or in
the air, and when the authority does not accept the hold within 1.5 s
(nothing is changed then). After each selection (and each catalog query on
the ground) the executor returns its free heap to the system (`malloc_trim`)
and logs the resident size and the heap in use on the `mission selected`
line: without it every executor thread that once served a selection kept
about 8-10 MB of free memory (soak-4b S022, N93). See
docs/mission-and-behavior-layer.md, "Mission selection".

## Power-Line Approach Without Contact

`powerline-approach-experimental` (real, sim, hil, experimental; needs
perception and overview, not payload) is the field test's P2 approach: Reach
Cable's sequence (`powerline_approach_tree.xml`: overview route to the sensing
position, PL mapper start under a hover hold (up to 30 s), live line match, cable-yaw settling
with its perception recoveries, FlyToObject and HoverByObject to
`/behavior/target_cable_distance` below the target conductor) without the
gripper command and the landing; it then ends in Hold. The departure route is
one blended FollowWaypointPath to the sensing position at the parameter set's
interpolation limits: no stop at the corridor boundary, the turn to the folded
cable axis along its last segment (`final_yaw`), and a stop instead of a blend
only at a corner whose blend would cut into the corridor
(`depart_stop_indices`, logged with the corner's blend triangle). The corridor
boundary waypoint lies at least one blend radius outside the corridor band, so
the boundary corner blends. The corridor frame is stable against overview
noise: the band is centred on the middle of the conductors' full sideways
spread, the target is the lowest conductor of the entry side's outer column,
an entry side tied in height (within 0.5 m) is the start's side, and the
widest gap only places the inside-corridor waypoint (tied gaps: the one
nearest the entry side). One `Corridor frame:` line per route plan gives the
values behind each decision (`docs/mission-and-behavior-layer.md`, "Corridor
frame"). Reach Cable approaches and Leave Cable returns the same way.

## Fault-Injection Exercises

The `fault-*` missions exercise the inspection mission's fallbacks (field test
P4). Each has a first mode, `fault_arm`, whose tree arms software faults with
`InjectFault`, holds 3 s and hands over to the production modes of
`inspection-production` (Inspection Demo, Reach Cable, Cable Charging, Leave
Cable) or `reach-charge-leave-experimental`, with byte-identical trees.

`FaultInjector` (`src/mission/fault_injector.cpp`) holds the armed faults in
the mission executor process. The production nodes whose inputs a fallback
reads consult it and, while a fault is armed for the active mode, act as if
that input had failed:

| Fault | Node | Effect |
| --- | --- | --- |
| `battery_voltage_low` | ShouldRechargeBatteryLow | reports `value` V as a fresh sample; spent when the recharge triggers |
| `battery_voltage_missing` | ShouldRechargeBatteryLow | no charger voltage |
| `charger_status_missing` | CableChargingMonitor | no charger status |
| `powerline_not_detected` | VerifyPowerlineDetected | the line is not detected |
| `cable_yaw_unsettled` | GetGripperAlignmentYaw | the live cable yaw does not settle |
| `cable_landing_aborted` | CableLanding | no goal sent; reports `ACCEPTED`, then `ACTION_ABORTED` (`fault-cable-landing-abort`: every attempt, the retries run out, Hold at the staging position) |
| `cable_takeoff_rejected` | CableTakeoff | no goal sent; reports `GOAL_REJECTED_BY_SERVER` |
| `current_state_unavailable` | StoreCurrentState | no vehicle state |
| `operator_intent` | ApplyPendingIntentUpdates | sets `intent_flag` like a ground intent |
| `gripper_close_not_sent` | GripperCommand (close) | no close command sent; reported sent (`fault-gripper-close-not-sent`: the close verification refuses the landing) |
| `cable_push_failed` | CableReleaseGate | the release gate fails (`fault-cable-push-failed`: gripper stays closed, PX4 Land on the cable) |
| `release_thrust_drop` | GuardCableRelease | PX4's thrust reported below the release fraction after the open (`fault-release-thrust-drop`: re-close, Hold) |
| `release_hover_unconfirmed` | CableLandingReleaseDecision | neither the board's OPEN nor PX4's own-thrust hover is seen, so the decision's deadline elapses (`fault-release-confirm-timeout`: the gripper is not opened, no further attempt, Hold here) |
| `release_open_unconfirmed` | WaitGripperReleaseConfirmed, WaitCableLandingReleaseConfirmed | the board's release confirmation is not seen, so the wait times out (`fault-open-confirm-timeout`: no return to the staging position, no further attempt, Hold here) |

Opt-in and bounded:

- only a mission whose catalog ID starts with `fault-` may arm a fault: the
  catalog build refuses `InjectFault` in any other mission and requires a
  `fault-*` mission to be experimental or test, never a default and never
  `opti_track`; at runtime `InjectFault` fails (the mode fails into Hold)
  unless the selected mission is a `fault-*` mission;
- a fault applies only in the mode it names, from `delay_s` after a node of
  that mode first consults it, for at most `duration_s` (<= 900 s) after it was
  armed or `count` effects;
- every end of a run clears all faults (completion, Hold or any other Mission
  Exit, mode failure, executor deactivation and cleanup:
  `TreeProvider::ClearGlobalBlackboard`), and selecting another mission does
  too;
- with nothing armed every consult returns after one atomic load: production
  missions behave as before.

Faults never touch PX4, attitude control, arming or a safety check. The
board-level latch faults (a false CLOSED flicker, a held latch that fails
the hold check) cannot be injected on the aircraft: the simulated board fakes
them in SIM (`fault_false_latch` of `/payload/charger_gripper/sim_board`, the
W9 items of the SIM regression); the workspace's mission documentation
(`docs/mission-and-behavior-layer.md`, section 5.4) maps every Reach Cable
failure branch to the exercise that covers it. The
missions, their faults and pass criteria are in the field test plan
(`docs/field-test-2026-12-04.md`, fault-injection catalogue, in the
workspace).

## Mission Capabilities

Each specification declares `required_capabilities` (`payload`, `perception`,
`overview`): the inspection and reach-charge-leave missions need all three,
the flight-basics missions none. The catalog build fails when a tree uses a
node that needs an undeclared capability (`NODE_CAPABILITIES` in
`iii_drone_mission/mission_catalog.py`).

Supervision runs the providing entities as optional and passes the executor
their lifecycle nodes (`capability_lifecycle_nodes`). The executor polls their
lifecycle states with get_state every 2 s without blocking (`CapabilityMonitor`,
`src/mission/capabilities.cpp`; no transition events, so a state change it
never saw an event for is seen within one poll) and refuses a mission whose
capability is not active, with each node's last answer and its age: at selection (`select_mission_catalog_entry`), in the mode executor's
activation (before arming), in the RC switch's Mission mode (it keeps holding)
and when any mode starts its tree (it holds and switches PX4 to Hold).
`MissionModeStatus` carries `required_capabilities`, `missing_capabilities` and
`capability_reason`; the Runtime refuses `mission.activate` with that reason.

## Flight Recording

Mission does not record flights. The system daemon's flight data module
(Supervision) records every flight, with one topic list per runtime profile
and no per-mission additions; the behavior trees have no recording nodes. See
`docs/flight-data.md` in the III-Drone-ros2-ws workspace.

## Mode Executor Behavior

- A mission arms the vehicle only where its specification allows a mode to
  run disarmed (`allow_activate_when_disarmed`). Selected while disarmed, the
  executor arms only if its owned mode allows it; otherwise it logs an error
  and stays idle. A mission none of whose modes may run disarmed registers
  with px4_ros2 to activate only while armed (a disarm then ends it); one with
  a mode that runs disarmed, such as charging on the cable, stays in charge
  while disarmed.
- A pilot takeover is stick movement: some axis moved by more than
  `/mission/manual_stick_input_threshold` from where it was when the executor
  became active. A stick resting away from centre (PX4 reports throttle -1 at
  the bottom) does not end the mission; samples PX4 marks invalid are
  ignored. The custom operation mode uses the same rule.
- PX4 runs each mode with the control mode it registered: px4_ros2 sends it
  once, best-effort, at registration; while PX4 runs a mode without it (no
  offboard flag: PX4 then never takes off in the mode, soak-5 S014),
  `ControlModeConfigGuard` sends it again every 0.5 s until PX4 applies it
  (WARN, then INFO on the restore), and the executor refuses an arm
  (docs/mission-and-behavior-layer.md, "PX4 must apply each mode's control
  mode").
- PX4 failsafes are deferred (5 s each) only during a mode handoff: from
  scheduling a mode (activation, next mode, land, takeoff) until PX4 runs it.
- A takeoff without a global ground altitude estimate uses PX4's default
  takeoff altitude and says so in the log.
- A takeoff climbs its altitude above the point it takes off from: the ground
  estimate, or where the vehicle rests when Core did not learn that rest as
  ground (after a flight, more than `ground_estimate_max_rise_m` above it: a
  conductor, a pylon or a structure). The `Take-off to ... m AMSL` line names
  both (`include/iii_drone_mission/px4/takeoff_altitude.hpp`).

## Tests

The package test suite currently validates:

- mission file loading
- home-directory expansion
- optional field defaults
- lookup failures for missing mission keys
- iterator behavior across loaded entries
- the profile allowlists in the catalog build (`test_mission_catalog.py`), the
  executor and the custom operation node
- the OptiTrack missions: registration, mode names, trees loading against the
  node registry and world targets at or above 1.1 m
  (`opti_track_missions_test.cpp`)
- the field missions: registration, mode names, every target an offset of
  3.0 m to 4.0 m up and at most 2.5 m across from a stored origin, yaw steps
  and the shuttle relative to the start heading, a later mode without an
  origin failing (`field_missions_test.cpp`)
- mission capabilities: the supervision watch list, a missing camera, radar or
  charger/gripper refusing only the missions that need it, and the monitor
  reading real lifecycle nodes (`mission_capabilities_test.cpp`)
- fault injection: the injector off by default, refused outside `fault-*`
  missions, mode-scoped, delayed, bounded, counted, spent and cleared; the
  consulting nodes unchanged without a fault (`fault_injection_test.cpp`);
  the fault exercises' registration, armed faults, production trees reused
  unchanged, only `fault-*` missions injecting, and the approach mission
  never touching the cable (`fault_missions_test.cpp`); the catalog rules
  (`test_mission_catalog.py`)
- gripper safety on the cable (docs/mission-and-behavior-layer.md, "Gripper
  safety on the cable"): the latch is the board's CLOSED flag (the first
  fresh CLOSED frame, or the CLOSED window when enabled; read at each new
  run), a latch loss sticky per node, the 2026-12-08 false latches with the
  window, the executor's Land-on-the-cable policy, the commanded CLOSE, the
  release gate and guard, the release decision after a failed cable landing
  (OPEN at once; CLOSED waits for own-thrust hover; the deadline), the
  executor's disarm matrix, and the production Reach Cable and Leave Cable
  trees with stand-ins (straight to Land after a successful landing, PX4's
  own disarm without a deadline, gripper lost under Land, the retries with
  the release decision and the return to the staging position, the attempt
  limit read at each decision, the release deadline, the hand-over at the
  staging position, failures before the landing, failed push, failed or
  refused release, thrust drop or landed after the open, close not sent)
  (`cable_gripper_safety_test.cpp`, `verify_gripper_closed_test.cpp`); a lint
  over every mission tree: no forced disarm, every disarm and arm of a
  gripper tree after a fresh `VerifyGripperClosed`, every Land after one or
  straight after a successful cable landing, no disarm in Reach Cable, every
  open after a release gate, every CableLanding after a verified close
  (`test_gripper_safety_tree_lint.py`)
- literal waypoint lists, stick takeover and handoff-scoped failsafe deferral
- the control-mode check: soak-5 S014's message sequence (Leave Cable without
  the offboard flag) re-sent at once and every 0.5 s until applied, samples
  of the previous mode not judged, episodes ending when PX4 leaves the mode,
  and the guard re-sending px4_ros2's message (`control_mode_config_test.cpp`)

Typical package-only commands:

```bash
colcon build --packages-select iii_drone_mission
colcon test --packages-select iii_drone_mission --ctest-args --output-on-failure
colcon test-result --verbose
```

## Extension Guidelines

- keep parsing and validation close to `mission_specification.cpp`
- prefer explicit defaults for optional mission fields
- add tests for every new mission-file field, because malformed mission config is expensive to debug at runtime

## License

MIT, see [LICENSE](LICENSE).
