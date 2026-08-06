# Reference Package, Auto-Zero, and Fatigue Runtime

## Safety status

This repository contains a complete PC-side candidate implementation, not a
claim of live hardware acceptance. The advanced limit, wheel, and multi-hour
operations remain fail-closed until a fresh `CompatibilityProfile` contains a
separate live-verification record for each requested operation. Source-code
presence, marker strings, a matching vendor executable, or a healthy feedback
stream cannot authorize motion by themselves.

The implementation in this document performs no automatic deployment. The
robot's persistent files are read-only: no upload, remote compilation, rename,
configuration edit, chmod, or deletion is available from the application.

## Immutable package anchor

`resources/swing-leg-test-260603.zip` is the immutable vendor reference. The PC
checks the archive, AArch64 `swing_leg_run`, and recorded SHA-256 identity. The
vendor INI exposes a whole-leg `enable_legs_mask` and `hipx_pos_list`; neither
is evidence of a per-joint wire protocol. The application therefore uses the
package only as an identity and behavior anchor.

The future executable route deliberately retains the vendor process's ECAN
initialization and ownership sequence. `ExistingFactoryReferenceAdapter`
translates a PC-authored operation contract into the already installed
`swing_leg_run + LD_PRELOAD` path. It has no stage/deploy method and cannot
select itself: the fresh Profile must choose `factory_ecan_isolator`, list the
exact operation as verified, and expose every required isolator capability.

## AutoSetHome2 boundary

AutoSetHome2 is a whole-robot calibration program. It is not a per-joint
mechanical-limit detector and is never started by normal motion, a contact,
reconnect, fault recovery, or a fatigue checkpoint. The application only
parses already captured AutoSetHome2 text into states, transitions, terminal
state, and failure evidence. The parser distinguishes `ENTER`, `EXIT`, and
`source --> target` records, retains the transition target when a real log
prints the source `EXIT` later, and still requires an observed routine/terminal
exit before reporting a clean completion. Parsing creates no command path and
never writes a zero.

A future AutoSetHome2 workflow must remain separate and require explicit
operator authority, an unloaded robot, no sender, pre/post feedback capture,
and its own cleanup proof.

## Runtime layers

The safety ownership is intentionally split:

1. `reference_runtime.py` validates selections, fixture conditions, numerical
   bounds, operation ordering, fatigue segmentation, and immutable contracts.
   It opens no SSH connection.
2. `compatibility.py` builds the cross-node, read-only Profile and assigns
   authority per operation. Capability markers are evidence only.
3. `ExistingFactoryReferenceAdapter` refreshes the Profile and physical-health
   evidence before and after every sequential operation.
4. `RobotConnection` owns the asynchronous supervisor, exact environment
   mapping, shared remote lock, service handoff, output evidence, and cleanup.
5. `cd1_factory_joint_isolator.cpp` owns the same-cycle feedback guards and the
   body-limit and J4 state machines on the candidate route.

No UI parameter can bypass these layers. Public factory calls reject private
`_reference_*` values, and reference dispatch validates the immutable contract
before creating a launcher environment.

## Selection and operation ordering

The operator explicitly selects legs and joints. Selecting more than one leg
does not add J4 or any other joint. A segment expands into sequential units:

- one `body_limit_cycle` for every selected leg and every selected J1/J2/J3;
- one coordinated `wheel_low_speed_cycle` for all selected J4s, if J4 was
  explicitly selected.

J2 and J3 are exposed as distinct acceptance targets, while the command
contract explicitly records their mechanical coupling. A J2 or J3 target may
hold the paired companion; the held axis is never silently counted as the
accepted target. Only one body target is explored at a time.

The visible `Safety parameters...` dialog edits only bounded fields that feed
the immutable PC plan: J1-J3 half travel, approach speed and acceleration,
body/wheel resistance thresholds, confirmation samples, stall speed, backoff,
feedback timeout, temperature limit, requested cycle duration, J4 speed,
segment size, segment pause, and the overall duration ceiling. Fixture and
these fields are frozen while a run is active. Except for the existing J4
speed and cycle-count preferences, safety values and fixture acknowledgement
are session-scoped so a different robot or stand cannot inherit them silently.

## Fixture and stand policy

Long-running reference tests default to `unconfirmed` and cannot arm. SSH and
joint feedback cannot prove the physical stand, so the operator must select an
explicit setup:

- `body_joint_fixture` (`mode=1`): body independently supported, only J1-J3,
  and the complete selected sweep/backoff volume clear;
- `wheel_fixture` (`mode=2`): body supported, only J4, every selected wheel
  suspended and clear of guards, cables, and stand members;
- `full_clearance_fixture` (`mode=3`): body supported, with complete clearance
  for every selected body joint and wheel.

The PC rejects incompatible selections. Every reference contract carries
`CD1_REFERENCE_RUNTIME=1`, `CD1_FIXTURE_MODE`, and
`CD1_FIXTURE_ACKNOWLEDGED=1`. The candidate isolator validates the combination
before the first active joint frame. It emits `TEST_ENVIRONMENT_ACCEPTED` on
success or `TEST_ENVIRONMENT_REFUSED` and interrupts before the active frame on
failure.

Fixture selection does not alter gains, speed, torque thresholds, or route
authority. Start torque remains a per-axis baseline, and any unexpected fixture
contact is handled as physical resistance. Thresholds still require later
hardware validation for each fixture/model combination.

Fixture acknowledgement is not persisted in `QSettings`. Every application
start returns to `unconfirmed`; reconnecting a different CD1 or changing the
stand requires a fresh physical-clearance acknowledgement.

## J1-J3 limit and obstacle state machine

A confirmed contact requires several consecutive fresh samples satisfying all
of the following:

- absolute torque exceeds the configured confirmation threshold;
- torque has risen meaningfully above the fresh per-axis baseline;
- measured velocity is near the stall threshold;
- command-to-feedback tracking error is meaningful.

This makes torque the primary resistance signal without treating one noisy
sample or a constant gravity load as a mechanical limit. Resistance alone still
cannot distinguish an unexpected obstacle from an intended end stop. A contact
is eligible to consume a mechanical-limit hit only when the commanded travel is
inside the bounded edge region of the current search. Earlier resistance is an
obstacle: it must unload and reverse, but it does not consume a limit hit or make
the cycle appear complete. Both cases follow the same bounded reversible
sequence:

1. ramp toward the current side at the configured speed and acceleration;
2. hold the contact candidate while collecting consecutive evidence;
3. reverse in the same protection cycle and back off a bounded distance;
4. require feedback proof that the joint moved away and resistance cleared;
5. emit distinct obstacle or limit evidence and continue toward the opposite
   side;
6. only after both edge contacts are proven, return to the feedback-derived midpoint and
   require a final confirmation before release.

The software travel cap and an early obstacle are not accepted as physical
limits. Obstacle reversals have their own counter and cannot exhaust or satisfy
the planned limit-hit budget. Stale or
non-finite feedback, emergency torque, overspeed, missing backoff proof,
midpoint-return failure, or an exhausted reversal budget blocks the entire
operation. No zero or calibration value is written.

## J4 low-speed wheel state machine

The visible requested speed is bounded to `0.01..0.25 rad/s`. A
`WheelLowSpeedPlan` also bounds acceleration, feedback age, position lead,
overspeed, normal resistance torque, emergency torque, stall speed, stop speed,
stop-confirmation duration, and consecutive contact samples.

Every selected wheel must provide fresh 16/16-status feedback before the group
can leave zero. Normal resistance requires torque plus low-speed evidence over
multiple samples. When any selected wheel confirms resistance, the complete
group is commanded to zero. Direction changes only after every selected wheel
has remained below the stop threshold for the required duration. Emergency
torque, overspeed, excessive position lead, stale feedback, or a missing wheel
is a hard block rather than an automatic retry.

J4 never enters the J1-J3 mechanical-limit scanner. Historical global SDK,
`MOTION_SDK_MODE`, `SDK_MODE`, `JOINTS_CMD`, NAV, and cargo/state16 paths are
not fallback routes for this operation.

The legacy global-SDK daemon, direct-cycle sender, and unsupervised vendor
`start()` methods reject before opening remote I/O. They remain in source only
as reviewable history; no caller can use them as a bypass around the reference
runtime contract.

## Multi-hour segmentation and checkpoints

The plan computes the complete number of sequential operations and raises a
too-short requested body cycle to cover center-to-side-A-to-side-B-to-midpoint,
including acceleration and settle allowances. It rejects any plan whose
estimated motion plus bounded operation/checkpoint overhead exceeds the
operator's maximum duration.

Runs are divided into bounded segments. The adapter performs these six
cross-node checks from one fresh Profile at every segment boundary:

1. identity node reachable and authenticated;
2. exact existing artifacts and required capabilities present;
3. identity services active and ECAN link `LOWER_UP`;
4. healthy 16/16 feedback from the identity or companion node;
5. at least 25% CPU idle and 2048 MB available on every involved node;
6. no conflict process or residual sender; remote `flock` remains the atomic
   ownership decision.

Temperature must also be fresh and below the existing UI threshold. Every
individual operation is followed by another complete Profile refresh and
temperature check before the next leg/joint can start. A revoked route, changed
hash/capability, feedback loss, resource failure, residual sender, stale
temperature, incomplete markers, or cleanup anomaly stops the session.

Each operation has its own deadline (`contract maximum + bounded margin`) as
well as the overall fatigue deadline. Adapter exception messages are normalized
and bounded in the PC trace so the exact failure reason is retained without
creating unbounded log lines.

## Launcher ownership and cleanup

The candidate launcher validates the existing `/run/lock/cd1-motion.lock` as a
regular, non-symlink file owned by `user`; it creates it as `user:user/0664`
only when absent, opens it read-only, and acquires non-blocking `flock`. This
avoids root `O_CREAT` failures on systems with `fs.protected_regular`.

The launcher checks services, ECAN, CPU, memory, recent critical errors, and
sender processes before starting. While holding the shared lock, it verifies
all four existing artifacts as regular non-symlink files with exact SHA-256,
and repeats the same proof immediately before process execution; a file change
at either point aborts before motion. The feedback listener is established
before the exclusive service handoff. After the isolator has announced its
ready gate, but immediately before `motion_master` is stopped, the read-only
command snapshot helper requires at least five stationary command frames
spanning at least 0.20 seconds, all 16 command velocities at or below
`0.001 rad/s`, no more than `0.002 rad` position drift, no more than `0.25 N·m`
torque drift, absolute feed-forward torque no greater than `30 N·m`, and an
unchanged gain/control signature across the proof window. It writes one
root-owned, mode-0600, single-link tmpfs snapshot with exclusive creation. The
isolator rejects a snapshot older than five seconds and revalidates ownership,
mode, link count, exact size, checksum, finite values, gains, and control mode,
then forces velocity and torque fields to zero before using the positions as
strict unselected-slot holds.

Operation acceptance is independent of the isolator's own markers. The
external sniffer must provide exactly 16 strict, unique slot records; embedded
diagnostic text and duplicate slots are rejected. A body target must demonstrate
the planned minimum independent position range (up to the bounded 0.30-rad
acceptance cap), while all unselected slots remain inside their hold envelopes.

Every reference safety failure rewrites the current command to all-passive,
attempts that passive frame with burst count fixed to one, latches all later
frames passive, and only then raises `SIGINT`. Normal completion uses a distinct
passive-before-signal marker, so a caught signal or failed passive send cannot
masquerade as success.

Cleanup disables recursive traps, interrupts the exact owned runner, stops the
temporary sniffer, removes only known volatile feedback/snapshot/gate objects,
and only then restores and rechecks `motion_master`. It confirms both services
and the absence of `swing_leg_run`, and emits either
`NO_DEPLOY_RUNTIME_CLEAN` or `NO_DEPLOY_RUNTIME_DIRTY`. This ordering prevents
a temporary dual feedback receiver during restoration. A cleanup failure
overrides an otherwise zero command exit. A contradictory “restored then dirty”
log is still rejected.

Every segment also owns a random 128-bit run identity, cancellation-token path,
and root-owned runner record. The identity is present in the exact `timeout`
command line. Escalation validates the secure runner inode, numeric PID,
`timeout` executable, `swing_leg_run` argument, and matching run identity before
raising `SIGINT`; this prevents a stale/reused PID from targeting another
page's similar process. A preflight failure or lock refusal cannot trigger
process-name cleanup. Postflight fallback is allowed only after a matching
`REFERENCE_RUNNER_READY` identity was observed and services/runtime objects are
already proven clean. Emergency cleanup remains limited to this exact runner,
the known volatile feedback/snapshot objects, and the mutually exclusive
channel.

## Debug evidence

Two PC-local JSONL layers are used:

- `debug/runtime/runtime_debug.jsonl` captures application lifecycle,
  unhandled process/thread exceptions, worker failures, fixture changes, and a
  bounded previous-file rotation. Worker traceback capture does not depend on
  being able to attach a custom attribute to the original exception.
  `fatal_debug.log` receives `faulthandler` output.
- `debug/fatigue/<run_id>.jsonl` uses a UTC timestamp plus a complete random
  128-bit UUID and captures the immutable plan, package hash,
  fixture policy, exact operation contracts, pre/postflight samples, dispatch,
  per-operation markers plus target position range and peak torque,
  checkpoints, cancellation, cleanup, and final reason. Every pre/postflight
  checkpoint also retains model evidence, exact observed file hashes,
  capabilities, services, ECAN state, route status and
  `verified_operations`. The active file
  rotates at 32 MiB and keeps at most eight historical parts.
  `<run_id>.plan.json` is exclusively created and retains the first redacted
  authorization plan; a pre-existing anchor refuses identity reuse rather
  than appending a second run beneath it.
  `<run_id>.status.json` retains the newest terminal event, so bounded
  retention cannot erase the run anchor or outcome.

Every complete reference-runtime stdout/stderr line is also retained as a
`factory.output` event. A line longer than 64 KiB is a fail-closed protocol
error rather than a reason to truncate evidence silently.

High-rate observations are throttled while every state/action transition is
retained. Credential-like keys and inline values are redacted. Logs are never
copied to the robot. If the fatigue log becomes unwritable during an abort,
physical cleanup still runs first; the log failure is appended to, rather than
replacing, the original feedback/temperature/route stop reason.

The packaged executable accepts only the explicit `--offline-smoke-test`
diagnostic flag for automated startup validation. It initializes the same UI
and debug stack, performs no connection, and exits through the Qt event loop
after approximately 1.5 seconds; `--help` or ordinary startup never imply this
behavior.

Release packaging includes the reference resources, protected isolator source,
and command-snapshot helper. Historical global-SDK, direct-cycle, and
unprotected vendor sender payloads remain reviewable in the source tree but are
deliberately excluded from the EXE distribution.

## Known limitations and required live work

- No compatible robot is currently available, so the new source has not been
  compiled on the target or exercised against live ECAN feedback.
- The known robot-side isolator hash is not the advanced source in this tree;
  advanced capability discovery and offline tests therefore must not unlock it.
- Linux C++ is checked by the repository's Ubuntu CI workflow; Windows MinGW
  cannot compile this preload library because it lacks Linux `dlfcn` and socket
  interfaces.
- Fixture selection records an operator assertion; it cannot sense mechanical
  clearance. Per-model and per-fixture thresholds still need protected live
  characterization.
- AutoSetHome2 remains outside the normal runtime.

Future acceptance must proceed one operation and one model at a time: read-only
Profile, exact artifact/hash review, zero-command fixture preflight, one
low-speed target, physical/feedback/torque evidence, same-cycle unloading,
postflight 16/16 feedback, empty sender list, released PC/remote locks, and an
explicit “restored, may continue” handoff. Only that evidence may add the exact
operation to `verified_operations`; it must never unlock the global SDK.
