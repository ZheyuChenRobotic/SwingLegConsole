# Reference Package, Auto-Zero, and Fatigue Runtime

## Scope

`resources/swing-leg-test-260603.zip` is an immutable copy of the vendor
`swing_leg_run` package.  The PC verifies its AArch64 identity and SHA-256
before it is used as a planning anchor.  Its `enable_legs_mask` and
`hipx_pos_list` describe a whole-leg hip-x program.  They are not evidence of
a single-joint protocol and must never be converted into a joint bitmask.

No code in `controller.reference_runtime` opens SSH, uploads a file, writes to
the robot, or launches the vendor executable.  The module is intentionally a
PC-side planner and audit trail.

## Fatigue schedule

The UI creates a local fatigue plan before any start request.  It supports the
existing single-joint, multi-joint, and multi-leg selections but only records
those selections; the actual sender remains the independently selected and
freshly verified CompatibilityProfile route.

For multi-hour tests, the plan divides requested cycles into bounded segments.
The executor contract is fail-closed between every segment:

1. fresh feedback must cover 16/16 joints;
2. the selected CompatibilityProfile route must still allow motion;
3. no sender may remain after the preceding segment;
4. the maximum temperature must stay below the existing UI temperature limit;
5. an incomplete segment, missing feedback, or any cleanup anomaly ends the
   session without automatic resume.

The plan itself is not an authorization to move a robot.  `route=none`, a
failed profile, an unknown package hash, or an unverified isolated joint route
remains blocked.

Even a generally supported CompatibilityProfile route is insufficient by
itself: a fatigue or limit adapter must carry its own explicit live-verification
flag. This prevents a short single-axis proof from silently becoming approval
for hours-long cycling or a mechanical-limit search.

`run_fatigue_session()` is the reusable executor contract. A hardware route
adapter supplies only three callbacks: start a segment, return its complete
feedback/cleanup result, and emergency stop. The runner records every state
transition and calls emergency stop for adapter exceptions, incomplete cycles,
bad checkpoints, or unconfirmed cleanup. It does not infer a route from the
archive and does not open a connection itself.

## Limit probes

`create_limit_probe_plan()` provides the same PC-side contract for one or more
selected joints: approach, multi-signal contact confirmation, explicit
backoff, and return. Contact requires fresh feedback plus rising torque, low
velocity, and tracking error together; any isolated signal is insufficient.
The plan also bounds an approach acceleration and a settle interval before the
search starts, so a future adapter must ramp into a low speed rather than step
directly into a mechanical contact.
The plan emits `limit_contact_confirmed_backoff_required`, never a zeroing
result. As with fatigue, an adapter must hold a verified isolated route before
it can execute the plan.

`LimitExplorationSession` makes the contact rule stateful for J1/J2/J3 and for
multiple selected legs.  Every axis keeps its own approach direction and
confirmation count.  A physical limit and an earlier obstacle are deliberately
handled in the same conservative sequence:

1. require several consecutive samples with a meaningful torque rise above
   the fresh per-axis baseline, low velocity, and tracking error;
2. reverse by the bounded backoff distance;
3. require the adapter to confirm that resistance cleared;
4. continue in the new direction, rather than treating ordinary contact as an
   end-of-test condition.

Torque is therefore the principal resistance signal, but never the sole
signal or a raw absolute-value trigger.  Stale/non-finite feedback, an
emergency-torque threshold, a missing
backoff confirmation, a failed backoff, or too many reverse cycles is a hard
hold condition.  This keeps obstacle response reversible while preserving a
small, auditable emergency-stop set.  The session never writes a zero, changes
calibration, or commands a route by itself.

## J4 low-speed plan

The main window exposes a `J4 low speed` setting from 0.01 to 0.25 rad/s.  It
is mirrored to the existing PC-side parameter model and creates a
`WheelLowSpeedPlan` with bounded acceleration, position lead, and feedback
timeout.  This is a human-selected planning speed, not a bypass around route
verification.  It stays locked until a dedicated feedback-clamped J4 route has
its own live verification record.  The existing connection, temperature,
torque, and angle displays are intentionally not changed.

J4 is deliberately excluded from the J1/J2/J3 mechanical end-stop search:
the historical test record identifies it as a wheel joint, not a two-sided
mechanical-travel calibration axis.  Its future route must instead require
fresh feedback, speed/position-lead bounds, and an explicit release check.

## AutoSetHome2

AutoSetHome2 is recorded as a whole-robot calibration policy only.  The
ordinary joint/limit/fatigue path never starts it.  A mechanical limit contact
is not an automatic zeroing event.  Existing AutoSetHome2 output can be parsed
as read-only evidence of states, transitions, terminal state and failure words
for later diagnosis; parsing it does not create a control path.

An explicit future whole-robot calibration workflow must require separate
operator approval, an unloaded robot, no active sender, and pre/post feedback
capture.  It is intentionally outside this runtime.

## Debug data

Each requested run creates a redacted local JSONL record below the app data
directory in `debug/fatigue/`.  It captures the plan ID, package identity,
selection, compatibility status, segmentation, checkpoint outcome, cleanup
state and stop reason.  Keys matching password, passphrase, token, secret or
private-key are redacted.  The trace is PC-local and is never copied to the
robot.

The limit state machine additionally writes `limit.action` records whenever a
candidate, reverse/backoff, resume, or hard hold is selected.  A future route
adapter must add its raw feedback samples, command acknowledgement, and
backoff-clear evidence to the same PC-local trace before it may be treated as
an executable route.
