# Drawn patterns

Draw one cycle in the Dashboard, preview it with the Speed control and save it to your library. Connect to a nearby OSSM, choose Prepare and follow its homing prompts. Press Play. On the classic OSSM the wired knob sets Speed. At zero, the pattern holds its place. Raising Speed resumes the same path. Stop brakes along the same path as zero Speed, then ends playback. Choose a Depth and Stroke that leave at least one native step of travel before pressing Play. You may adjust a valid window while the pattern is still waiting at zero Speed before its first move. Once Speed is positive or the pattern has entered its path, changing either travel endpoint brakes the moving shaft along its current path, then ends playback with `window_changed` (or `limits_zero` for a zero-width window); a new Play uses the new window. Setting the window to zero also ends an armed session.

**Offline replay.** Return to the menu and select Save to OSSM in the Dashboard. The OSSM keeps four named slots across power cycles. Saving replaces the chosen slot. Select **Saved patterns** in the wired menu, turn the encoder to a name, then click to choose it. An asterisk marks the current selection. A long press or Back leaves the selector. Choosing a name returns to the menu with Streaming highlighted and the motor stopped. With the wired remote, select Streaming, complete its normal preflight and double-click the encoder to play the saved curve. Double-click again to brake and stop. A further double-click while it brakes stops at once. A long press returns to the menu. Booting or reconnecting leaves playback stopped. The ALT controller lacks the wired encoder and speed knob. Use the Dashboard’s saved-pattern playback with an explicit software speed on that controller.

The optional BLE setting `setting.afterHomingPosition` sets the parking distance in millimetres from the retracted, backed-off reference after homing. Its range is 0–100 mm. The controller limits the target to the measured usable stroke. The default of 0 mm parks at the retracted reference. The setting is held in memory until reboot.

## BLE protocol

Probe the OSSM with `sensor.read` at `pattern.play`. Version 1 returns `version`, `hasSpeedKnob`, `active`, `stored`, and `periodMs`. The effective period becomes available after the controller evaluates the curve against the calibrated travel and current motion limits.

With speed law version 2, the requested peak on a classic OSSM is 1,000 mm/s at 100% Speed. The controller evaluates the curve in the actual travel window and limits its steepest part by backend speed, acceleration, jerk and sampling. Intermediate percentages select the corresponding fraction of the attainable phase rate. Saved files retain their original period for compatibility. The Speed control sets the tempo of a moving curve.

The `speedEnvelope: 4` planner allows the jerk already present in the drawing to increase with the cube of playback Speed. Playing the same curve twice as fast requests twice the peak velocity, four times the peak acceleration and eight times the steady path jerk. The planner calculates the fastest cycle within the configured velocity and acceleration, the output update rate, and a finite limit on the acceleration change per update. It keeps a separate smoothing allowance for the additional jerk from a live Speed edit. Lowering Speed or releasing a pause preserves the current phase and rate while the clock changes tempo. The existing `speedLaw: 2` control, state and heartbeat formats are compatible. The dedicated `pattern.speed` read includes the envelope revision and `steadyJerkLimitMmS3`, the permitted steady base-path jerk at the target Speed in mm/s³.

A direct or saved-slot Play with a zero-width travel range returns `limits_zero`. Even small nonzero Depth and Stroke settings can round down to zero native steps. Expanding that range leaves playback stopped.

Zero Speed requests an infinite cycle time. A Play begun at zero waits in place. A running curve brakes to a stationary point, holds there under its current owner and resumes from the settled phase when Speed rises. Explicit Stop also brakes to a stationary point, then ends the session. Lease expiry, loss of the controlling connection, a transfer of control and a Stroke or Depth change brake the same way and end with their own reason. Guard trips, a second Stop and leaving Streaming end it at once. An authored pause point scales with Sensation independently of the Speed control.

Losing the controlling BLE connection sets the remote Speed to zero at once, so a new controller and the next Play start from zero. A moving remote drawing brakes along its path and ends with `remote_release`; the OSSM returns to the menu only after that brake, unless a new controller issues a motion command first. A previously explicit zero remains zero through disconnection and reconnection. A fresh connection can read status without claiming motion. During shutdown of positive legacy motion, the remote speed eases down from the lower of the current remote input and the applied speed. A fresh accepted driving command can take control.

Pattern status advertises `speedLaw: 2`. An active status or `pattern.keepalive` includes `speedPlan`, an array in the order `[speedPct, nominalMmS, plannedPeakMmS, state, limit]`. The two speeds use millimetres per second rounded to one decimal place. `nominalMmS` is the Speed percentage times the configured nominal maximum. On a classic OSSM this maximum is 1,000 mm/s. `plannedPeakMmS` is the planned peak of the base drawing, before an optional vibration is added. Both describe commands. The top-level legacy numeric `periodMs` uses zero when no finite cycle is set. Read `sensor.read` at `pattern.speed` for the same named fields with version 2 and an explicitly nullable `periodMs`. Its `phaseRateHz` is the continuous target in cycles per second. Millisecond periods round up for compatibility and saturate at 4,294,967,295 ms for very small positive settings. A finite positive rate remains available in `phaseRateHz`. A long stopped diagnostic may omit the version flag from the main status. The separate read remains available. States are `idle`, `waiting`, `running`, `pausing` and `paused`. The limit identifies `speed`, `acceleration`, `jerk`, `sampling` or a `flat` path. The value `backend` identifies a lower drive or transport ceiling. Earlier envelope revisions can report `vibration` when they slow the base curve to reserve capacity for a carrier.

The controlling RAD BLE connection can write `motion.speed` with an integer percentage from 0 to 100. `motion.speedBle` also accepts fractions and preserves the selected speed source. Knob arbitration determines the effective setting. Legacy text motion commands and transfers of ownership still end the old loop: `set:` commands and ownership transfers brake it first, while mode and `stream:` commands stop it at once. Earlier firmware advertising only `liveSpeed` applies its authored-period ceiling and ends a moving loop on a write of zero.

While a loop is active, status and every `pattern.keepalive` or `pattern.stop` reply report `stage`: `positioning` while the shaft approaches the first point, `playing`, `paused` while Speed is zero (including a Play waiting at zero), or `braking` once a stop has been requested. A brake also reports `stopReason`, the reason it will end with. Neither field is present while idle.

After playback ends, the optional `lastStop` object reports the first stop reason and the stage (`waiting`, `positioning` while approaching the first point, or `playing`). `atMs` is uptime in milliseconds, `elapsedMs` is milliseconds since the accepted Play request, `frameGapMs` gives the age of the last accepted playing frame, and `driverResult` is the signed backend result when applicable. An explicit stop reports `stop`. A missed hardware refill reports `pulse_underrun`. Reading status, issuing another Stop or returning to the menu preserves the record. The next accepted Play clears it.

| Operation | Arguments | Behavior |
| --- | --- | --- |
| `pattern.play` | `samples`, `periodMs` | Start a live loop from stationary, homed Streaming. |
| `pattern.play` | `{}` | Play the pattern stored on the OSSM over the same live connection. |
| `pattern.keepalive` | `{}` | Renew the active loop. Send once per second. Five seconds without renewal brakes it to a stop (`lease_expired`). |
| `pattern.stop` | `{}` | Brake the loop along the zero-Speed path, then end it with `lastStop.reason` `stop`. The reply can still report it active while it brakes. A second `pattern.stop` ends it at once. To leave Streaming, use `target.set` at `target.menu`. A menu request does not cancel a homing run (the reply says `deferred` and the OSSM reaches its menu when homing ends); to stop homing, use `target.emergencyStop`. |
| `pattern.save` | `samples`, `periodMs` | Replace the selected pattern while stopped at the menu. |

All five operations require the connection's RAD BLE control lease. The original `samples` field contains 16–128 unsigned byte positions encoded as hexadecimal pairs. A byte of 0 is the shallowest extension in the configured travel window. A byte of 255 is the deepest. For example, a cycle starting at 0, reaching 255, then falling to 64 starts shallow, fully extends within that window, then retracts to about one-quarter extension. The established `stream:<percent>:<time>` waypoint interface uses the opposite percentage convention. Each sample occupies an equal fraction of the requested 500–60,000 ms cycle. The last interval joins the last sample to the first. All supported interpolants keep each segment between its endpoints. The original version 1 firmware shares velocity at each knot. Version 2 also shares acceleration. Playback starts at a minimum to enter the cycle from rest. The device sets the travel window and stretches time to respect its motion limits.

**Approach.** From wherever the shaft rests, the first rows move it to that minimum on a smooth curve: progress follows s(u) = 35u⁴ − 84u⁵ + 70u⁶ − 20u⁷, so speed, acceleration and jerk are all zero at both ends. These are ordinary timed rows on the same bounded-jerk clock as the drawing; no point-to-point (trapezoidal) move is used. At 100% Speed the approach is no faster than the drawing's own peak and uses the drawing's acceleration and jerk budgets, and it scales with Speed. Speed zero pauses it on its curve, a later Speed resumes it, and Stop, lease expiry and lost control brake along it. Status reports the stage `positioning` until the drawing itself begins from rest.

For STEP/DIR, the firmware locates the first half-step crossing within each 2 ms phase frame. Rows with effects search the original 2,048-point grid outward from a linear estimate between the row's two ends: a monotone row gets exactly the bisection result in two or three trials instead of eleven. FastAccelStepper distributes the signed pulses until the next crossing and the controller carries timer rounding forward. A pause preserves direction. The queue preloads up to ten pulse groups and aims for 16 ms of driver-reported time, about 20 ms including the active group. An exhausted queue stops playback. An explicit Stop first brakes along the zero-Speed path; once the shaft is stationary, ending playback drains the finite pulse tail for up to 25 ms. A braking Stop that has not settled within 5 s ends at once. Physical revocation flushes the pulse queue immediately. The serial backend sends bounded absolute targets every 20 ms through the existing acknowledged drive interface. At 20 pulses/mm, one commanded step spans 0.05 mm. These timings describe commands. Actual drive response requires physical measurement. The Dashboard needs a BLE connection for a live session. The wired remote can initiate offline playback of the saved curve.

Historical prototypes and design discussions are available in the [original pattern branch](https://github.com/KinkyMakers/OSSM-hardware/pull/261), the [Bézier proof of concept](https://github.com/KinkyMakers/OSSM-hardware/pull/208) and the [streaming planner](https://github.com/KinkyMakers/OSSM-hardware/pull/319).

## Named slots

When the pattern status advertises `libraryVersion: 1`, read `sensor.read` at `pattern.library`. It returns `version`, `capacity` (4), `selected` (0–3, initially 0), and an array `slots` of occupied entries with `slot`, `name` and `periodMs`. When the status also reports `libraryPageSize: 1`, send `{"slot":0}` through `{"slot":3}` as the read arguments. Each response uses the same fields and contains only the requested entry. An empty slot returns an empty array. Reading one slot per request keeps even fully escaped names within the BLE response limit. Names use 1–24 UTF-8 bytes. Trim surrounding spaces and omit control characters.

| Operation | Arguments | Behavior |
| --- | --- | --- |
| `pattern.save` | `slot`, `name`, `samples`, `periodMs` | Save to that slot while stopped at the main menu. The first occupied slot becomes the default. |
| `pattern.select` | `slot` | Make an occupied slot the wired default. Requires the stopped main menu. |
| `pattern.play` | `slot` | Start the specified occupied slot through the normal guarded live connection. Its selection for the wired remote stays as set. |

The original commands still target the selected slot. The first boot after upgrade reads an existing one-slot record as slot zero with the name “Saved pattern”. A new save commits the waveform and catalog together. Selecting or saving a pattern never starts the motor.

### Curve precision and firmware compatibility

The pattern status field `interpolationVersion: 2` selects periodic quintic interpolation with shared velocity and acceleration at each knot. A missing field selects the original harmonic cubic interpolation. Both start at the first minimum, pass through the transferred positions, preserve holds and repeat around the seam. The Dashboard uses the connected firmware's interpolation for the dashed device preview.

A device reporting `maxSampleBits: 16` accepts `samples16` in place of `samples` on play and save. Supply exactly one of these fields. Each Q16 sample is four big-endian hex digits from `0000` to `ffff`. A packet holds 16–64 Q16 positions or 16–128 legacy Q8 positions. The Dashboard prefers 64 Q16 positions and tests whether 128 Q8 positions capture a narrow feature that falls between them. Older devices receive the original Q8 commands. Their firmware rejects a Q16-only command.

When both `maxSparseSamples: 1024` and 16-bit support are advertised, an additional exclusive field, `samples16Runs`, can preserve short features among long holds. Each eight-character entry has a four-digit inclusive end index, then a four-digit Q16 position, both unsigned big-endian hex. Starting at index zero, hold that height through the end index. Start the next run at the following index. Include one to 32 runs with strictly increasing ends and distinct adjacent heights. The final end must be `03ff` (index 1023). For example, `01ff000003ffffff` describes 512 minimum samples followed by 512 maximum samples. The same periodic quintic reconstructs between knots. The Dashboard tests the reconstructed curve against the editable source and enables transfer only inside its 1% stroke tolerance.

Existing single-slot and four-slot records load at their original precision. An unannotated library stores ordinary edits and the selected slot atomically in `libraryV3` until its first annotated save. Upgrading leaves the previous `libraryV2` or `curveV1` snapshot intact. Downgrading therefore restores that snapshot, including any previous slot contents replaced since the upgrade. Check the displayed name and slot after changing firmware. Playback still requires a deliberate Play or wired double-click.

## Measuring the timing of a speed change

The read-only USB command `clock <nonce>` echoes the unsigned decimal nonce
and the device uptime in milliseconds as `RAD_CLOCK <nonce> <uptime>`. A
host can bracket this response with its own send and receive times while the
shaft is stopped to register the two clocks.

`patterntime 0` reads the newest accepted playback rate change.
`patterntime <sequence>` reads one of the last eight changes by sequence.
The response is `RAD_PATTERN_TIME sequence uptimeMs periodMs phaseNanoCycles rateMicroHz phaseAccelerationMicroHzPerSec leadBoundMs first serial leadKnown`.
An unavailable sequence returns `RAD_PATTERN_TIME unavailable <sequence>`.
The three flags are decimal zero or one. Uptime and phase refer to the
producer accepting the first frame at that governed rate. The final
flag marks a known upper bound on the remaining queue delay. Serial-path
shaft arrival requires independent measurement. The first flag identifies
the first rate in a new Play. Read the records after Stop to measure live
adjustments without issuing USB commands during playback. A stationary
software entry followed by timed STEP output also records the first accepted
raw frame. This record can repeat the same rate and Sensation. Its frame
index and observed queue-start delay bracket the new hardware timing origin.
A required finite re-prime after a hard stop can already have emitted one step.

After Stop, `patternbuffer` reports
`RAD_PATTERN_BUFFER lastQueuedUs minRunningUs maxQueuedUs immediateTurns lowWaterYields movingPlanTotalUs maxMovingPlanUs`.
The queue durations are sampled after accepted raw pulse commands. They exclude
the entry currently executing in the driver. A minimum of 65535 indicates no
running-queue sample. An ordinary visit offers up to three frames. When a
successful append leaves less than 14 ms and more prepared frames are ready,
the feeder can offer up to five additional frames during that visit. It
releases the control mailbox and rechecks the lease, controls and guard before
each additional frame. The scheduler permits up to two immediate return visits
before yielding. The driver admits at most 16 ms of queued motion and the
stop-drain limit is 25 ms.
Moving-plan times count wall time, including preemption, for newly planned
frames whose target changed. Divide the total by the moving-frame count in
`patterncost` to obtain the mean.

On STEP/DIR, a separate task prepares 2 ms frames in RAM. It stores the
changed words of the controller state exactly. The software buffer holds
up to 64 frames, with room for at least 16 even when every word changes.
The feeder checks ownership and safety for each hardware submission. It can
help calculate one frame when the software buffer runs low and the peripheral
has space covered, or when no software frame is ready. Both cores calculate
outside the controller mailbox and publish against the same generation and
frame number. The peripheral's lookahead and the Stop limit stay unchanged.

Every live Speed or Sensation edit on a running STEP/DIR clock finishes up to
sixteen prepared frames of the current law (32 ms): a change between positive
Speeds, a change to zero, a resume while braking, and a Sensation edit on a
marked drawing. The new plan, including braking to zero, starts at their exact
final position, rate and acceleration. With the 16 ms hardware queue, the
planner has 48 ms to publish the first frame of the new law, so no edit waits
for a frame calculated on demand. A second edit during that handoff replaces
the pending goal at the same boundary. Once every frame of the applied law is
used, a further edit keeps up to sixteen frames of the pending law instead.
Status and timing records report the applied goal and strength when the
hardware accepts its first frame. A change to the acceleration cap discards the
prepared prefix. An explicit Stop brakes like zero Speed, then ends. A second
Stop, guard trips and loss of ownership revoke playback immediately.
Serial motion continues to submit one acknowledged 20 ms target at a time.
Play reports busy when the planner or its workspace cannot be allocated. If the planner worker's task stack does not fit in internal RAM at once when the worker is first started, Play retries for about three seconds before it returns `resource_exhausted`. The first STEP/DIR Play after entering Streaming allocates the planner (about 3 KB), its 3,840-byte ring and the worker's 4 KB stack. While Streaming stays open, Stop keeps these blocks and parks the worker, and each later Play reuses them instead of allocating them again from a heap that Bluetooth, Wi-Fi and TLS work fragment between Plays. A Play that starts while the previous worker is still finishing a calculation takes a second set, and only one set is kept afterwards. Leaving Streaming releases them; the parked worker exits within 250 ms. A marked drawing still allocates its marker index for each Play. While a drawn pattern plays, the background pairing-status check of an unpaired OSSM waits and runs after Stop, so its TLS handshake takes neither the worker's RAM nor time on the planner's core. For the same reason a dropped MQTT session reconnects only after playback ends; an established session stays connected.

After Stop, `patternplanner` reports
`RAD_PATTERN_PLANNER prepared discarded emptyTurns maxPrepared plannerStackFreeBytes`.
The first two counters describe software frames published and discarded on
changes of control. Empty turns count feeder visits with no available frame
after initial warmup. Maximum depth is measured in software frames. The last
field is the worker's minimum unused stack in bytes since the worker started,
as last sampled. Zero indicates no reading. After Stop the planner ends, its
blocks are kept for the next Play and the worker parks; leaving Streaming
releases them.

At any time, USB `patternheap` reports
`RAD_HEAP internalFree internalLargest internalMinEverFree livePlanners plannersCreated plannersDestroyed liveWorkers`.
The first three fields are bytes of internal 8-bit RAM: free now, the largest
free block, and the lowest free total since boot. `plannersCreated` and
`plannersDestroyed` count STEP/DIR planners since boot, and `livePlanners` is
their difference. It is 1 while a Play runs or brakes after Stop and returns to
0 when the Play ends. `liveWorkers` counts planning tasks: 1 from the first
STEP/DIR Play until the OSSM leaves Streaming, otherwise 0. Blocks kept for the
next Play count as used RAM, not as live planners.

A Speed change to zero never calculates its first braking frame on demand. The
planner prepares the braking frames while the hardware plays the retained
prefix. The motor guard and a second Stop still revoke immediately. After
Stop, `patternpause` returns
`RAD_PATTERN_PAUSE computed adopted changes maximumComputeUs`. Computed counts
braking frames published after a change to zero. Adopted counts prepared frames
of the running law kept as the lead-in before braking. Changes counts the
positive-to-zero transitions on a running clock during this Play. The maximum
is the longest calculation of one braking frame, including preemption.

## Experimental sensation modifiers

A drawing can contain vibration ranges and pause points. Their locations are fractions of the drawing's original cycle, so starting playback at the first minimum keeps every marker attached to its drawn position.

- A vibration range adds a 6 Hz oscillation. It fades in and out inside the marked interval. Sensation controls its amplitude. Full strength uses up to 1% of the configured stroke or 1 mm, whichever is smaller. Available speed, acceleration, jerk and the width of the range can reduce the physical amplitude further.
- A pause point holds the drawn position for a fraction of its configured duration. The maximum is 60 seconds. For a 30-second pause, 0%, 50% and 100% Sensation request zero, 15 and 30 seconds stationary at the marked position. Braking and resuming take additional time. The controller continues to require remote keepalives during the pause. Stop, loss of authority and safety faults can end playback immediately. While the shaft is parked, changing Sensation adjusts the total hold against the time already spent stationary. Raising it can extend the hold to its authored maximum. Lowering it below the elapsed time releases the hold. Returning Sensation to zero resumes playback. Raising it after the point has been passed, or too late to brake smoothly, applies on the next pass.
- At zero Sensation the drawing plays through. Every drawn pattern uses the normal 50% acceleration baseline at every Sensation setting. A vibration uses only the velocity, acceleration and jerk available within its marked range. If the whole range reaches a limit, the controller checks shorter portions and smoothly reduces vibration where the base drawing consumes the available motion. Gain changes follow a 250 ms smooth ramp. Changing Sensation leaves the underlying path and its Speed timing intact. Travel, speed and backend limits still apply. The reported base period excludes time spent approaching, holding and leaving a pause.
- A vibration range may touch another range. A pause must have its own point, including at the loop seam. A range lies within a single cycle. Place one range on either side of the seam to mark both ends.
- Effects need room between them. Take every distinct boundary around the loop (each range's start and end, each pause point; two touching ranges share one boundary, and the loop's 1000 is its 0). Neighbouring boundaries must be at least `minEffectGap` thousandths of the drawing apart, 10 (1%) on current firmware. Play, Save and their marked variants refuse a closer set with `too_dense`, including a set saved by earlier firmware. Firmware that does not report `minEffectGap` has no spacing rule.

A supporting device reports `modifierVersion: 1`, `maxModifiers: 1000`, `maxPauseMs: 60000` and `minEffectGap: 10` in pattern status. Long stop diagnostics can fill the BLE reply. If those fields are missing, read the same capabilities with `sensor.read` at `pattern.modifiers`. A version-1 device that omits `maxPauseMs` from this capability read supports a maximum of 10,000 ms. On the same control lease, `setting.write` at `motion.sensation` accepts an integer from 0 through 100 while a drawn pattern is playing. On an unmarked drawing the setting has no effect on playback. Physical controls can also set Sensation. A saved slot with markers reports its `modifierCount` in the pattern catalog.

### Transferring markers

Send `pattern.modifiers` with a nonzero random unsigned 32-bit `key`, zero-based record `offset`, and `data`. Encode each record in twelve lowercase hexadecimal characters, four per unsigned field in this order.

| Field | Vibration | Pause |
| --- | --- | --- |
| Start | 0–999 thousandths of the cycle | 0–999 thousandths of the cycle |
| End | Greater than start, up to 1000 | Same as start |
| Hold | 0 | Maximum hold in milliseconds, 1–60000 |

Sort by start. Send at most 32 whole records per request, reducing chunk size as needed for the BLE packet budget. Start at offset zero. The reply's `count` acknowledges the number of records received. A retry of an identical chunk returns the current count. A gap, overlap, invalid field or conflicting retry returns `invalid_value`. If the device cannot allocate another page for a valid packet, it returns `busy` and keeps the previously acknowledged prefix. Retry the same chunk on the same lease.

Commit on the same connection and lease with `pattern.playModified` or `pattern.saveModified`. Supply the usual sample/period and optional save destination, plus `modifierKey` and the exact `modifierCount`. A commit consumes the upload. For a new attempt after a failed commit, start a fresh transfer. Stop and lease release discard uncommitted markers. A live upload alone cannot move the shaft or change a saved slot.

Each of the 1,000 distinct start positions can carry a marker. The device allocates transfer and playback memory as needed, and stores a dense slot in at most 2,000 bytes of modifier data. After the first annotated save, each changed slot stores its waveform, name and markers in one atomic NVS blob (`slot4_0` through `slot4_3`). A full slot occupies 2,304 bytes. Slots containing a pause over 10,000 ms carry the V5 storage header. Shorter pauses and vibration ranges retain the V4 layout. V5 retains the dense range words `0x8001`–`0x83e8` and stores pause lengths 32,768–33,768 as words 60,001–61,001. Other pause lengths use their duration directly. Word zero denotes an empty tick. Word `0x8000` and words above 61,001 are reserved. Sparse slots keep the three original unsigned 16-bit fields. On an empty device the first blob also records the initial selection. Later explicit selections write one four-byte `selected4` value. Earlier library snapshots and untouched slots remain available. Downgrading exposes the older snapshot. If the shared NVS partition lacks room for an atomic change, the device reports a save failure. A malformed slot remains unavailable until an explicitly named save replaces that slot. Other readable slots remain available by number. An invalid selection requires a deliberate selection before wired recall. Existing drawings and saves on earlier firmware continue using the original commands. After upgrading, both Dashboard slot playback and the wired controller replay the saved markers.

With the shaft stopped, USB `patternfeel <sequence>` reads the sensation associated with an accepted frame on the same sequence as `patterntime`. Zero requests the newest record. The fields following `RAD_PATTERN_FEEL` are sequence, uptime in milliseconds, requested strength in thousandths of a percent, current gain in millionths, target gain in millionths, carrier phase in billionths of a cycle, and accepted frame index since Play. The record captures changes in commanded timing or effect strength. Both readouts survive Stop.

After Stop, USB `patternwork` returns the last playback’s accepted frame count, queue retry count, longest single-frame planning time, longest driver submission time, and longest wait for the motion mutex during a heartbeat renewal. The three elapsed-time maxima are in microseconds and include task preemption. The next accepted Play resets the counters.

After Stop, USB `patterncost` reports the number of planned frames, plans whose target changes by at least one native step, total planning time in microseconds, plans over 2 ms, backend submission attempts, total submission time in microseconds, attempts over 2 ms, and the timing sequence of the initial software-to-raw handoff (zero if absent). Times include task preemption. A full queue retries a prepared frame. A change to its applicable motion settings causes a fresh plan. Initial stationary STEP/DIR frames, including the start of the approach, run on the 2 ms software clock until the first changed target. An unexpected underrun once the raw queue owns movement still stops playback.

Ordinary positive STEP/DIR playback can combine two consecutive 2 ms intervals at one unchanged target into a single 4 ms hardware wait. The device preserves both source frames, DIR and the exact time of the following STEP. Immediately after a single step, it can also submit up to two known stationary successors under the same motor lock, with a fresh permission check and the original STEP time and direction. Both paths use the existing 16 ms queue limit. A stopped raw queue still ends playback with `pulse_underrun`.

After Stop, USB `patternretry` reports the previous accepted hardware reserve in microseconds, the interval from that append to the latest one in microseconds, the last non-full driver retry code, its offset after the latest accepted append in microseconds, and the number of additional stationary source frames committed in grouped submissions during this Play. A zero retry code means no numeric driver retry was recorded in the last interval. `patterngap` continues to report the corresponding final reserve and time to Stop. A hardware reserve of zero can still include the currently executing command. Neither measurement records a physical pin edge.
