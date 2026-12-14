# OSSM V2.3 RS-485 HAT motion and feedback

The firmware discovers a live 57AIM30 feedback path at startup, then reads motor
position, current, supply voltage and alarm through UART2. A detected HAT that
owns its bus selects absolute RS485 position commands for homing, Simple
Penetration, Streaming and StrokeEngine. Boards without a detected/remembered HAT
retain STEP/DIR, and so does a HAT that shares its bus with another master (see
[Shared PC safety bus](#shared-pc-safety-bus)) or whose drive is in STEP/DIR
control (see [STEP/DIR drive on an owned bus](#stepdir-drive-on-an-owned-bus)).
Discovery is read-only; serial motion requires an explicitly armed session and a
proven independent GPIO or UART timer stop. A HAT that selected serial motion never silently falls back to pulses.

This serial motion backend applies to classic ESP32 V2 boards. The ESP32-S3
OSSM ALT build retains its existing read-only HAT telemetry and STEP/DIR motion;
the classic ESP32 emergency UART/timer peripheral code does not run on the ALT.
The shared `motor::` API, smaller motion task stacks, start retries and negative
native Streaming coordinates are preserved from the newer firmware.

The supported serial admission state is already-configured Modbus mode1 with
output bit0 off, exclusive 115200-baud ownership and fresh feedback. Firmware
refuses arbitrary mode0-to-mode1 transitions because a stale serial target could
become active. It does not write gearing, EEPROM, baud or the absolute encoder.
No firmware command in this feature removes physical motor power.

The pinout, AIM register scaling and leading-zero reply workaround come from
[Alex Warner's HAT work](https://github.com/KinkyMakers/OSSM-Hardware/tree/faa79768fccbdbec5b236f6c96457b45fcaca74c/Hardware/Servo%20Tools/Gold%20Motor/RS485-Hat-Test).
`lib/AimFrame` preserves his framing source and its provenance/license. The
standalone motion test and historical hardware trees are not imported.

## Wiring and detection

| V2.3 J9 signal | ESP32 GPIO | HAT function |
| --- | --- | --- |
| IO2 | 2 | DE/~RE, LOW receives |
| IO15 | 15 | Unused; remains available as expansion 2 |
| IO22 | 22 | UART TX |
| IO33 | 33 | UART RX |

On the standard board GPIO2 and GPIO15 are ESP32 strapping pins, read at
reset: a circuit on the expansion header must not hold them at a level while
the board resets.

The HAT also needs 3V3 and ground. Its motor connector requires the isolated
RS-485 interface's 5V supply, A, B and ground, plus the motor's separate supply;
see Alex's wiring reference. A powered ESP32 alone does not prove motor power.

There is no dedicated HAT presence pin. `ossmHatDetected()` becomes true only
after a CRC-valid request/reply supplies the complete alarm/current/voltage/
position register block from motor address 1. It remains true after an outage;
`readOssmHatTelemetry()` separately rejects samples older than 250 ms. An absent,
unpowered, incorrectly wired or differently addressed motor cannot be detected.

`getOssmHatPresence()` reports this as installed `yes`, `no` (discovery
finished without an answer), `checking` or `off` (`hat off`), with the bus mode
of a detected HAT. The USB console prints it as one readable `OSSM HAT:` line
when it is first known and again if a HAT answers later; the `hat` record and
the BLE `motor.hat` reading carry it as `installed` and `busMode` (see
`docs/serial-identity.md` in the repository root).

Discovery listens at 115200, 19200, 9600 and 38400 baud before attempting any
read-only FC03 probe. Successful operation locks the baud. Reconnection searches
again without changing motor baud or identity. The main state machine waits up
to ten seconds for initial discovery before selecting its sensor backend.

At start-up the search is quick when the bus is silent
(`lib/OSSMLogic/src/hat_discovery_logic.h`): 100 ms of listening at each baud
rate, then the probes with 20 ms between them. A HAT at 19200 baud is found
0.6 s after the search starts (4.9 s before 2026-12-11), and a board that has
never had a HAT is done after one round of probes, in about 0.9 s (7.2 s
before). One byte heard while listening puts the whole search back on the
earlier timing (0.7 s of listening per baud rate and a second of silence before
each probe), so a bus with another master is approached as carefully as before.
A board that has had a HAT (`requireHat` in the motor guard's store) and gets
no answer keeps probing for 7.2 s, because a servo powered up together with the
board may not answer the first probes. Searches after a lost link use the
earlier timing.

GPIO2/22/33 stay reserved during discovery and reconnection, even when no HAT
answers. Both BLE GPIO interfaces reject writes to these pins, and ADC surface
reads skip them because `analogRead()` can change UART pin modes. The alternate
`AJ_DEVELOPMENT_HARDWARE` display uses GPIO22; HAT initialization is disabled for
that conflicting pinout.

## Turning the HAT off

The serial command `hat off` (see `docs/serial-identity.md` in the repository
root) makes the next boot run as a board without a HAT, as an
`OSSM_HAT_DISABLED` build does: no reader task or discovery, DE held LOW so
nothing is sent on the bus, and homing on the board's analog current sensor.
GPIO2/22/33 stay reserved. The HAT requirement remembered from earlier boots is
not applied while the HAT is off, and it is kept for when `hat auto` turns
detection back on. Builds with `OSSM_HAT_REQUIRE_SAFETY` still require the HAT,
so they refuse to home with it off. The ALT board skips its HAT probe the same
way.

## Shared PC safety bus

Modbus RTU does not arbitrate between masters. A HAT that observes another
master, such as the Test Rig's independent PC guard, stays receive-only until
reboot. It correlates that master's FC03 requests and replies, and it can send
neither a serial target nor a serial stop. The firmware therefore keeps motion on
STEP/DIR, as on a board without a HAT, with the other master as the independent
monitor (`lib/OSSMLogic/src/shared_bus_logic.h`):

- The onboard serial guard and its per-boot stop qualification are not required.
  Homing uses the current and position decoded from the other master's reads.
- ENA is lowered only while those reads supply fresh telemetry and a fresh
  register 0 showing STEP/DIR control (`0x00 = 0`). The other master must read
  register 0 with count 26 at least once a second alongside its telemetry polls;
  a telemetry-only `0x0E` block omits the control mode. A position-only stream
  cannot make current and voltage appear fresh.
- If the reads stop, or the drive leaves STEP/DIR control, while ENA is low, the
  guard latches `TelemetryStale` or `StopPathUnverified`, stops pulses and raises
  ENA. A drive in serial control stores pulses and runs them on handback.
- A latched fault still blocks motion until `target.guardReset`; that reviewed
  reset accepts the same stopped STEP/DIR evidence.
- A board whose HAT selected the serial backend before another master appeared
  never returns to pulses.

### STEP/DIR drive on an owned bus

Polled discovery reads registers 0 through 25, so the reply that detects the HAT
also carries register 0. If this board is the only master and the drive reports
STEP/DIR control (`0x00 = 0`), the board latches that classification until reboot.
Motion stays on STEP/DIR with this board's own polling as the monitor, under the
same interlock as a shared bus: ENA is lowered only while its reads supply fresh
telemetry and a fresh register 0 showing STEP/DIR control. Homing uses the HAT's
current and encoder, and the serial guard and its per-boot qualification are
not required. A drive reporting serial control (`0x00 = 1`) selects the serial
backend as before.

A drive in STEP/DIR control answers the register1=0 output-off with register 1
unchanged, so that write can never verify. In this mode the stop is not sent:
ENA is the stop for STEP/DIR motion. In any mode, an FC06 reply in this board's
own reply window is matched on address, function and register, not value, so a
write the drive declined is never mistaken for another master's request.

`motor.driveSafety` reports `stopMethod: external-guard` and the USB `hat` record
reports `externalGuard: true` in this arrangement. The PR hardware workflow
flashes the ordinary staging image, which the Test Rig guard's polling keeps
receive-only. `RAD_HIL_HAT_LISTEN_ONLY=1` builds a diagnostic image that is
receive-only from its first instruction.

Normal staging and production builds poll the full telemetry block at `0x0E`,
count 10, plus control/telemetry at register 0, count 26, once a second, with
a nominal 20 ms interval subject to transaction time. They listen first, require
a quiet bus before probing, and latch receive-only mode after observing another
master. Listen-first discovery is not an arbitration guarantee: use the explicit
listen-only build when sharing any bus with another master.

A reply that does not arrive is asked for again after the time the request and
its whole reply take at the bus's baud rate plus 15 ms (`pollReplyWaitMs`: 32 ms
for the ten-register read and 48 ms for the 26-register read at 19200 baud),
not after the 100 ms that other exchanges wait. One lost reply then leaves
readings 55 to 75 ms apart, inside the 100 ms homing accepts. With the old
100 ms wait a single lost reply during a homing move failed the homing with
"OSSM HAT feedback lost". On a 19 V machine replies are lost now and then,
often in the first seconds after boot, and where they land depends on the
build: released 1.0.76 lost one before homing began in 2 of 16 boots; a build
whose boot timing differed lost one during the homing move in 6 of 17. With the
shorter wait that same build homed in 15 of 15 boots (2026-12-08).

The reader takes bytes from the UART driver one hardware FIFO (128 bytes) per
call, and at most 512 bytes (its receive ring) per pass before it publishes
(`lib/OSSMLogic/src/uart_drain.h`). Do not go back to one byte per call. When
the ring is full, the ESP-IDF driver can wait one RTOS tick in every read call.
One byte per call then drains about one byte per millisecond, against about 3.4
from the Test Rig guard's polling, so the pass never ends. On the rig that held
the guard's snapshot stale for 0.9 to 5.3 s shortly after MQTT started, and the
guard refused motion on 4 of 20 cold boots.

Once serial position preparation is requested, every existing telemetry poll
includes register0/count26, through cancellation and final quiet. This supplies
fresh control-mode evidence during the GPIO stop test without adding a second
polling transaction or a second UART owner.

The explicit `hat-validation-16mb` profile uses the ESP32 guard as the primary safety
monitor instead: pause the PC RTU master before using it. That image requires a
working HAT and boots into a stopped inspection menu. It cannot fall back to ADC
homing, and it does not auto-home after flashing. Existing installed PC-based HIL
gates remain separate; a manual onboard-guard run must not be relabeled as a
passing PC-guard run.

Serial motion requires exclusive UART ownership; the HAT cannot send targets
while the PC is acting as an RTU master.

On a classic ESP32, the read-only USB command `driveconfig` returns
`RAD_DRIVE_CONFIG <observation uptime in ms> <57-byte reply in hex>` or
`RAD_DRIVE_CONFIG unavailable`. The reply comes from the most recent fresh,
correlated FC03 read of registers 0 through 25 and includes the address,
function, byte count and original CRC. This command adds no traffic to RS485.
Use the register table in the YZ-AIM manual to interpret the words. Register
`0x03` selects the drive's internal acceleration curve below 60000. The
electronic gear ratio is in `0x0A/0x0B` and the input function in `0x19`.

## Serial position commands and commissioning

`MotionAxis` adapts the existing motion modes to the HAT or FastAccelStepper.
Logical coordinates remain pulse-equivalent steps. The serial adapter anchors
them to fresh absolute encoder counts, converts direction/frame changes locally,
and never re-zeros the motor. A bounded local acceleration planner submits at
most one waypoint per20ms, requires the preceding request's correlated ACK before
advancing, and stops advancing beyond a1mm following envelope. The immediate
FC7B position word need not equal the requested target. Arrival requires fresh,
quiet FC03 encoder samples; an ACK alone is never physical arrival.

The vendor absolute command is FC0x7B (MSB-first request, low-word-first reply).
FC0x10 at register0x0C is incremental and is not used for moves. RAM speed/ramp
limits are written and read back only while serial output is disabled. The initial
normal cap is37RPM (24.67mm/s with the stock40mm/revolution pulley), with a
1500RPM/s motor ramp cap; the local trajectory may request less. Ordinary targets
must use the same verified limits. Enable is a separate final guarded write.
Stop cancels pending work, asserts GPIO26 HIGH as a best effort, writes only register1=0 and
verifies mode1/output0 plus physical stationarity. It never changes control mode.

GPIO26 drives the PCB's ENA transistor; it is not a motor-power switch. Its ability
to stop a serial move must be characterized on the actual connected harness.
The tested harness did not establish this GPIO stop authority in serial mode.
Each boot starts with normal serial motion blocked until a separate stop path
is qualified. The explicit BLE
`target.guardProbe` commissioning request requires a lease and both
`reviewed:true` and `positiveCorridorClear:true`. The operator must verify an
unoccupied positive encoder direction before requesting it. It is one-shot per
boot and is never automatically run at startup.

The independent safety task supervises this single target of at most+0.5mm at
1RPM/15RPM/s, bounded to0.25A,2mm/s, a0.75mm envelope and3seconds. After measured
positive progress, it asserts ENA HIGH while at least0.25mm remains to the target.
It then requires six unique quiet samples over100ms, after100ms braking, with
no intervening UART control write and ENA continuously HIGH. UART output-off is
mandatory within250ms of the GPIO cut, followed by a fresh readback and separate
physical quiet proof. Any failure blocks ordinary serial operation and latches
the warning; there is no reverse, retry or automatic homing. Success grants only
a volatile proof tied to the current telemetry continuity. Fault, mode change,
bus contention, lost feedback or reboot revokes it. A normal home remains a
separate explicit action with exactly two allowed contacts.

### UART timer stop qualification

The alternate stop uses an unused UART1 and raw level3 IRAM interrupts on core1.
It isolates both TX22 and DE2 from the ordinary UART2 owner, waits for a quiet
RTU bus, and sends only the fixed register1=0 frame. Actual shift-register idle
ends DE assertion. The stop obligation begins before output enable and survives
software disarm until fresh output-off and physical quiet are verified.
Guard silence beyond34ms, coherent telemetry silence beyond80ms, a pending
off request beyond50ms, or a fault can trigger the alternate path. No task lock,
normal UART driver or flash code is required to transmit that frame.

Before any enable, reviewed `target.guardTimerPreflight` requests with explicit
`cacheOff:false` and then `cacheOff:true` must each pass. They never enable the
drive. The second uses the pinned SDK's shared flash-operation lock and real
cache-disabled interval; it performs no erase or write. Both require an actual
interrupt transmission, echo, coherent output-off readback and500ms of measured
quiet at an observed rate of at least45Hz. GPIO DE LOW/TX HIGH fencing remains
through full UART2 teardown and reset. Every queued target and old reply loses
authority before clean transport restoration with a new telemetry continuity.

The separate one-shot `target.guardTimerProbe` then requires `reviewed:true` and
`positiveCorridorClear:true`. It uses one+0.5mm target at1RPM/15RPM/s, a0.25A
limit, a0.75mm envelope and3second deadline. It requires measured positive
progress, a real timer-originated stop while at least0.25mm remains, and fresh
physical quiet before and after restoration. Powered samples are limited to
2mm/s. Only after the first coherent output-off sample may passive settling use
the separate30mm/s ceiling. All nonzero alarms block these non-homing tests,
including the battery warning otherwise permitted by the homing policy.

Success grants a volatile UART timer proof bound to the restored emergency epoch
and new telemetry continuity. It does not change `gpioStopVerified`. A fault or
reboot revokes authority. Genuine fault takeovers never automatically restore
UART2; only a successful reviewed qualification can do so. Homing and normal
motion remain separate requests after qualification.

This mechanism assumes bounded level3 interrupt masking and a functioning CPU,
APB clock, UART, bus and motor controller. It cannot cover a permanently masked
interrupt, failed processor or broken physical bus. A transmitted stop without
fresh readback and physical quiet is never reported as a verified stop.

## Independent onboard motor guard

A high-priority FreeRTOS task runs every 5 ms, independently of the UART reader and
motion tasks. It accepts only coherent physical encoder/current/voltage/alarm
samples. Before arming, it requires at least 30 Hz observed over 500 ms, samples no
older than 100 ms, healthy 18..36 V supply/alarm data, GPIO26 HIGH readback, and at
least 100 ms of measured stationary position with current below0.5A. HAT motion
requires mode1 and a per-boot GPIO or UART timer stop proof, followed by a disabled,
verified hold before enabling serial output. Register readback and actual GPIO
stop authority are distinct checks.

Every firmware output-enable path, including StrokeEngine, goes through the
guard. Fault/disarm and output enabling share a lock. A separate hardware timer
asserts ENA HIGH and invokes the qualified UART fallback if the safety task
misses its34ms deadline. Serial disable is credited only to a proven GPIO path
or actual fresh register1=0 readback; GPIO HIGH alone is insufficient. The sole
ordinary UART owner also requests and verifies mode1/output bit0=0 when it owns
the bus; it refuses to compete with another master.

The initial conservative policy bounds current to 2.2 A (not a motor rating), loaded contact to 200 ms, and actual homing speed
to 30 mm/s. Only two explicitly sequenced homing contacts are allowed. Homing and
retreat use 25 mm/s. After the two contacts it learns physical encoder boundaries;
normal operation enforces 6 mm margins plus conservative velocity projection over
the telemetry/stop allowance. Unexpected stationary load trips within 50 ms.
High-speed stopping dynamics require separate physical validation; this policy
can conservatively reject fast travel before a nominal trajectory reaches an end.

The homing speed limit uses an encoder window spanning at least 60 ms and three
distinct samples. Individual UART completion intervals vary with reply length
and scheduler timing; they must not turn a steady 25 mm/s traverse into a false
overspeed. Instantaneous estimates remain conservative inputs to bounds and
stopped/contact checks. `motor.guardFault` and USB fault logs freeze the last
accepted sample, interval and both speed estimates at a live fault. A fault
restored from NVS can lack that in-memory sample detail.

On the classic board, a stale shared-bus trip also freezes the UART reader's
progress. The stopped fault reporter prints `RAD_GUARD_RX`. Its uptime fields
`tripAt`, `pollAt`, `byteAt` and `publishAt` give the monitor's fault time,
the reader's last loop entry, its latest software byte read and its most
recent snapshot publication, in milliseconds. `bytesSinceSample` and
`crcSinceSample` count decoded bytes and CRC rejections since the most recent
accepted telemetry frame. The counters are sampled during draining and at
publication. Physical byte arrival and UART hardware overruns require
separate measurements.

Each commanded homing approach and retreat also starts an encoder-progress
watchdog. Under-threshold current cannot hide a stalled axis: absent directional
progress of 0.25 mm trips within 100 ms. Only one contact-qualified retreat marker
can grant a new 100 ms grace period, with an absolute 200 ms no-progress cap.
Loaded contact retains its separate 200 ms limit. Oscillation cannot renew the
progress clock; stopped-reference capture starts before this motion clock.
The HAT's second pass starts directly from the first retreated zero, so the
whole uncalibrated traverse is watched. The final parking move uses the normal
guard with both measured boundaries. Concurrent cached telemetry snapshots are
ordered by sequence; an older snapshot cannot rewind or refresh the guard.

Faults persist in NVS, including an interrupted armed run. A remembered HAT makes
later boot failures fail closed rather than selecting ADC homing. Faults show on
the display/LED, USB and BLE. A reviewed reset requires fresh stopped-motor proof
and never arms automatically. `target.guardPrepare` prepares the serial hold and
RAM limits while outputs stay disabled; it is distinct from clearing a fault
or enabling motion. None of these operations claims physical power removal.

## Runtime helpers and units

- `getMotorPositionMm()` uses fresh measured feedback after homing establishes
  encoder polarity and a stopped home reference. Otherwise it returns the
  existing command-counter estimate; `motorPositionUsesRs485()` exposes the
  choice. The serial motion adapter also uses measured position for completion;
  its requested/acknowledged targets remain separate from physical position.
- `readMotorCurrentAmps(float&)` and `readMotorVoltageVolts(float&)` return false
  when fresh physical measurements are unavailable. They never invent a voltage
  from an ADC current input or relabel ADC values as amps.
- AIM position is 32768 encoder counts per revolution, independent of the
  configured 800 STEP/DIR pulses per revolution. Conversion uses the configured
  pulley travel, learns direction from a homing traverse, and preserves Native
  and StrokeEngine coordinate frames without changing the motor's absolute
  encoder. An outage invalidates the reference even if it occurred between
  telemetry consumers' reads; another home is needed to restore measured
  position, and the machine asks for one before the next mode (see "A servo
  that lost its reference" below).
- `getMotorPositionMm()` is in millimetres in the shared counter's current frame
  (`services/stepper.h`). Native reads 0 at the homed rest position and counts
  extension negative; StrokeEngine reads extension minus the 6 mm keepout. The
  frame is set at mode entry and by homing and is kept in the menu, so the
  value's sign and origin follow the last mode used.
- The RAD BLE Motion sample, the payload of a `motion.position` sensor stream,
  reports `positionMm` in that frame with two values that do not depend on it.
  `extensionMm` is the distance from the homed rest position: 0 at home and
  positive toward the far end of travel in every mode
  (`position_telemetry_logic::extensionMm`). `travelMm` is the travel measured
  by homing, `calibration.measuredStrokeSteps` at 20 steps per mm; it is 0 until
  a home has measured it. `100 * extensionMm / travelMm` is the position as a
  percentage of travel. `extensionMm` has the same source as `positionMm`,
  named by `positionSource`.

Homing selects RS-485 current when the HAT is detected. Its separate
`Config::Hat::sensorlessCurrentLimitAmps` is initially 1.5 A; the legacy threshold
is six ADC percentage points and is not interchangeable. Contact requires three
distinct loaded samples over at least 30 ms with less than 0.25 mm encoder travel.
At the backed-off zero, homing waits for at least three fresh encoder readings
spanning 60 ms with less than half a native step of shaft movement before
recording the physical origin. Stroke and Depth use this origin. A failed
final zero reference requires a new home.

Homing requires samples no older than 100 ms, supply at least 18 V, and no fatal
alarm (AIM battery warning `0x10` is permitted). Lost feedback stops pulses and
disables output, including during retreat and final reposition. The independent
guard still enforces the two deliberate contacts and their current/duration limits.

### A servo left pressing on a stop

The servo keeps its STEP target when the processor restarts, and it goes on
holding that target with the enable pin off. A pattern that ended with the
carriage against a stop therefore leaves the servo pressing: on Test Rig
Thailand on 2026-12-10 the reading at rest rose from 1.3 A to 2.5 A and the
motor went from 35 to 66 C in nine minutes. Up to 1.0.78 a homing run could not
start from there. On STEP/DIR a pass takes the first reading over
`Config::Hat::homingCurrentAmps` for the end stop, so both passes "found" a stop
at once, no traverse taught the encoder's direction, and the run failed with
"OSSM HAT position reference failed. Re-home before use." A reset repeated it;
only a motor power cycle cleared it.

A pass on STEP/DIR with an OSSM HAT now frees the carriage first
(`unloadRestingPress` in `src/ossm/homing/homing.cpp`, decisions in
`homing_logic::RestUnload`):

- With the outputs enabled and the motor at rest, a reading above 0.3 A means
  the servo is pushing on something or carrying a load (a free carriage reads
  0.004 A). A carriage that reads free starts its pass at once; nothing below
  happens.
- For a loaded one it reads the drive's following error (registers 0x0C and
  0x0D, low word first, in encoder counts: the target's place minus the
  carriage's). At rest that is 0.01 mm; with the processor reset at the moment
  a pass touched the rear stop it was 0.81 mm. The HAT reader makes its next
  read the full one when asked (`requestOssmHatDriveConfigRead`), so this does
  not wait for the once-a-second read. A receive-only HAT waits for the bus
  master's full read.
- Above 0.2 mm the servo's target is somewhere the carriage cannot get to. One
  move takes the target back by the error and 1 mm more, so that a stop the
  carriage had squeezed lets go of it. Native pulses count the encoder up on
  the machines measured; if the error grows by what was meant to cancel it,
  the machine counts the other way round and the next correction goes the
  right way. At most three corrections, and the target never further than
  45 mm from where it stood.
- With the target back, while the reading is still above 0.3 A it steps
  0.5 mm further away, reading again 150 ms after each step, 5 mm at most.
- If the error cannot be brought down, or the reading stays at or over the
  homing threshold, the run fails with "Motor is pressing on something and
  could not be freed. Turn the motor power off and on." A load that reads over
  0.3 A with the target where the carriage is (a heavy load, a vertical
  machine) is not a press: the pass starts from where the carriage stood.
- The pass's start reading for the encoder's direction is taken after this, and
  the contact thresholds are unchanged. A drive in serial position control
  (this board as master with register 0 = 1), a build in which the onboard
  guard is required (it accepts one approach and one retreat per pass) and a
  board without a HAT home as before.

Don't go by the current to find the way out. The first version (OSSM#98)
stepped away from the side the drive's output said it pushed and turned round
when the reading rose, and failed its first run on a machine (Test Rig
Thailand, 2026-12-11). A 57AIM30 that has pressed for a few seconds halves its
own output: register 0x18 fell from 560 to 280 over about three seconds with
nothing written, and a 3.99 A press read 0.86 A. The homing pass writes the
cap back before it looks (`forceLimit::releaseDriveCap`), and the drive also
puts it back by itself when the carriage moves, so the reading rose between
the first look and the first step. That was taken for "wrong way": the steps
went 20 mm into the stop (at full output the reading is the same however deep
the target lies), came back, and the pass was let through on the halved
0.84 A, which is under the homing threshold. Both passes then met a stop at
once and the run ended on the error page.

### A servo that lost its reference

The servo's encoder counter starts again when the servo's own power is cycled,
and the servo forgets its STEP target with it. If the processor stays up
meanwhile (on USB, for instance), its step count and the measured home both
describe a carriage that may have been moved since. Up to 1.0.78 only
`positionSource` showed it (`rs485` became `stepper`): the machine still
reported `homed: true`, and the next pattern ran in a frame that was off by
however far the rod had moved. On Test Rig Thailand on 2026-12-10 retractions
(which have no force limit, by design) met the machine's own rear stop at
100 mm/s with 4.2 A nine times.

The firmware cannot ask the servo whether it restarted. What it has is the
telemetry continuity: a number that changes whenever no valid reading arrived
for more than 250 ms (`ossmHatFreshnessMs`), which is about ten polls in a row
when this board is the master. One lost reply is asked for again within 40 ms
and changes nothing. The rule (`home_reference_logic.h`,
`src/services/motorFeedback.cpp`):

- The measured home stands while the servo's readings are fresh and of the
  continuity the home was taken in. The first reading that is stale or of
  another continuity ends it, and the loss is remembered until the next homing
  run begins (`motorHomeReferenceLost()`). Readings that resume do not bring it
  back.
- A homed machine whose measured home is lost gives up its home
  (`homing::dropHomeIfReferenceLost`): in the menu within a quarter of a
  second, so `homed` over Bluetooth and in the `OSSM_HEALTH` heartbeat turns
  false, and in any case where a mode is about to start (the `isNotHomed`
  guard). The mode request then homes first and ends in the menu, like any
  request on a machine that is not homed. Nothing moves until a mode is asked
  for.
- A pattern that is running is not stopped by this. A gap that long in the
  middle of a pattern may be a servo that restarted or a reader task that was
  held up, and the firmware cannot tell them apart; cutting every pattern off
  for the second would be wrong, and the motion gate already ends a pattern
  when the servo's controls have not been read for 2 s. The loss stays
  recorded, so the home goes as soon as the machine is back in its menu, and
  the next mode homes first.
- A machine without an OSSM HAT, or one started with `hat off`, never has a
  measured home and is not affected. Nor is the ALT board, which follows the
  command counter.

A gap of that length without a servo restart costs one homing run before the
next mode. It also puts back the measured position that the Force Limit in the
motor needs (`inMotor`), which until now stayed away until the user homed again.

**The amp threshold, stop dynamics and physical homing behavior require validation
on the actual fixture before merge.** Native tests establish parsing and math,
not safe physical contact. A previously detected/required HAT losing feedback
latches the motion interlock rather than resuming from a position estimate.

Each homing request owns a generation ticket captured before task creation or
blocking preparation. Stop/disarm cancels that ticket and asserts disabled output
before flushing queued homing commands. Delayed work must still own its ticket
when arming, enabling, submitting a move, publishing a reference or completing a
pass. The second pass inherits the same ticket. A completed home returns to the
menu; selecting an operating mode requires a new user action. This cancellation
contract covers homing. Normal-mode task creation captures the control revision;
stale startup/fault events cannot adopt a newer Home request's revision.

## Inspecting the running ESP32

The existing USB input reader accepts the read-only `hat` command on every track.
Its `RAD_HAT` JSON record reports detection, freshness, passive mode, baud, sample
age, position source and fresh measurements. It does not reset or move the motor.

### Shaft feedback timing

When the guard's telemetry snapshot is more than 100 ms old, the firmware opens a
stall record. The 100 ms is a reporting threshold only. The guard's freshness and
stop limits do not change. All times use the controller's `millis()` clock.

The record lists how long ago each stage of the feedback path last happened:

1. the HAT reader task ran (`loop`)
2. it took bytes from the UART driver (`uart`)
3. it decoded the other master's request or sent its own (`request`)
4. it accepted a CRC-valid reply (`frame`)
5. it published the sample to the guard (`publish`)

It also records the longest reader-loop gap during the stall and the reader's
last reported position in its loop. From the guard task on the other core it
samples what the reader's core is running: the reader, the idle task, or another
task, which is named. It also records the most bytes the reader drained in one
pass. The most upstream stage that stopped is reported as the `finding`:

- `reader-preempted`, `reader-blocked` or `reader-busy`: the reader stopped,
  while its core ran another task, sat idle, or kept running the reader.
- `no-uart-bytes`: the reader ran but the UART driver delivered nothing.
- `no-requests` or `no-replies`: bytes arrived, but no request decoded, or no
  reply was accepted.
- `not-published`: replies were accepted, but the guard's snapshot did not change.
- `guard-only`: every reader stage was fresh.

The firmware writes one `RAD_FEEDBACK {json}` line on USB serial for each stall
when it ends, at most one a second. When the guard faults (a refusal), it writes
the stall that was open at that moment, then again when that stall ends. Only the
first refusal of a boot is kept. The read-only `feedback` command prints the
latest stall and the refusal. Each line also gives the longest gap since boot for
every stage, with the time it ended (`longest`). The `last` object gives the last
time homing finished, MQTT started and connected, a pairing-status round started,
and a BLE central connected. The pull-request harness drops these lines from its
redacted log, so read them from a raw serial capture.

RAD BLE exposes read-only `motor.guard`, `motor.guardControl`, `motor.hat`, `motor.currentAmps` (A) and
`motor.voltageVolts` (V) resources. The Analog surface also includes explicitly
named amp/volt fields, and Motion reports `positionSource`. Existing
`analog.motorCurrent` and `analog.motorCurrentFiltered` retain their ADC units.
Absent/stale amp or volt reads return `unavailable`; detailed HAT diagnostics omit
stale measurements. The MQTT state schema is unchanged and uses the position
helper for its existing numeric position field.

`motor.drive` reports the selected backend and trajectory state;
`motor.serial` separates queued/acknowledged targets and raw vendor reply words;
`motor.serialTx` counts actual accepted UART control writes;
`motor.driveSafety` distinguishes GPIO and UART timer proofs and verified limits;
`motor.serialProbe` reports the GPIO commissioning result. The separate
`motor.serialTimerProbe` and `motor.serialEmergency` use3 and5 read-only pages,
respectively, selected by integer `page`. Match their procedure identities and
bracket terminal evidence with unchanged summary pages. Raw microsecond timer
values have their own clock domain; `nowUs`/`capturedAtMs` provide a paired capture.
None of these
read-only resources arms or resets anything.

## Verification

Run native suites `test_ossm_hat`, `test_motor_feedback`, `test_motor_guard`,
`test_homing_logic`, `test_homing_session`, `test_home_reference`, `test_ossm_hat_position`,
`test_serial_axis`, `test_serial_interlock_probe`, `test_hat_emergency`,
`test_serial_timer_probe`, `test_serial_stop_diagnostics` and `test_state_json`.
They cover independent fixed protocol vectors, leading zeroes,
CRC errors, incomplete and mismatched replies, other masters, noise recovery,
freshness/continuity, encoder rollover, polarity, frame conversion and contact
qualification. Build both staging and production hardware variants through the
normal PR workflow. Required Test Rig evidence must identify the exact enrolled
board, show the PC guard remaining healthy, and compare the ESP32's `hat`/BLE readings
with independently observed position/current/voltage/alarm while recording the motor and
remote. Record absence/disconnect behavior separately; do not claim a passing
motion demonstration if any safety preflight is unavailable.

An explicitly authorized manual run using the onboard-guard inspection profile
with the PC master paused is supplemental evidence. Label its firmware commit,
guard mode, actual result and recording timebase separately; it cannot satisfy
the required Test Rig checks. A failed or incomplete home is not a normal-operation
demonstration. Keep a fault latched and halt further motion when contact or stop
behavior needs review.

## Force Limit and Warm Up Mode

A machine whose HAT answers can limit how hard it pushes. The setting is a
percentage, `settings.force`:

- **0 %** allows what a stroke needs with nothing on the carriage, at the
  speed the pattern is running, and no more. A free stroke completes at every
  speed; anything in its way is pushed with the least the motor can run on.
- **100 %** is off: the motor's full output.
- **In between** the allowance grows exponentially with the setting
  (`force_limit::shareOfPercent`): the setting is the share of the range
  between those two ends given below. The low end, where a warm-up is set,
  moves in small steps; the strong end is still reachable.

| Setting | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 70 | 80 | 90 | 100 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Share of the range | 0 % | 1.8 % | 4.3 % | 7.6 % | 12 % | 18 % | 26 % | 38 % | 52 % | 73 % | 100 % |

A board without a HAT, or with `hat off`, ignores the setting and does not
offer Warm Up Mode. Warm Up Mode is Stroke Engine started with the setting at
30 % and the encoder on it.

Until 2026-12-10 the setting was squared and mapped onto a fixed range that
did not know the speed. A fast stroke needs output and draws power with
nothing in its way, so a low setting could not complete a stroke at speed
(the tables under "What a free stroke needs" show where), and the squared
curve started from a floor that was already firm, so the step from 0 to 10
was felt as a jump.

What the HAT's current reading is matters. Measured on the Test Rig (57AIM30,
23 V, 2026-12-02) it is the drive's supply current, so it follows electrical
power, not force:

| Condition | Reading |
| --- | --- |
| At rest | 0.004 A |
| Bare carriage accelerating at 12 m/s2 near zero speed | 0.004 to 0.02 A |
| Bare carriage at 550 mm/s | 0.13 A |
| Bare carriage at 850 mm/s | 0.5 A |
| Stalled against a hard stop | 2.8 A within 0.2 s |

A push shows up as mechanical power (push x speed) plus winding heat, which
grows with the square of the push. The push itself has not been measured with
a force gauge; the percentage is not newtons.

### What a free stroke needs

The no-load baseline, Test Rig Thailand (57AIM30, 19.2 V supply, nothing on
the carriage, 2026-12-10): Stroke Engine's Simple Stroke over 98 mm at every
speed setting from 1 to 100 %, Force Limit off, the highest supply power of
each stroke averaged over the 7 to 17 strokes run at that speed.

| Speed setting | Rod speed reached | Peak supply power per stroke | Peak supply current |
| --- | --- | --- | --- |
| 10 % | 103 mm/s | 0.1 W | 0.00 A |
| 20 % | 201 mm/s | 0.5 W | 0.02 A |
| 30 % | 300 mm/s | 1.3 W | 0.07 A |
| 40 % | 398 mm/s | 2.5 W | 0.13 A |
| 50 % | 498 mm/s | 4.0 W | 0.22 A |
| 60 % | 594 mm/s | 5.7 W | 0.31 A |
| 70 % | 691 mm/s | 7.6 W | 0.42 A |
| 80 % | 768 mm/s | 10.1 W | 0.64 A |
| 90 % | 812 mm/s | 12.4 W | 0.69 A |
| 100 % | 814 mm/s | 13.4 W | 0.81 A |

About 16 W x (m/s)^2. The motor runs out of supply voltage at 814 mm/s, which
an 85 % setting reaches, and the supply is pumped from 19 V to 24 to 26 V at
each turn-round from 80 % up. Shorter strokes at the same speed setting
accelerate harder and draw more at a given rod speed.

`force_limit::freeTravelWatts` holds the highest power seen at each rod speed
over strokes of 24, 65, 98 and 130 mm, with a fifth added. Every reading is judged
after that much is taken off (`force_limit::aboveFreeTravel`, at the highest
rod speed of the last 200 ms because the reading trails the motor): the force
gauge, the play screen's load trace and the ceiling of "By the current
reading" below all work on what is left, which is the load. A free stroke at
any speed reads zero.

`services/forceLimit` takes a reading every 5 ms (a timer callback; no task of
its own) and enforces the ceiling in one of two ways.

### In the motor: the servo's output cap

Used when this board is the only master on the bus and the drive is in
STEP/DIR control (`OssmHatBusMode::StepDir`). The reader task, which already
owns the UART, writes the drive's maximum-output register (0x18, FC06) in the
gaps between its telemetry reads. The value lives in the drive's RAM: the
firmware never writes register 0x14 (save), so a motor power cycle brings the
drive's own value back. The logic is in `lib/OSSMLogic/src/drive_cap_logic.h`
and has no hardware in it (`test/test_drive_cap`).

Register 0x18 is in tenths of a percent of the drive's output, and its units
digit is the stall-alarm time in seconds. The firmware writes whole percents
with a units digit of 0, never below 5 % and never above the drive's own
value. Measured on Test Rig Thailand (57AIM30, 19.2 V, 2026-12-07, with a PC
as the master): a carriage held against a wall draws about
`(0.0468 x (cap % - 6.3))^2` A of supply current. `drive_cap::Model` holds
those numbers. The cap scales with the supply's own voltage
(`drive_cap::SupplyAverage`: the level between turn-rounds, which falls to a
lower reading within a quarter of a second and rises to a higher one over
eight, and moves the cap only in steps of 4 %). A fast pattern pumps a 19 V
supply to 24 to 26 V at each turn-round; a two-second average of that sat at
20.3 to 21.4 V under an 80 to 90 % pattern and took one to two percent off
the cap exactly where a fast stroke has least to spare.

Two caps:

- **Pressing.** `floor + (the drive's own value - floor) x share`, where the
  share is the setting's (the table at the top of this section) and the floor
  is what a free stroke of the pattern needs (`drive_cap::runningPercent`,
  below). Warm Up Mode's 30 % is the floor plus three percent: 18 % for most
  patterns. It is in force while the carriage
  extends or stands, and on the way back of a fast pattern, so a stroke meets
  an obstacle with the limit already set. Whole percents only: the register's
  units digit is the stall-alarm time.
- **Retracting.** The drive's own value, once the command is on its way back
  and has passed the carriage by 0.25 mm, so the drive is pulling back and no
  longer closing up on what held it. A pattern faster than 150 mm/s keeps the
  pressing cap on the way back too, because the cap cannot be switched twice
  per stroke at that pace, unless the carriage is held in: the command is
  well behind it and it stands still on two readings in a row. At the floor a
  free retraction is not slowed (the tables below), so what a fast pattern
  gives up is only the extra pull against something that resists the way
  back without stopping it.

#### The floor: the least cap that runs a free stroke

The cap acts in two ways, and which one depends on the speed (Test Rig
Thailand, 19.2 V, nothing on the carriage, 2026-12-10, a bench build that
writes any cap on request):

- **Up to about 75 mm/s the cap clamps the drive's output outright.** The
  output reading (register 0x13) stops 0.2 % under the cap and the carriage
  cannot go faster than that output drives it: 30 mm/s at 6 %, 37 mm/s at
  8 %, 52 mm/s at 10 %, 70 mm/s at 12 %. A pattern that
  asks for more crawls at that speed with its strokes cut short, and the
  carriage is taken for held a few times a minute.
- **Above that speed the drive adds its own allowance for the motor's
  speed,** and the cap bounds only what is left for pushing. The output
  reading then goes far past the cap (62 % at 490 mm/s, 98 % at 800 mm/s
  under a 17 % cap). A cap high enough to get the carriage through the first
  75 mm/s runs any speed.
- **In between is a band where the carriage falls behind and then races.**
  One to three percent above the clamp the carriage gets through, late, and
  catches up at whatever the supply allows: 335 mm/s under a 200 mm/s pattern
  at a 13 % cap, 783 mm/s under a 578 mm/s pattern at 14 %, at two to four
  times the power of a clean stroke. The band's top rises with how hard the
  pattern accelerates.

The lowest cap that ran every stroke with the speed and the power of the
same stroke uncapped (Simple Stroke, whose ramps accelerate at
2 x speed^2 / stroke; "-" was not run, ">22" raced at every cap tried):

| Speed setting | 24 mm strokes | 32 mm | 65 mm | 130 mm |
| --- | --- | --- | --- | --- |
| 1 % (10 mm/s) | 7 % | - | - | - |
| 2 % | 8 % | - | - | - |
| 3 % | 10 % | - | - | - |
| 4 and 5 % | 11 % | - | - | - |
| 6 % | 12 % | - | - | - |
| 8 to 20 % | 14 % | 14 % | 14 % | - |
| 30 % | - | 15 % | 14 % | 14 % |
| 40 % | - | 16 % | 14 % | - |
| 50 % | - | 18 % | 15 % | 14 % |
| 60 % | - | 20 % | 16 % | 14 % |
| 70 % | - | - | 16 % | 15 % |
| 80 % | - | 22 to 25 % | 16 % | 15 % |
| 90 % | - | - | 14 % | 14 % |
| 100 % | - | >22 % | 15 % | 15 % |

`drive_cap::runningPercent` turns that into the floor, with one percent
added for a machine that runs a little stiffer than that one. It has three
parts:

- **Slow patterns:** 8 % at rest rising to 15 % at 70 mm/s, by the pattern's
  top speed. This is the clamp.
- **Ramps:** above 15 %, 13.5 % + 0.38 % per m/s2 of the move's acceleration
  (16 % at 6.5 m/s2, 19 % at 14.5 m/s2).
- **But no more than a ramp of that length needs:** 17 % for a ramp of 36 ms
  or longer, 19 % for 32 ms, 21 % for 27 ms, 26 % for 20 ms, 27 % for 16 ms
  (at 20 ms, 22 % ran clean in one run; in the next, 23 and 24 % overshot the
  speed by an eighth and 25 % by a fortieth).
  A ramp is top speed divided by acceleration. Where the motor runs out of
  supply voltage before the ramp is over, the supply sets the pace and not
  the cap, which is why 65 mm strokes run on 16 % at any speed above 55 %.

So a setting of 0 % is a cap of 15 % for most patterns, 16 to 17 % for long
strokes at high speed, and up to 27 % for short strokes at high speed. The
speed and acceleration come from the move's own plan, at the moment the
move starts, so the cap is up before the carriage needs it. The floor
follows the pattern up at once and down only after it has needed less for
four seconds, and it does not move while the carriage is held
(`drive_cap::FloorLevel`): a cap is never raised against an obstacle,
whatever the speed knob does. RAD BLE reports it as `floorPercent` in
`motion.forceLimit`.

Until 2026-12-10 the cap came from the setting alone (10 % at a setting of
0, 11 % at 10, 14 % at 20, 17 % at 30). Every setting under about 20 % was
in the clamp or the band for any pattern faster than 75 mm/s, and Warm Up
Mode's 17 % was scaled down by up to two percent by the pumped supply
reading at high speed, into the band for 65 mm strokes from 55 % speed up
and for any shorter stroke sooner. That is the erratic running at high
speed.

A carriage counts as held when the command is more than 1.5 mm + 30 ms of
travel ahead of the encoder and the encoder is moving at less than a quarter
of the commanded speed, on two readings in a row. Being held no longer
changes the cap; it makes the pattern wait.

What the user sees:

- **A held carriage waits.** When the command gets 3 mm ahead of a held
  carriage the mode stops feeding steps and waits for as long as the rest of
  that stroke and its return would have taken (`drive_cap::holdMilliseconds`,
  at most 10 s), then carries on with the retraction. The servo keeps pushing
  at the pressing cap meanwhile. Nothing is retracted early.
- **The speed is the user's.** The cap never changes the speed setting.
- **A drawn or saved pattern** is a timed stream and cannot wait; it brakes
  (reason `force_limit`) only when the stream is 30 mm ahead of the carriage.
- **The cap is never raised on a held carriage.** Switching the limit off,
  losing the readings or leaving the mode while the carriage is held leaves
  the cap where it is until the carriage is free.
- **Outside play the servo has its own cap.** Entering the menu or the error
  page asks for the drive's own value (`forceLimit::rest()`), and homing waits
  for it (`forceLimit::releaseDriveCap`) because finding the stops takes the
  whole output. The drive's own value is recorded once in NVS (`ossmHat` /
  `outputCap`) before the first cap is written, so a cap that outlives a
  restart of this board (reset button, USB connection, crash) is recognised
  and put back before homing.

Limits of this method. The cap bounds what the motor adds; a fast carriage
also brings its own momentum to a contact. The floor is sized for a bare
carriage: something heavy or stiff on the rod needs more than a setting of
0 % gives at speed, and the carriage then falls behind and races as it did
at every low setting before, until the setting is raised. A fast pattern
holds a contact harder than a slow one at the same setting, because its floor
is higher. Each cap write takes the bus for one telemetry slot. A cap write that the
drive does not confirm three times in a row switches this method off until
the next restart, and the method below takes over. `motion.forceLimit`
(RAD BLE) reports `inMotor`, `capPercent`, `ownCapPercent`, `pressing`,
`lagMm`, `holds`, `capWrites` and `capFailures`.

Hardware status on 2026-12-08: the register behaviour and the two formulas
were measured with a PC as the bus master. The HAT writing the cap itself was
then run on a 19 V machine with a production build. Every cap write was
confirmed by its echo and the HAT stayed the bus's master. Against a rigid
stop in Stroke Engine at 3 % to 6 % speed the supply current held at 0.22 A
with a 30 % limit (ceiling 0.28 A) and at 0.57 A with a 50 % limit, with no
reading above the ceiling, and every stroke retracted fully. A restart with
the cap still lowered put the drive's own value back before homing.

More runs on the same machine, 2026-12-08, with a 30 % limit set. In free
travel Stroke Engine ran every speed up to 100 % and live jumps between 15 %
and 100 % with no hold and no alarm (811 mm/s at the rod, where a 19 V supply
runs out; 0.83 A at the supply), and all seven patterns ran at 35 %. Simple
Penetration ran to 100 % too, after one correction: at 100 % the motor
trails the pattern by 60 mm and is slow for a reading or two at each
turn-round, and that was taken for a hold ten times in seven seconds. A
carriage that is gaining speed towards the command is now not held
(`PressTuning::catchingUpMmS2`).

#### Contact at speed

A fast stroke meets an obstacle with the Force Limit already in force. The
first table is from 2026-12-08, when the cap was the same at every speed (14
and 17 %). Since 2026-12-10 a pattern's cap starts at the floor above; the
contacts on that floor follow it. Test Rig Thailand, 2026-12-08, 19 V, 30 % limit as it was then (17 %
cap, ceiling 0.28 A), Stroke Engine with 80 mm strokes into a
cushioned pad on a wall, the pad's face about 26 mm before the end of the stroke:

| Speed | Arrives at | Cap in force on arrival | Into the pad | Peak supply current | Free travel draws |
| --- | --- | --- | --- | --- | --- |
| 10 % | 102 mm/s | 17 % | 0 mm | 0.24 A, held 0.7 to 1 s | 0.00 A |
| 20 % | 200 mm/s | 17 % | 0 mm | 0.23 A, held 0.3 s | 0.03 A |
| 40 % | 399 mm/s | 17 % | 0 to 1 mm | 0.24 to 0.32 A | 0.16 A |
| 60 % | 584 mm/s | 17 % | 2 mm | 0.34 to 0.45 A | 0.36 A |
| 80 % | 736 mm/s | 17 % | 3 mm | 0.41 to 0.89 A | 0.58 A |
| 100 % | 810 mm/s | 17 % | 4 to 5 mm | 0.84 to 0.91 A | 0.85 A |

From 60 % up the peak is what free travel draws at that speed, so the
contact itself adds little. The cap was written 41 times in the 48 s take,
never between 20 % and 100 % speed, every write was confirmed, and all 27
once-a-second reads of the register matched it. No alarm, and the machine
homed afterwards. In free travel over 56 mm the same firmware ran every
speed with no hold (101, 199, 389, 548, 681 and 765 mm/s at the rod), with 8
cap writes in 33 s.

The servo's output reading (register 0x13) goes to 98 % at speed with the cap
at 17 %, so the register does not limit what that reading shows.

Until 2026-12-08 the cap rose with the pattern's speed and acceleration
(`4.3 + 0.112 x mm/s + 0.0027 x mm/s2` percent, plus headroom), on a
measurement at a 12 % cap where the rod topped out near 75 mm/s. It was at
the servo's own 56 % from 40 % speed, so a fast stroke met an obstacle with
the servo's own output and the limit came into force only after two readings
showed the carriage held. Against the same pad that gave 0.35 to 0.46 A at
10 % speed, 1.35 to 1.66 A at 20 %, 3.3 to 3.9 A at 40 %, 2.6 to 3.8 A at
60 %, and 4.0 A on the first slow stroke after a fast section; against a
rigid stop, up to 4.6 A. Two things came with the flat cap. The cap value
had followed the supply voltage reading by reading (13 to 17 %, 196 writes in
48 s, 7 unconfirmed, readings down to 31 a second); it now follows the
settled voltage. And a fast pattern runs half a stroke ahead of the carriage
under a flat cap, so its command is already coming back while the carriage
is still on its way out; that was taken for a retraction held in and raised
the cap to the servo's own value just before two of 25 contacts at 720 to
810 mm/s (3.3 A). A carriage that is moving is no longer held in.

Contact on the floor of 2026-12-10 (Test Rig Thailand, 2026-12-10, 19.1 V,
the same pad on the wall, the machine not anchored). Warm Up Mode, Stroke
Engine with 54 mm strokes, the pad's face about 12 mm before the end of the
stroke:

| Speed | Arrives at | Cap in force on arrival | Peak supply current | Free travel draws |
| --- | --- | --- | --- | --- |
| 10 % | 102 mm/s | 18 % | 0.24 A, held 0.6 s | 0.00 A |
| 20 % | 200 mm/s | 18 % | 0.23 to 0.24 A, held 0.3 s | 0.00 A |
| 40 % | 393 mm/s | 19 % | 0.30 to 0.37 A | 0.13 A |
| 60 % | 555 mm/s | 20 % | 0.34 to 0.52 A | 0.37 A |
| 80 % | 675 mm/s | 21 % | 0.53 to 0.85 A | 0.58 A |
| 100 % | 760 to 813 mm/s | 25 % | 0.69 to 0.95 A | 0.95 A |

These are the currents of the flat 17 % cap above: the higher floor at
speed is spent on moving the carriage, not on the push. The setting grades
the push, most clearly where the carriage is held (same strokes, Stroke
Engine):

| Setting | Cap at 10 / 40 / 100 % speed | Held at 10 % speed | Peak at 40 % | Peak at 100 % |
| --- | --- | --- | --- | --- |
| 0 % | 15 / 16 / 22 % | 0.13 A | 0.18 to 0.35 A | 0.53 to 0.90 A |
| 10 % | 16 / 17 / 23 % | 0.16 A | 0.23 to 0.30 A | 0.56 to 0.88 A |
| 30 % (Warm Up Mode) | 18 / 19 / 25 % | 0.24 A | 0.30 to 0.37 A | 0.69 to 0.95 A |
| 50 % | 23 / 23 / 28 % | 0.50 A | 0.49 to 0.54 A | 0.61 to 1.19 A |

Short strokes, where the floor is highest (Warm Up Mode, 32 mm strokes): at
60 % speed the cap was 24 to 25 % and the pad was met at 430 to 490 mm/s with
0.47 to 0.68 A; at 80 % and 100 % the cap was 28 %, the carriage arrived at
425 to 627 mm/s, and the peaks were 0.50 to 0.86 A, where free travel in the
same take drew up to 1.16 A. Simple Penetration at a 30 % setting, strokes
over the whole travel with the pad 18 mm before their end: 0.24 A at 10 %
speed (102 mm/s, 18 %, held), 0.63 A at 40 % (399 mm/s, 22 %) and 1.06 A at
80 % (838 mm/s, 29 %; free travel drew 1.07 to 1.13 A), where the rod went
13 mm past the pad's face. In all of it there was no alarm and no stroke was
ended early; a hold was recognised at 10 and 20 % speed and the contact was
too short for one above that. The cap was written 135 times and 6 of the
writes were not confirmed. What the cap cannot take away is the momentum of
a fast carriage: between the homing runs before and after these takes the
rear stop had moved 6.5 mm on the motor's encoder, so the belt skipped about
three teeth at some point in the fast contacts (most likely Simple
Penetration at 838 mm/s), and the machine had slid 5 mm back from the wall.

Free strokes on the floor of 2026-12-10 (Test Rig Thailand, 19.2 V, nothing
on the carriage, a production build driven over Bluetooth): Stroke Engine's
Simple Stroke at strokes of 24, 32, 65, 98, 130 and 151 mm (the full range)
and every tenth of the speed range, at settings of 0, 10, 30 and 50 % beside
the limit off; Simple Penetration over its full 163 mm; the six other
patterns at 98 and 151 mm; speeds of 1 to 7 %; and jumps between 5 and
100 % speed. Every stroke had the length, the top speed and the power of the
same stroke with the limit off, to within a few percent, and no stroke was
taken for held. One corner stays a little rough: 32 mm strokes at 80 %
speed, where the carriage ran 4 to 8 % faster than with the limit off at
settings of 0 to 30 % in one run of three. Released 1.0.78 on the same
machine, 98 mm strokes: at settings of 0 and 10 % the strokes were 28 to
42 mm long from 20 to 60 % speed, with bursts to 790 mm/s at 17 to 30 W
(a clean stroke draws 0.4 to 6 W there) and three to seven strokes taken
for held at each speed; Warm Up Mode's 30 % ran like the limit off up to
90 % speed and lost 7 mm of stroke at 100 %, where the pumped supply reading
had taken its cap from 17 to 15 %. What limits the range at high speed is
the 19 V supply, with or without a limit and the same on 1.0.78: 146 of
151 mm at 100 % in Stroke Engine (which keeps 6 mm clear at each end of the
163 mm that homing measures), 130 of 163 mm in Simple Penetration.

Not yet run on a machine: a rigid stop at speed, a stop in the middle of a
fast stroke, contact in the six other Stroke Engine patterns, drawn and
saved patterns, a supply other than 19 V, and a loaded carriage.

### By the current reading: retract early

Used everywhere else: a bus shared with another master (the HAT is
receive-only), a drive in serial control, the ALT board, a cap that cannot
be written, or while there is no measured carriage position (it comes back
with the next homing run)
(`lib/OSSMLogic/src/force_limit_logic.h`):

- **Retract early.** Three consecutive readings above the ceiling while the
  carriage is extending end that stroke. The mode brakes within 40 ms without
  losing steps (a millimetre or two at warm-up speeds; no harder than a
  pattern's own turn-around at high speed) and carries on with its next
  stroke, the retraction. Simple Penetration and Stroke Engine turn around.
  A streamed position stops where it is and takes no deeper point until the
  stream asks for a retraction of at least 1 mm; it then follows the stream
  again, and the next push is free to go in (`streaming_logic::ExtensionHold`).
  Without that hold a stream that keeps asking for depth would go back into
  the load each time the limiter re-arms. A drawn or saved pattern still
  brakes as it does on Stop, with the reason `force_limit` (a timed drawing
  has no stroke to end early yet).
- **Not during homing.** The limiter reads no direction, and so ends no
  stroke, while a homing session owns the step counter.
- **The speed is the user's.** Reaching the ceiling never lowers the speed:
  the stroke is shorter, and the retraction and every later stroke run at the
  speed that is set. The machine does not pause, stop or report an error. (Up
  to 1.0.74 every yield also lowered a scale on the requested speed. The knob
  is a potentiometer, so the user could not wind that back, and a low ceiling
  ran a pattern down to a standstill.)
- **Only on the way out.** A retracting stroke is never cut short: that would
  send the carriage back in. The direction comes from the step counter
  (`TravelDirection`). The first 30 ms of an extension are not judged (the
  reading can still show the stroke before it), and an extension yields once.
- **Free travel is not load.** The reading follows power, so a bare carriage
  at 850 mm/s reads 0.5 A. Until 2026-12-10 that was above every ceiling
  below about 40 %, and each extension was cut as soon as it got fast. The
  ceiling now applies to what is left of a reading after the free-travel
  power for the carriage's speed is taken off ("What a free stroke needs"
  above), from 0.03 A at 0 % to 2.8 A along the same curve as the cap. The
  speed looked up is the faster of the carriage's own and the commanded one:
  a 32 mm stroke at 100 % gets to 680 mm/s and draws 18 W trying to keep up,
  what a 98 mm stroke draws at 815 mm/s, and by the carriage's own speed the
  gauge showed 10 to 38 % on such strokes with nothing on the carriage. Run
  on a machine once, by accident (Test Rig Thailand, 2026-12-10): in one boot
  in about a dozen there was no measured carriage position (`lagMm` 0
  throughout, four 100 ms gaps in the servo's replies logged; why was not
  established, and a reset cleared it), and the limit worked by the reading
  for that boot. Simple Stroke at 32 and 98 mm, Simple Penetration over
  the full range and Warm Up Mode, at every tenth of the speed range and
  settings of 0 to 50 %, ran as with the limit off: no stroke was ended
  early and the gauge stayed at 0. Contact has not been run on this path
  since the change.

If the readings stop while a ceiling is set, the speed is held at zero until
they return: a ceiling that cannot be measured is treated as reached. That is
the only case in which the limit changes the speed.

Readings are 5 to 10 ms apart, the drive filters them, and braking takes
distance, so the push passes the ceiling briefly before it drops. It is a ceiling the machine backs away
from, not a mechanical limit, and it is not a substitute for the emergency
stop. It does not apply during homing.

In Stroke Engine the play screen draws the reading as a moving chart under the
Speed label whenever a HAT answers: one column every 33 ms (about 2.6 s
across), on the setting's own 0 to 100 scale (`percentOfAmps`), with the
ceiling as a dotted line. The trace meets the line where a stroke is cut.

**Warm Up Mode** is the menu entry (listed under Stroke Engine when a HAT
answers). It is Stroke Engine with the ceiling starting at 30 % and the knob on
it: same states (`strokeEngine`, `strokeEngine.idle`, ...), same patterns.
Clicking cycles Stroke, Depth, Sensation and Force. Every other mode entry
starts with the ceiling off.

Over BLE:

| Command or field | Meaning |
| --- | --- |
| `set:force:<0-100>` | Set the ceiling in any play mode; 100 switches it off. Send it after entering the mode. Unlike the other settings it does not take motion ownership or brake a running drawn pattern. |
| `go:warmUp` | Enter Warm Up Mode from the menu. Ignored without a HAT. |
| state `hat`, `force` | Sent only when a HAT answers: `"hat":true` and the current setting. |
| RAD BLE `motion.forceLimit` | Read or write the setting; a read also reports `available`, `ceilingAmps`, `motorAmps`, `yields` (strokes ended early) and `speedScale` (1, or 0 while the readings are missing). |
| RAD BLE `target.warmUp` | Same as `go:warmUp`; fails with `unavailable` without a HAT. |
| RAD BLE status notification (`essential.live`) | With a HAT it also carries `forceLoad` and `forceLimit`, for a remote's force gauge. |

**The force gauge on a remote.** The RAD BLE status notification
(`essential.live`, characteristic suffix `2010`) is sent when it changes, four
times a second at most. When a HAT answers it carries `forceLoad`, the live
reading, and `forceLimit`, the setting (100 = off), both 0 to 100 on one
scale: the reading is put on the setting's own scale
(`force_gauge::percent`, the inverse of the ceiling curve), so a reading at
the ceiling of a 30 % limit reads 30 and the two meet where the machine backs
off. `forceLoad` is the highest reading of the last 0.3 s, which then falls
at 2 A a second (`force_gauge::Meter`): a stroke's peak is shorter than the
time between two notifications. A read of `motion.forceLimit` reports the
same number as `load`. The RADR draws it as a bar with a tick at the limit.
It is the supply current described above, not newtons.
