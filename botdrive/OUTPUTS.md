# Motor output history

The CAN thread selects the latest accepted command, computes its bounded ramp and validates the result in one critical section after feedback. The service releases its state lock before CAN I/O. A Stop or fault still invalidates output. An overlapping refresh of the same command no longer invalidates a partially selected target.

The private same-user motor socket exposes a read-only /outputs operation with an integer after cursor in data and the normal expires_ns field. Begin at zero. Continue with the last row number returned. A changed generation indicates a service restart. A first value above the cursor plus one indicates overwritten history. The response contains at most 96 rows per call from a 32,768-row memory ring. The public drive API has no history operation.

Every row begins with the record number, monotonic nanoseconds and event type. A tick row continues with the selection timestamp, latest accepted sequence, applied sequence or null, decision reason, requested forward and turn values, ramped left and right RPM, write required, total ticks and skipped slots. A write or failed row contains the start timestamp and signed left and right RPM sent to the CAN driver. A write records a successful velocity register transaction. Wheel feedback is required to establish physical speed. Motor enable and disable zero writes from the controller are included. External service-manager shutdown commands are outside the process and cannot be recorded in this ring.

## Wheel feedback

The drive thread targets 40 paired speed samples per second while armed. Disabled outputs use the 2 Hz health poll, with an immediate read to confirm Stop. The status word accompanies each wheel pair. Voltage and fault registers stay at 2 Hz.

An armed iteration that finishes past its next deadline increments wheel_overruns and temporarily reduces feedback to 20 Hz for two health intervals. Each further overrun renews that interval. The output scheduler remains at 40 Hz and skips expired slots. Motor enabling has its own delays and does not trigger feedback backoff. The status fields wheel_armed_hz and wheel_target_hz describe the normal and current targets. Measure the achieved rate with rpm_sample_id and rpm_mono_ms within a single drive_generation.

## Feedback timing

While armed, each 25 ms slot normally reads the drive status and both wheels. The 500 ms fault poll keeps its original schedule. A voltage poll uses the first available wheel sample halfway to the next fault poll. A missed window never adds a catch-up transaction on a fault poll. Parked and Stop confirmation reads include voltage and fault together.

Each snapshot includes the latest motor driver voltage in `volts`. Within one `drive_generation`, `volts_sample_id` advances only when a complete feedback poll publishes a voltage reading, even when the value is unchanged. `volts_mono_ms` records when the CAN voltage read finished on the Pi's monotonic clock, before wheel reads. The initial ID is zero and both voltage and timestamp are null. Repeated status requests, wheel-only polls and incomplete reads preserve the previous sample.

## Battery supervision

Install `battery_policy.py` beside `botdrive.py`. The optional `battery` object in `config.json` accepts partial overrides of the defaults below. The profile is for BotBox's 8S LiFePO₄ pack. Use only finite numeric thresholds in the inclusive 20–29.2 V range in strictly increasing order from emergency to recovery. Invalid settings prevent startup. The thresholds are operating policy for the voltage seen by the drive under load. They do not measure individual cell voltages, charge percentage or remaining time.

| Setting | Default | Action |
| --- | --- | --- |
| `emergency_v` | 22.4 | A single reading at or below the threshold enters critical and commands Stop on that iteration. |
| `critical_v` | 23.6 | One second continuously at or below the threshold enters critical and commands Stop. |
| `return_v` | 25.4 | New arm requests are blocked immediately. Two seconds at or below the threshold latches reserve and brakes all motion. |
| `warn_v` | 25.8 | Three seconds at or below the threshold enters low. Three seconds above clears the warning. |
| `recover_v` | 26.4 | Clearing a reserve or critical latch requires 15 seconds continuously above the threshold with disabled, stationary wheels. |
| `auto_return` | true | Boolean preference passed to the dashboard. The motor service cannot start a route or rearm automatically. |

The `battery` status includes the profile, settings, latest `volts`, `state`, `locked` and `trend_v_min`. Only completed CAN readings advance timers. The signed trend is a linear fit over up to 30 seconds, available after ten seconds of fresh readings. A stale reading retains its voltage and loses the trend. The latch is in memory for the current service generation. A fresh generation starts in `unknown` with arming locked until the first successful voltage sample. Two seconds without a fresh voltage produces `stale` and stops an active drive even if wheel data still arrives. I/O faults still trigger the existing drive stop and break the recovery interval. A stale interval preserves an existing latch.

`locked` blocks new arm requests during unknown, stale, reserve, critical and pending reserve. If the voltage rises above `return_v` before reserve or critical latches, the pending lock clears. Critical and stale stops are enforced in the motor process even without a dashboard connection. Recovery never restores a previous arm session.

Reserve forces a zero CAN output before any diversion. Gamepad, scan, Follow and HTTP commands (including localhost) cannot move the wheels in reserve. The only motion exception is an already armed Slow session with automatic return enabled. The current owner must have issued a private socket motion command with the matching `arm_session` within the one-second ownership window at the transition. The same private owner and arm session must explicitly send `battery_home: true` on each nonzero Home command. The dashboard is responsible for authorizing the waypoint diversion and validating Home. No other sender can take over. A speed change, Stop, stale voltage or critical voltage revokes the grant. Holding at zero while replanning does not transfer ownership.

An ordinary private motion command from that session can reach the drive before the dashboard receives reserve telemetry. It becomes a zero target with `mine: true` and `battery_braked: true` in the reply. This lets the runner observe the brake and process the new state. Stop and Follow cancellation remain available.

The display status includes `last_feedback_overrun`, initially null. For an armed slot that finishes late, `slot_ns` identifies the scheduled monotonic start and `skipped` counts missed slots. When feedback ran, `fault_poll` and `voltage_poll` identify the work. The `before_us`, `status_us`, `health_us`, `left_us`, `right_us` and `after_us` fields split total elapsed time into consecutive phases. Each includes time waiting for the scheduler. The final phase covers output and watchdog work. A late wake before the slot starts still increments the independent skipped-slot counter.
