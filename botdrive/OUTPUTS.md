# Motor output history

The CAN thread selects the latest accepted command, computes its bounded ramp and validates the result in one critical section after feedback. The service releases its state lock before CAN I/O. A Stop or fault still invalidates output. An overlapping refresh of the same command no longer invalidates a partially selected target.

The private same-user motor socket exposes a read-only /outputs operation with an integer after cursor in data and the normal expires_ns field. Begin at zero. Continue with the last row number returned. A changed generation indicates a service restart. A first value above the cursor plus one indicates overwritten history. The response contains at most 96 rows per call from a 32,768-row memory ring. The public drive API has no history operation.

Every row begins with the record number, monotonic nanoseconds and event type. A tick row continues with the selection timestamp, latest accepted sequence, applied sequence or null, decision reason, requested forward and turn values, ramped left and right RPM, write required, total ticks and skipped slots. A write or failed row contains the start timestamp and signed left and right RPM sent to the CAN driver. A write records a successful velocity register transaction. Wheel feedback is required to establish physical speed. Motor enable and disable zero writes from the controller are included. External service-manager shutdown commands are outside the process and cannot be recorded in this ring.

## Wheel feedback

The drive thread targets 40 paired speed samples per second while armed. Disabled outputs use the 2 Hz health poll, with an immediate read to confirm Stop. The status word accompanies each wheel pair. Voltage and fault registers stay at 2 Hz.

An armed iteration that finishes past its next deadline increments wheel_overruns and temporarily reduces feedback to 20 Hz for two health intervals. Each further overrun renews that interval. The output scheduler remains at 40 Hz and skips expired slots. Motor enabling has its own delays and does not trigger feedback backoff. The status fields wheel_armed_hz and wheel_target_hz describe the normal and current targets. Measure the achieved rate with rpm_sample_id and rpm_mono_ms within a single drive_generation.
