# BotBox UWB profiles

These profiles use the Qorvo DWM3001CDK CLI on all three devices. The handheld initiates each round. The Pi reads the two responders over USB and can consume their measurements at a lower rate without changing radio timing.

| Board | Saved session |
|---|---|
| BotBox A | `RESPF -MULTI -BLOCK=25 -ROUND=12 -PADDR=0 -ADDR=1` |
| BotBox B | `RESPF -MULTI -BLOCK=25 -ROUND=12 -PADDR=0 -ADDR=2` |
| Handheld | `INITF -MULTI -BLOCK=25 -ROUND=12 -ADDR=0 -PADDR=[1,2]` |

Use channel 9, session 42, one-to-many DS-TWR and 2400 RSTU slots. Twelve slots fit inside the 25 ms block. The previous 5 Hz configuration uses `-BLOCK=200 -ROUND=25` with the same addresses.

## Commissioning

1. Park and disarm BotBox. Back up each board's settings. Identify each board by serial and previous role. The dashboard normally owns both responder ports. Use exclusive access to the J9 consoles at 115200 baud, 8N1 with carriage return.
2. Check `STAT` on each board. Stop ranging on the handheld first with `STOP`, then stop each responder. Confirm each is idle.
3. Start A and B with the commands above, followed by the handheld. Verify addresses, slot count and duration in the CLI responses. Check both responders for successful distances on the same block numbers before saving.
4. Stop the sessions in the same order. While idle, check `SETAPP` on each board. For a new board, use `SETAPP RESPF` on a responder or `SETAPP INITF` on the handheld. Send `SAVE` once on each board. Check each acknowledgement.
5. Reset the boards. Verify that both responders and the initiator start automatically. Return the receiver serial ports to the dashboard. In `/api/uwb`, confirm both receivers have fresh, increasing block numbers and typical gaps of 25 ms. Test accuracy and battery life with the handheld in its normal position.

The four-LED handheld build counts ranging reports. Its linked pattern repeats every four reports, or about 100 ms at 40 Hz.
