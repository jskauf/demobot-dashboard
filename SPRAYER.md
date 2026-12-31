# Two-channel CAN sprayer

Prepared for the Arduino Nano Every running `sprayer_can_node.ino` v1.
The first version is for manual, parked tests. Driving, voice and waypoint
commands cannot request spray. Connecting the board alone sends no command.

## Sketch contract

The v1 sketch uses an MCP2515 with an 8 MHz oscillator. Check the crystal
on the installed board. A 16 MHz part needs a different sketch setting.

| Standard ID | Payload in byte order | Timing |
| --- | --- | --- |
| `0x120` | Pump flags (bits 0 and 1), speed 1 %, speed 2 %, sequence | Full state every 100 ms while enabled |
| `0x121` | Applied flags, speed 1 %, speed 2 %, sequence, faults, EFLG, command count, version | Immediately after a command and every 100 ms |

The sequence and command count wrap independently at 256. Both must match
the expected reply along with the output flags and speeds. A duplicate
periodic report cannot acknowledge a new command. The dashboard uses the
flag bits to interpret speed bytes because v1 can echo a nonzero speed
with its output disabled. Each valve follows the associated pump.

Fault bit 0 is the idle watchdog. An acknowledged OFF clears it. Bit 1
stays set after a malformed command until the board is reset. Bit 2
indicates an MCP2515 error. Check the EFLG value before retrying.

## Integration

Ship `dashboard.py`, `sprayer_can.py`, `sprayer_service.py`,
`web/index.html`, `web/sprayer.js` and `web/style.css` together. The controller
reads the existing drive CAN interface and PIN configuration. Its own filtered
SocketCAN socket listens for standard IDs 0x120 and 0x121 on the existing
500 kbit/s bus. It does not configure the bus or read the motor socket.
Restart the controller while parked and disarmed and reload the dashboard.
The controller restart can reset Home and require relocalization.

## Before connecting pump power

1. Confirm board firmware, bus settings and unique CAN IDs. Leave pump and
   valve power isolated. Verify that the status is offline without the board
   and connected with both outputs off when the board joins.
2. With the drive disarmed and zero wheel feedback, select Enable. Confirm
   both channels acknowledge zero before the hold buttons become available.
   Each slider starts at zero. Verify each channel separately using indicator
   loads, including release, Stop both, page loss and loss of CAN feedback.
3. Prove the physical E-stop interrupts pump and valve power independently.
   The dashboard reads cached drive state. Parked motor feedback can be half
   a second apart. Arduino feedback represents output commands only. It
   cannot confirm actual flow or valve position.

## Control behavior

The page renews a held button every 80 ms. Release requests zero for that
channel. Stop both cancels the session. A fresh session requires a confirmed
OFF command. The server rejects old or out-of-order requests and expires a
hold after 250 ms. The worker checks acknowledgements by the next 100 ms
command deadline. An idle session expires after 30 seconds. The Stop
response confirms receipt of the request. The dashboard shows the most
recent board output report. If a fresh status still shows active outputs
after Stop, the worker retries OFF at most every 100 ms for less than
500 ms. Losing feedback cancels ownership. Reconnection stays passive.
The sketch independently switches outputs off on the first loop where
elapsed time exceeds 500 ms. Verify cutoff timing on hardware before use.

## Offline checks

Run `python3 -B -m unittest test_sprayer_can test_sprayer_service` in the
dashboard test environment and `node --test test_sprayer_ui.js`. Tests use
a fake clock, mock HTTP and local datagrams. No CAN device is needed.

Run the following against a trusted copy of the sketch with Python 3.9+
and clang++ with C++17 support.

```sh
python3 -B diagnostics/sprayer_v1/run.py /path/to/sprayer_can_node.ino
```

The harness compiles the sketch unmodified with simulated pins, SPI, time
and CAN. It exchanges real protocol frames with the Python service over
process pipes and checks PWM, direction, valve outputs, timeouts, sequence
wrap, lost OFF and recovery. It does not access GPIO, flash hardware or
open a CAN device. The v1 source used for verification has SHA-256
`23968b78811f6d8b87338696f7638fa15448b09a7bd9b9dd7077795ba57fc827`.
