# Two-channel CAN sprayer

Prepared for the Arduino Nano Every running `sprayer_can_node.ino` v1.
The first version is for manual, parked tests. Driving, voice and waypoint
commands cannot request spray. Connecting the board alone sends no command.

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
command deadline. An idle session expires after 30 seconds. The firmware
independently commands both channels off after 500 ms without a command.
An inactive board may report its timeout flag until the next OFF handshake.
Verify actual cutoff timing on hardware before use.

## Offline checks

Run `python3 -B -m unittest test_sprayer_can test_sprayer_service` in the
dashboard test environment and `node --test test_sprayer_ui.js`. Tests use
a fake clock, mock HTTP and local datagrams. No CAN device is needed.
