# realhand-L6

Python code for the **Realhand L6** dexterous hand (6 actuated joints, a 12 × 6 tactile array on each fingertip, CAN bus):

- `l6hand.L6Hand` is the CAN driver. It sends positions, speed and torque, and reads position, temperature, faults and tactile arrays.
- `l6hand.HandLoop` sends commands and reads position and tactile at the same time, with a choice of how the bus time is shared.
- A local web panel gives joint sliders, live tactile heat maps and live rates.
- The `l6hand.fk` and `l6hand.retarget` modules map between the hand's six joint values and 21 MANO hand keypoints, in both directions.
- Eight numbered examples go from "is the hand there?" to "drive it from MANO keypoints".
- A simulated hand runs everything without hardware.

![L6 web panel](docs/panel.png)
*The web panel (`web/server.py`), shown here on the simulated hand.*

## Official documentation

This repository is about the code. For hardware details (wiring, power, status light, specifications) and the complete protocol tables, see the manufacturer's documentation. The same hand is also sold as the LinkerHand L6.

| | |
|---|---|
| Realhand | website <https://www.realhand.com> · GitHub <https://github.com/RealHand-Robotics> (Python SDK, URDF in `Realhand_description`) |
| LinkerBot | L6 product page <https://www.linkerbot.cn/details/LinkerHandL6> · developer center with the manual, CAN / RS-485 protocol and SDKs <https://www.linkerbot.cn/faq> · GitHub <https://github.com/linker-bot> (`linkerhand-python-sdk`, `linkerhand-urdf`) |

## Install

```bash
git clone https://github.com/yuzhench/realhand-L6.git
cd realhand-L6
pip install -e .            # numpy + python-can; add [plot] for matplotlib
```

Bring up the CAN interface. On Linux with a USB-CAN adapter (socketcan) the bus runs at 1 Mbit/s:

```bash
sudo ip link set can0 up type can bitrate 1000000
```

Every example and the panel accept `--can can0 --side right|left`. They also accept `--sim` to run on the simulated hand.

## Layout

```
l6hand/
  protocol.py   command codes, joint and finger names, fault bits
  hand.py       L6Hand: the CAN driver
  loop.py       HandLoop: commands + position + tactile in one thread
  fk.py         six joint values -> 21 keypoints (URDF based, numpy only)
  retarget.py   21 MANO keypoints <-> six joint values
  sim.py        SimBus: a simulated hand behind a python-can style bus
examples/       00 ... 07, one topic each
web/            server.py + index.html: the local panel
models/l6/      URDF and meshes of the left and right hand
```

## Step by step

| Step | Command | What it shows |
|---|---|---|
| 0 | `python examples/00_find_hand.py --can can0` | which hand ids answer; firmware, serial number, position. Read-only |
| 1 | `python examples/01_read_state.py` | position, temperature and faults of the six joints. Read-only |
| 2 | `python examples/02_move_fingers.py` | speed, torque, moving one joint at a time. **The hand moves** |
| 3 | `python examples/03_read_tactile.py` | the five fingertip arrays as ASCII heat maps. Read-only |
| 4 | `python examples/04_measure_rates.py [--move]` | how fast each read and command schedule runs on your hand |
| 5 | `python examples/05_command_and_tactile.py` | `HandLoop`: moving the fingers while reading tactile. **The hand moves** |
| 6 | `python examples/06_mano_to_l6.py [--kp file.npy --send]` | MANO keypoints to joint values |
| 7 | `python examples/07_l6_to_mano.py [--plot]` | the hand's pose as MANO keypoints |
| panel | `python web/server.py`, then open <http://127.0.0.1:8765/> | sliders, presets, tactile heat maps, rates, faults |

## The driver

```python
from l6hand import L6Hand

with L6Hand("can0", side="right") as hand:      # right hand = CAN id 0x27, left = 0x28
    hand.set_speed(120)                          # 0-255, one value or six
    hand.set_torque(120)
    hand.set_position([255, 255, 100, 100, 100, 100])
    print(hand.read_position())                  # six ints, or None if no reply
    print(hand.read_temperature(), hand.read_faults())
    index = hand.read_tactile(1)                 # (12, 6) uint8, or None if the read was lost
```

**Joint values.** Each joint takes a value from 0 to 255:

- 255 means extended (open) and 0 means fully flexed.
- The order is `[thumb flexion, thumb abduction, index, middle, ring, little]`.
- For thumb abduction, small values bring the thumb towards the index finger.

**`set_position` does not block.** It returns at once, and the fingers then move at the speed you set.

**Lost replies return `None`.** Reads wait for the reply (50 ms by default) and return `None` if none came.

**How the hand talks:**

- The hand never sends anything on its own; every value is the reply to a request.
- A 1-byte frame is a read request and a 7-byte frame is a write.
- A position write is answered with the current position. So while you are sending commands, `hand.position` stays fresh without separate reads.

## Reading and commanding at the same time: `HandLoop`

The firmware serves **one request at a time**:

| Request | Time the firmware spends on it |
|---|---|
| A write | about 10 ms |
| One fingertip array | about 11.9 ms: 10.3 ms until the first row, then 12 rows in 1.6 ms |
| A position read | about 2 ms |

**A request sent during a tactile read makes that read get lost.** The firmware drops a tactile read if any other request arrives while it is preparing it. Because of this, all traffic of one hand must come from one place:

- `L6Hand` serialises its own calls with a lock, so calls from several threads are safe.
- `HandLoop` goes further and puts all traffic of one hand into a fixed order.

```python
from l6hand import L6Hand, HandLoop

hand = L6Hand("can0")
loop = HandLoop(hand, fingers=(0, 1, 2, 3, 4), position_every=0).start()
loop.set_target([255, 255, 120, 120, 120, 120])   # from any thread, at any rate
s = loop.state()   # position, target, tactile (5, 12, 6), per-finger age, rates
loop.stop()
```

**What each round does, in order:**
1. Send the newest target, if it changed since the last round.
2. Read the position every `position_every` rounds, skipped in rounds that wrote, because the write already returned the position.
3. Read the selected fingertips.

Fewer fingertips give faster tactile and faster commands.

### Rates

These rates were measured on a right hand with firmware 2.3.7, a PEAK PCAN-USB adapter and Linux socketcan. Each row ran for 15–60 s with 0 lost tactile reads unless noted.

They were measured with our earlier code, which issues requests in the same order as `HandLoop`. This repository's code has only been run on the simulated hand so far. Run `examples/04_measure_rates.py` to check the numbers on your hand.

| What happens each round | commands/s | tactile Hz per finger |
|---|---|---|
| 5 fingertips, nothing else | 0 | 16.8 (84 fingertip arrays/s) |
| 5 fingertips + 1 position read | 0 | 14.4 |
| thumb + index + middle fingertips | 0 | 28.0 |
| thumb + index fingertips | 0 | 41.9 |
| 1 command + 5 fingertips | 14.4 | 14.4 |
| 1 command + 1 position read + 5 fingertips | 12.6 | 12.6 |
| 1 command after every fingertip | 45.6 | 9.1 |
| commands from another thread at 30 Hz, not in the loop | 30 | 11.1, with 42 reads lost in 15 s |
| same at 60 / 100 / 200 Hz | 60 / 100 / 200 | 4.6 / 3.5 / 0.6 |

**Rule of thumb:** commands/s × 10 ms + full-hand tactile Hz × 59.5 ms ≈ 1000 ms.

**Pure command rate: not measured.** We did not measure how fast the hand accepts commands when nothing else runs. The budget above suggests about 100 per second, and `HandLoop` caps rounds without tactile reads at 100 Hz.

**200 FPS is not reachable over CAN.** The datasheet's 200 FPS is the sensor's own rate.

**Smaller tactile arrays are faster but unverified.** The protocol allows them (e.g. 6 × 3; they took 10 ms each, i.e. 20 Hz per finger), but how the firmware reduces the array is not documented. This code always reads the full 12 × 6.

**Command latency is about 80 ms.** In our recordings, a command took about 80 ms to show up in the measured position (cross-correlation; this includes the read-back period).

## Things worth knowing

- **Never send command `0xB6`.** It is the palm array of other models; the L6 has no palm sensor, and after a few `0xB6` requests the L6 stops answering until it is power-cycled. `l6hand` never sends it.
- **Malformed status frames.** While tactile rows stream, the firmware sometimes sends frames with a status command code but the wrong length. `L6Hand` ignores them and counts them in `stats()["malformed"]`.
- **Tactile values are raw.** Readings are 0–255 and not calibrated to force.
- **Tactile orientation is not documented.** Row 0 is the first row the firmware sends; which end of the finger pad it lies on is not documented. Press near the fingertip and look (`examples/03_read_tactile.py`).
- **No reply yet means `None`.** `hand.position` is `None` until the first reply arrives, which is a simple way to tell "no hand" from "hand at 0".

## MANO keypoints ↔ L6 joints

```python
from l6hand.retarget import mano_to_l6, l6_to_mano

kp = l6_to_mano([255, 255, 120, 120, 120, 120])   # (21, 3) metres
q6, err_mm = mano_to_l6(kp)                        # [255, 255, 120, 120, 120, 120], 0.0
```

**Keypoint format:** 21 points in MANO/OpenPose order, in metres, wrist-centred in the MANO root frame, i.e. `R_root^T (joints - wrist)` with `R_root` the MANO global orientation.

**How the frames are lined up:**
- The MANO wrist sits 30.5 mm from the hand's mounting face. That makes the wrist ~93 mm from the middle-finger knuckle, as on a human hand.
- The rotation between the two frames is the best rigid fit between a mean open human hand and the open L6.

**How `mano_to_l6` solves it:**
- In the hand frame, each finger's points depend on one joint only, and the thumb's on two.
- So each finger is solved separately, by nearest neighbour over all 256 values; the thumb uses a 2-D grid and a local search.
- It takes about 10 ms per pose.

**Limits:**
- **Shape mismatch.** The L6 is not shaped like a human hand, so human poses do not map exactly. For example, a mean open human hand maps to `[76, 191, 255, 254, 222, 173]` with a 16.7 mm fit error: the human thumb's open pose is closest to a fairly flexed L6 thumb. Check the returned error.
- **Right hand only.** The mean human hand and the frame alignment were made for a right hand.

## Simulated hand

`l6hand.sim.SimBus` stands in for the CAN bus:

```python
from l6hand import L6Hand
from l6hand.sim import SimBus

hand = L6Hand(bus=SimBus())
```

It copies the firmware behaviour described above: the timing, one request at a time, lost tactile reads, and lock-up after `0xB6`. The fingers move towards their targets, and a finger flexed past ~110 reports pressure. It is a way to learn the API and try the panel; it is not a physical model.

## Models and license

`models/l6/` holds the L6 URDF and meshes from [linker-bot/linkerhand-urdf](https://github.com/linker-bot/linkerhand-urdf) (`L6/`, version 3.1), licensed under Apache-2.0 (copy in `models/l6/LICENSE`). Two things were changed:

- the file names and the `<robot name>`;
- the comments, translated to English.

The joint data is unchanged.

The code in this repository is released under the MIT license (`LICENSE`).
