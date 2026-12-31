# Pendant

Adds physical keys and a jog dial to FluidTouch on the Elecrow CrowPanel Advance 7" (hardware v1.3 to v1.5).

A Raspberry Pi Pico reads 15 keys and a 100-pulse dial. The display reads the Pico about 50 times a second over its I2C socket and sends the commands to FluidNC over FluidTouch's normal connection.

**There is no E-stop on the pendant.** Keep the wired one within reach.

## Keys

| Key | Action |
|---|---|
| Arrows, Z+, Z- | Jog while held, stop on release |
| Axis | Choose what the dial moves: X, Y, Z |
| Speed + and - | Idle: dial step and jog speed. During a job: feed override, 10% a press |
| Home | Hold for 1 second to home all axes |
| M1 to M5 | Hold for 0.6 seconds to run the first five macros on the Macros tab |

| Speed | Dial step | Arrow speed |
|---|---|---|
| 1 | 0.01 mm | 5% |
| 2 (at power-on) | 0.1 mm | 30% |
| 3 | 1 mm | 100% |

Arrow speed is a share of the maximum jog feed in **Settings > Jog**. Set that no higher than the axis' maximum rate in FluidNC.

A box in the status bar shows the dial's axis and step. If the screen is off, the first press or turn only wakes it.

## Jog safety

- At most 0.2 seconds of motion is queued. FluidNC does not cancel a jog when a pendant's radio link drops, so the queue is what still runs.
- If the machine falls behind what was sent, sending pauses until it catches up.
- Releasing a key cancels the jog. So does losing the Pico.
- A key held while the machine becomes ready, the Pico connects or the screen wakes does nothing until it is released.
- Dial clicks that arrive faster than the machine can follow are dropped.

## Wiring

| Pico | To |
|---|---|
| VSYS (pin 39), GND | Display I2C socket 3.3 V, GND. Put a Schottky diode in the 3.3 V wire, stripe towards the Pico |
| GP0, GP1 | Display I2C socket SDA (IO15), SCL (IO16) |
| GP2 to GP6 | Home, Up, Axis, Z+, Speed+ |
| GP7 to GP11 | Left, Down, Right, Z-, Speed- |
| GP12 to GP16 | M1 to M5 |
| GP17, GP18 | Dial A, B, each through a divider |

- Each key connects its pin to GND.
- The dial runs on 5 V, so its A and B must be divided down. 10 k from the dial to the pin and 18 k from the pin to GND gives 3.2 V.
- VSYS takes [1.8 to 5.5 V](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008307-DS-3-pico-datasheet.pdf). The diode stops the Pico's USB port from pushing 5 V into the display if both are plugged in.
- The Pico answers at I2C address 0x42.
- Pico LED: steady when the display is reading it, blinking when it isn't.

If the dial moves the wrong way, swap A and B.

## Build

```bash
pio run -e pendant -t upload                  # display

cmake -S pendant/pico -B pendant/pico/build -DPICO_SDK_PATH=<pico-sdk>
cmake --build pendant/pico/build              # Pico
```

Hold BOOTSEL while plugging the Pico into a computer, then copy `pendant_pico.uf2` onto it.

## Try it without hardware

The simulator (`sim/README.md`) includes the pendant. Arrow keys are X and Y, Page Up and Page Down are Z, the mouse wheel is the dial, Tab picks the axis, + and - change speed, and you hold Home or F1 to F5.

`sim/build/pendant_test` runs the keys, dial and jog logic against a simulated machine.

## Not tested yet

None of this has run on real hardware. Before the first jog on the machine, check with the motors off that each key and the dial do the right thing, then jog at speed 1 with a hand on the E-stop.
