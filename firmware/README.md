# Gungnir motor firmware

Runs on a Raspberry Pi Pico or Pico 2 in the tracker head. It turns "point at
azimuth 200, elevation 30" into steps for two geared motors, and checks the
result with two angle sensors. Commands arrive over USB as Easycomm II, which
Hamlib's `rotctld` and gpredict can speak.

**Status: tested on a computer only. It has never run on a Pico or moved a real
motor.** The pretend head in `sim/` runs the same core code as the Pico, but
not the code in `pico/`.

## Build

You need CMake, Ninja and `arm-none-eabi-gcc`. The Pico SDK is downloaded
unless `PICO_SDK_PATH` points to one.

    cmake -S firmware -B build -G Ninja -DPICO_BOARD=pico     # or pico2
    ninja -C build

Hold BOOTSEL while plugging the Pico in and copy `build/gungnir.uf2` to the
drive that appears.

Tests and simulator (Linux or macOS):

    cmake -S firmware -B host -G Ninja -DGUNGNIR_HOST=ON
    ninja -C host && ctest --test-dir host
    host/gungnir-sim          # prints a serial port for rotctld
    firmware/tests/test_rotctld.sh host/gungnir-sim    # needs Hamlib

## Wiring

| Signal | Azimuth | Elevation | Notes |
|---|---|---|---|
| STEP | GP2 | GP7 | |
| DIR | GP3 | GP8 | |
| EN | GP6 | GP9 | **Also 10 k from each EN to 3.3 V** |
| Driver UART | GP0 TX, GP1 RX | GP4 TX, GP5 RX | RX straight to `PDN_UART`, TX through 1 k to the same pin |
| Sensor SDA | GP12 | GP14 | AS5600 at 3.3 V |
| Sensor SCL | GP13 | GP15 | |
| CAN, later | GP16 RX, GP17 TX | | SN65HVD230 |

- **The EN resistors matter.** A Pico pin is pulled low while it starts, and
  low means "motor on" to the driver, at its default current. The resistor
  keeps the motors off until the firmware has set the limit.
- Each AS5600 has the same fixed address, so each gets its own bus. Each driver
  gets its own UART because the EZ2209 pinout shows no address pins.
- Driver logic power is 3.3 V from the Pico. Motor power is 12 V with a 100 uF
  capacitor close to each driver. All grounds are joined.
- Never plug or unplug a motor or driver with power on.
- GP18 to GP22 are free. No limit switches are needed: the sensors know the
  angle at once after power-up.

## First power-on, one motor on the desk

Leave the gearbox shaft free. Use a serial terminal on the Pico's USB port. End
lines with Enter; the Pico does not echo.

1. With motor power off, send `!STAT`. It should answer. Both axes report
   "driver not found".
2. Turn on motor power and send `!STAT` again. The connected axis should show
   its current limit, about 184 mA. Commands are refused until both drivers
   answer, so both drivers must be connected even if only one has a motor.
3. Without sensors: `!SET az.sens_on 0`, `!SET el.sens_on 0`, `!CAL AZ 0`,
   `!CAL EL 0`.
4. `AZ190 EL0` turns azimuth by 10 degrees, which is about 13.6 at the gearbox
   shaft because of the 30:22 gears. Tilt turns the shaft 3.5 times as far. `SA SE` stops.
5. `!STAT` shows "step loop delay". It should stay well under 100 us.
6. If the motor turns the wrong way, `!SET az.motor_inv 1` after `!RELEASE`.

## Setting up the head

1. Turn sensors on again with `!SET az.sens_on 1` and `!SET el.sens_on 1`.
2. Turn an axis by hand before the gears are engaged, or by motor, and watch
   the sensor in `!STAT`. It must rise clockwise seen from above, and as the
   antenna tilts up. If not, `!SET az.sens_inv 1`.
3. With the cable untwisted: `!CAL AZ 0`. With the antenna level: `!CAL EL 0`.
4. Point the antenna at a landmark and give its compass direction: `!NORTH 215`.
5. `!SAVE`.

If motor and sensor turn opposite ways, the head stops within about 10 degrees
with "motor and sensor disagree", or "outside limits" near the end of the range.

The gear ratios are settings: `az.drive` is 30/22 and `el.drive` is 77/22, from
the CAD draft. The tilt motor is reversed (`el.motor_inv 1`) because its gears
mesh on the outside. If the head changes, `!SET` the new ratio. Tilt is limited
to 6 degrees/s, because at 12 V the motor is estimated to run out of speed not
far above that.

## Commands

| Command | Does |
|---|---|
| `AZ200.0 EL30.0` | Point there |
| `AZ`, `EL` | Report the direction |
| `SA`, `SE` | Stop azimuth, elevation |
| `ML` `MR` `MU` `MD` | Turn slowly until stopped |
| `VL` `VR` `VU` `VD` + number | The same at that many millidegrees/s |
| `PARK`, `RESET` | Go to the parking position, clear faults |
| `GS`, `GE`, `VE` | Easycomm III status, errors, version |
| `!HELP` | Lists the setup commands |

There is no reply to a refused move, because Easycomm has none. `!STAT` says why.

For gpredict, start `rotctld -m 202 -r /dev/ttyACM0` and add a rotator on
localhost port 4533 with azimuth 0 to 360 and elevation 0 to 90. Set a small
tolerance, about 1 degree, so the head gets regular updates.

## How it behaves

- **Two ways to point.** The head can also turn half way round and tilt over
  the top. It picks the quicker way, and early in a pass it changes way if
  azimuth would otherwise run into its limit. `!SET flip 0` turns this off.
  On 827 simulated passes (real orbits, 30 days, imperfect gears) the head
  stayed within 10 degrees once the satellite was 10 degrees up, apart from
  half a second at 10.1 degrees on one pass. A change of way takes about 30
  seconds, during which the antenna points elsewhere.
- **Azimuth goes from -200 to 200** around the untwisted cable. There is no
  mechanical stop, so these limits exist only in firmware.
- **Restart.** Within 160 degrees of centre the sensor is enough. Nearer the
  ends it fits two positions, so the head uses where it last parked. If power
  was lost during a move there, it refuses to move until `!SIDE -` or `!SIDE +`
  says which end it is at. Look at the cable.
- **Motors switch off after 10 idle seconds** (`release_s`). Whether the
  gearbox then holds the antenna in wind is untested. `!SET release_s 0` keeps
  them on.
- **Faults** switch the affected motor off and stop the other: sensor lost,
  motor and sensor disagree, or driver silent, hot, shorted or restarted.
- **Disagreement limit.** Motor and sensor may differ by 9 degrees
  (`fault_deg`) before the head stops. It must be larger than the play in the
  gears: the motor seller lists up to 6.3 degrees at the gearbox shaft, about
  4.6 at the azimuth axis, and the printed gears add to that. Revisit it once
  the real play and the torque of a blocked axis are measured.
- **Losing USB does not stop a move.** The head finishes the last target.

## Motor current

The limit is 200 mA RMS, which the driver rounds down to 184 mA. The motor is
rated 1.3 A, but a [similar 100:1 gearmotor](https://www.omc-stepperonline.com/economy-planetary-gearbox/nema-17-stepper-motor-bipolar-l48mm-w-gear-raio-1001-planetary-gearbox-17hs19-1684s-pg100.html)
lists 3 Nm as the gearbox's highest permitted torque. An estimated 0.4 Nm motor
at 184 mA, through 99.5:1 at 70 % efficiency, gives roughly 2.5 to 4 Nm when
blocked. This is an estimate, so measure before raising it. Settings stop at
300 mA.

The printed gears in the CAD draft were estimated for 3.3 Nm on the gearbox
shaft, with little or no margin if printed badly. That is another reason to
keep the limit low.

If the motor stalls in normal use, first lower `az.amax`.

## CAN

Off by default. `-DGUNGNIR_CAN=ON` adds it with can2040, on GP16 and GP17. The
frame ids, layout and 500 kbit/s in `core/can_frames.h` and `pico/can_link.c`
are placeholders until the radio case's protocol is decided. can2040 is GPLv3,
so a firmware file built with it must be shared under those terms.
