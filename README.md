# CAN-controlled RC car: 18-449/649 final (Team 6)

Three zones on one PCB ("VROOM VROOM GO FAST"), talking over two redundant CAN buses:
N1 cockpit on the Raspberry Pi, N2 steering on the front STM32 (IC10), N3 drivetrain on the rear STM32 (IC4).

```
common/can_msg.h     message catalog, CTRL encode/decode, dedup (shared by Pi and STM32)
stm32/               one Zephyr app for both STM32s; -DZONE picks front (N2) or rear (N3)
  board.dtsi         PCB setup shared by both zones (clock, SPI2 + MCP2515s, console, watchdog)
  front.overlay      IC10 pins
  rear.overlay       IC4 pins
  src/               zone code (front.c = servo, rear.c = L298 motors)
pi/cockpit.c         N1 cockpit zone
pi/setup.sh          bring up can0/can1 (config.txt lines are in the comments)
pi/check_bus.py      records both buses, checks every ID's period and seq counter
proxy/               Windows wheel proxy
west-manifest/       pins Zephyr v4.4.0
```

## Build and flash the STM32s

From your Zephyr workspace (with the venv active), pointing at this repo's `stm32` folder:
```
west build -p always -b nucleo_f401re -d build-rear  <repo>/stm32 -- -DZONE=rear
west flash -d build-rear
west build -p always -b nucleo_f401re -d build-front <repo>/stm32 -- -DZONE=front
west flash -d build-front
```
The board target is `nucleo_f401re` (same chip); `board.dtsi` turns it into our PCB.

**Programmer:** a Nucleo-F401RE's ST-LINK with both **CN2 jumpers removed**. Nucleo CN4 pins 1-5 go to
**JP4** (rear) or **JP14** (front), same order (3V3, CLK, GND, DIO, RST). Power the board on 12 V
first, then plug in the Nucleo's USB. With two Nucleos plugged in, pick one with
`west flash -d build-rear --dev-id <ST-LINK serial>` (`STM32_Programmer_CLI -l` lists them).

**Console:** `printk` goes to USART1 on the EXP pads A9 (TX) / A10 (RX), 115200 baud, if you
hook up a USB-serial adapter. Nothing else needs it.

## Pi and laptop

```
./pi/setup.sh
sudo apt install liblgpio-dev     # once
gcc -O2 -Wall -o pi/cockpit pi/cockpit.c -lpthread -llgpio
sudo ./pi/cockpit
```
Laptop over Ethernet (laptop 192.168.50.1/24, Pi 192.168.50.2/24, no gateway): `cd proxy && python proxy_gui.py`.

## Message catalog (handout template)

| ID | Name | From | Period | Payload (byte 0 = seq low nibble + flags) |
|---|---|---|---|---|
| 0x010 | CTRL | N1 | every UDP update, 20 ms | b1-2 steer int16 LE (deg), b3 throttle %, b4 brake %, b5 buttons, b6 CRC-8 of b1..b5 |
| 0x020 | FAULT | any | on error entry | b1 failing zone, b2 reason (1 HB lost, 2 bad CTRL, 3 test button, 4 CTRL/UDP lost, 5 motor open/overload, 6 low battery), b3 sender |
| 0x100/101/102 | HB_N1/N2/N3 | each zone | 20 ms | b1 state (0 normal, 1 error), b2 bit0 bus A degraded, bit1 bus B degraded |
| 0x200 | BLINK | N1 | on change + every 500 ms | b1 off/L/R/hazard, b2 phase (1 = lamps on) |
| 0x300 | FORCE | N2 | 50 ms | b1 int8 force -100..100 from servo load |

All DLC 8, sent on both buses back to back, seq bumped once per message.

## Team-defined values

| Value | Range |
|---|---|
| steer | -450..450 deg |
| throttle, brake | 0..100 % |
| buttons | bit0 left, bit1 right, bit2 test; bits 3-7 must be 0 |
| CTRL CRC-8 | poly 0x07 over bytes 1..5 |

Anything outside these puts the receiving zone in error for 1 s and sends FAULT.
Wheel button Y on the Pi sends one out-of-range CTRL (bad-input demo).

All the tunable numbers below live in `stm32/src/zone.h`.

| What | Value | Notes |
|---|---|---|
| Steering map | -450..450 deg -> 1.0..2.0 ms servo pulse | linear, monotonic |
| Force | (servo mA - idle mA) * 100 / 400, sign opposes the steering | idle = quietest 50 ms window in the first 200 ms; flip `FORCE_SIGN` if it pushes the wrong way |
| Servo current | 50 mOhm shunt, INA180A1 (x20): 1 mV at the ADC = 1 mA | RC 1k / 0.47 uF (~340 Hz), 10-sample average per 50 ms send |
| Throttle -> speed | target = throttle % of `ENC_MAX_EPS` (encoder edges/s, average of both wheels) | **calibrate**: drive at full throttle, count edges/s, set `ENC_MAX_EPS` |
| Speed loop | duty = throttle (feed-forward) + 0.5 x error + 0.05 x integral, 10 ms, capped at 90 % | error in % of top speed |
| Stuck wheel | commanded to move, no encoder edges for 200 ms: +2 % duty per 10 ms up to 100 % | clears on the first edge |
| Motor current | ACS712-05B, 168 mV/A at the ADC after the divider, zero taken at power-up (motors braked) | |
| Overload | over 3 A for 50 ms: OVERLOAD test point high, FAULT 5, error | |
| Open motor | at least 30 % duty for 300 ms with under 50 mA: FAULT 5, error | with motors unplugged, throttle trips this on purpose |
| Battery cutoff | VBAT under 9.0 V for 100 ms: FAULT 6, error until above 9.5 V | VBAT_SENSE = VBAT / 4 |
| Fault hold | the zone stays in error 1 s after a motor or battery fault stops being reported | |
| Brake lights | on whenever N3 brakes (pedal or error) | PA8, LED29-32 |

## Design decisions

- **Dedup:** one entry per ID holding the last accepted seq and the buses it arrived on. The same seq from the other bus is the duplicate copy; the same seq again on the same bus is a new frame (counter wrapped).
- **Liveness:** a zone is alive if its heartbeat arrived on either bus in the last 65 ms (3 missed + margin). A bus is degraded (DEG LED) if no frame from any other zone arrived on it in 45 ms, so DEG comes on within 60 ms of a pull.
- **Error state:** power up in error. Leave only with both other zones' heartbeats seen and a valid CTRL received since the error began. Enter on test button (single press; double press clears), out-of-range CTRL, a zone missing on both buses, or no CTRL for 250 ms. The Pi also fails itself (stops its heartbeat, sends FAULT reason 4) if no wheel update arrives for 100 ms, and recovers when the stream resumes. In error N3 brakes and both STM32s flash hazards (following the cockpit's BLINK phase when it sends hazard, otherwise locally).
- **Test button:** on-board S4 (rear) / S8 (front) on each STM32, wheel button B on the Pi. A zone in self-test stops its heartbeat, which is how the others detect it.
- **Relay:** both STM32s relay, forward-on-detect: a frame from zone Z arriving on one bus is copied to the other when Z's own heartbeat has been missing there for 30 ms (one missed heartbeat, well under the 65 ms failure threshold). N2 relays in checkoff cases 1-2, N3 in cases 3-4; the Pi never relays. A forwarded copy sets FLAG_RELAYED (byte 0, 0x10) and is never forwarded again, and the relay decision counts only heartbeats heard directly, so two relays can't loop or switch each other off. Receivers drop a relayed copy as a duplicate if the direct copy also arrived.
- **Priorities (Zephyr, lower = higher):** MCP2515 driver 2, RELAY 3, CAN_RX dispatch 4, DRIVE/STEER/BLINK 5, TEST_BTN/PID 6, HB_TX/HB_MON 7, FORCE_TX 8 (samples every 5 ms, sends every 50 ms).
- **Encoders:** one channel (A) per wheel on a GPIO interrupt, both edges. Forward-only driving doesn't need direction, and the left B channel (PB5) can't interrupt because PB5 shares EXTI line 5 with the test button.
- **Pi:** runs SCHED_FIFO priority 40 (below the kernel CAN irq threads) with locked memory (needs sudo). Bus A/B are picked by chip select (CE0/CE1), not by can0/can1 name. A bus the Pi hears nobody on is only probed every 100 ms.
- **Watchdog:** IWDG on each STM32, 100 ms, fed by HB_MON.

## Board pin map (from the PCB netlist)

| Function | Rear N3 (IC4) | Front N2 (IC10) |
|---|---|---|
| SPI2 SCK / MISO / MOSI | PB13 / PB14 / PB15 | PB13 / PB14 / PB15 |
| CAN A CS / INT | PC10 / PC11 | PA6 / PB10 |
| CAN B CS / INT | PC7 / PC8 | PB3 / PB7 |
| Blinker left / right | RL PB3 / RR PA2 | FL PC0 / FR PB9 |
| ERR LED | PA4 | PA11 |
| STATUS LED (on in normal operation) | PC5 | PA12 |
| OVERLOAD test point | PA6 (JP2 pin 5) | - |
| Brake lights (LED29-32, on while braking) | PA8 | - |
| Test button (pull-up, pressed = low) | S4, PA5 | S8, PA15 |
| Servo | - | PA0 (TIM2 CH1), header JP17 |
| L298 left motor | ENA PB8 (TIM4 CH3), IN1 PB6, IN2 PB7 | - |
| L298 right motor | ENB PB9 (TIM4 CH4), IN3 PC2, IN4 PC3 | - |
| Encoders (A used) | right PA0 (B PA1), left PB4 (B PB5) | - |
| ADC1 | ISNS_L PC0 (IN10), ISNS_R PA3 (IN3), VBAT_SENSE PC1 (IN11) | ISNS_SERVO PC1 (IN11) |
| HSE crystal | 16 MHz on PH0/PH1 | 16 MHz on PH0/PH1 |

Pi (J4 header, BCM): bus A CE0 / INT GPIO25, bus B CE1 / INT GPIO24. Test points UDP_RX 20,
CMD_TX 16, CAN_TX_A 13, CAN_TX_B 12, DEG_A 6, DEG_B 5, STATUS 26 (on in normal operation), ERR 19
(on in error); also on the board but unused by the code: CAN_RX_A 22, CAN_RX_B 17, button 21.

## Test headers

| Header | Pins (1 to last) |
|---|---|
| JP1 rear | GND, GND, CAN_RX_A, CAN_RX_B, CAN_TX_A, CAN_TX_B, DEG_A, DEG_B, PWM_SET, ENA, IN1, RL, RR |
| JP2 rear | GND, GND, ERR, BTN, OVERLOAD, ENB, STATUS |
| JP10 front | GND, GND, CAN_RX_A, CAN_RX_B, CAN_TX_A, CAN_TX_B, DEG_A, DEG_B, SRV, FL, FR, RELAY_TX, ERR |
| JP12 front | GND, GND, BTN, STATUS |
| JP20 Pi | GND, GND, UDP_RX, CMD_TX, CAN_TX_A, CAN_TX_B, DEG_A, DEG_B, CAN_RX_A, CAN_RX_B |
| JP21 Pi | GND, GND, BTN, STATUS, ERR |

CAN_RX, CAN_TX and RELAY_TX are high for the duration of the work, so the pulse width is the WCET sample.

## Board notes (learned the hard way)

- **The two STM32s face opposite ways.** With the front of the car at the top, IC4's (rear) text reads
  the right way up (pin 1 bottom-left) and IC10's (front) reads upside down (pin 1 top-right).
  A backwards IC4 still powers up but drives the RR line to 3.3 V and won't program.
- **LED5 and LED10** (rear status/error): cathode on the left.
- **No HSE bypass:** the nucleo board file expects 8 MHz from the ST-LINK; we have a 16 MHz crystal.
  With the wrong setting the chip hangs at boot waiting for its clock.
- **PA2 is the rear-right blinker**, which the nucleo files use for the USART2 console, so USART2 is off.
- If a rear wheel spins backwards, swap that motor's two IN pins in `rear.overlay`.
