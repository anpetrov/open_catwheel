# Open Catwheel run detector

![cat running](docs/catwheel.gif)

A small device that detects cat excercise wheel turning, and publish MQTT message with number
of rotations. Uses Thread for communication, operates as Sleepy End Device. Battery operated,
long life on 3xAA (>1year).

## Hardware

A custom PCB around the **Minew ME54BS01 module (nRF54L15)** — the same
module as [open_catwheel_display](../open_catwheel_display) — battery-powered,
sitting next to the wheel base. There is no board definition in this repo:
the firmware is built for `nrf54l15dk/nrf54l15/cpuapp` and everything that
differs on the module is described in `app/app.overlay`.

![Board schematic](docs/schematic.svg)

Full-size: [docs/schematic.svg](docs/schematic.svg)
([PNG](docs/schematic.png)). Drawn from the soldered wiring in
`app/app.overlay` and the power path below; the HX711 pin names follow the
Avia datasheet (on-chip regulator unused: `VSUP = AVDD = DVDD`,
`VFB`/`XI`/`RATE` to AGND, bridge excited from `AVDD` so the measurement is
ratiometric).

### Power path

The board is deliberately minimal: a 3x AA pack (up to ~4.8 V), an
**MCP1702** 3.3 V LDO for the module / rotation sensor / load-switch input,
and a **TPS22929D** load switch that power-gates the HX711 *and its
load-cell bridge* from the 3.3 V rail (P1.05 drives its EN).

```
                     ┌──────────────────────┐ VIN
  3x AA pack ────────┤   MCP1702  3.3 V     ├──── 3.3 V ──┬──────── ME54BS01 VDD
  (Vbat ≤ ~4.8 V)    │   LDO, Iq ~1.6 uA    │             ├──────── LF21235TMR VDD
                     └──────────────────────┘             │  VIN
                                                ┌─────────┴────────┐
                                                │    TPS22929D     ├── V+ ── HX711
                                                │ EN=0: Iq ~0.1 uA │          + load-cell
                                                └────────▲─────────┘            bridge
                                                         │ EN
   (divider taps the RAW pack, not any rail)             │
  Vbat ── [R1 2.2M] ──┬── [R2 220k] ── GND               ├── P1.05  scale_power()
                      └── P1.11 / AIN4  (+100nF)         ├── P1.14 ────> HX711 SCK
                          -> battery mV x11              ├── P1.06 <───> HX711 DOUT
                                                         └── P1.04 <─── LF21235TMR OUT

  all blocks share the pack GND; ME54BS01 = nRF54L15 module
```

Measured power (PPK2 as the 4.5 V source, device idle/attached as Thread
MTD SED, scale rail off):

| Path | Current |
|------|---------|
| Whole board @ 4.5 V | **~110 µA** |
| ME54BS01 alone (rail hijacked, 3.3 V injected) | ~50 µA |
| battery divider 2.2M/220k @ 4.5 V | ~1.9 µA |
| MCP1702 quiescent | 1.6 µA typ |
| LF21235TMR | 1.5 µA |
| TPS22929D, EN = 0 | ~0.1 µA |

(A linear LDO draws its output current from the battery too, so "nRF at
3.3 V injected" and "nRF fed via the LDO from 4.5 V" are directly
comparable -- the difference is only the LDO's own quiescent current.)

**Open question: where do the remaining ~55 µA go?** Everything accounted
for on the board side sums to ~5 µA. Suspects, in order:

1. **Counterfeit/mislabeled LDO.** The marking reads MCP1702, but the
   pin-compatible MCP1700 idles at ~60 µA -- eerily the size of the whole
   discrepancy -- and counterfeits/mismarks of this exact pattern are a
   known thing. Decisive test: lift/inject and measure the LDO's own
   3.3 V-side current with everything else disconnected.
2. **Parked-state dependence of the rotation sensor (fixed in firmware).**
   The rotation input used to carry an internal pull-up; while the TMR
   parks its push-pull output LOW (magnet away -- the usual parked state)
   that pulls ~250 uA through the sensor. The 110 uA figure above was
   therefore taken with the output HIGH (or no wheel); in the field the
   average was worse. When re-measuring, take idle in BOTH parked states
   (magnet near / magnet away) and expect them to match now.
3. **EN / switch not fully off.** With EN = 0 the TPS22929 should read
   ~0.1 µA; if the board ever added a pull-up on EN it would fight the
   nRF's internal ~13 k pull-down on P1.05. Idle check: HX711 V+ must
   measure 0 V and P1.05/EN below 0.4 V.
4. Leaky bulk capacitors on the 4.5 V side (electrolytic/tantalum
   leakage is µA-scale at these sizes).

### Rotation detection

The wheel is a 'onefastcat' run-around: a running cat spins a ring inside a
base. To count rotations, one or more small magnets are mounted on the
*perimeter of the ring* (the part that rotates), and the magnetic sensor is
fixed on the base such that every magnet passes close to the sensor face as
the ring turns. Each passing magnet produces one pulse; rotations per motion
burst are what the device publishes as `distance`.

The sensor is a Littelfuse LF21235TMR — a TMR (tunneling magnetoresistance)
omnipolar switch with a push-pull output, Z-axis sensing, 17 G operate / 10 G
release points, and a 1.5 µA supply current that is constant whether a magnet
is near or not. It is wired to the rotation input (`rotation-gpios` in
`app/app.overlay`) with a GPIO interrupt and **no pull resistor** — the
push-pull output drives both states, and an internal pull-up would burn
~3.3 V / 13 kΩ ≈ 250 µA whenever the sensor parks its output LOW (the
magnet-away state, i.e. parked most of the time). The push-pull output and
the Schmitt-trigger hysteresis inside the part give clean edges with no
external components beyond a supply bypass capacitor.

A reed switch was *not* used, deliberately: its contact closure has to be
read through an external pull-up resistor, which draws continuous current for
exactly as long as a magnet is near — including the common case of a cat
parking the wheel with a magnet sitting over the sensor — on top of being a
mechanical part that needs contact-bounce handling. The TMR switch idles at a
fixed 1.5 µA and costs nothing to wait on, so the only thing the MCU does
during a cat's workout is count edges.

### Weight measurement

The load cell is bolted to the **base** of the wheel -- the platform the
spinning ring and the cat rest on -- so the cat's weight passes through
it: a cat on the wheel flexes the base and unbalances the cell's
Wheatstone bridge by a few millivolts, and that is the published
`weight`. The bridge is read by an HX711 24-bit ADC (`avia,hx711`
driver). The HX711 and the load-cell bridge are power-gated by
a GPIO (`hx711_power-gpios`) and are dead except during a measurement: the
scale is powered up, read (one conversion), and powered down again once
the wheel has been still for 3 seconds. Tare is a 5-sample average and
runs automatically: 10 s after boot, then hourly to correct load-cell
drift. Each auto tare re-zeros only when the scale reads light (empty,
plus accumulated drift); a read above 2 kg means the cat is on the wheel
and the tare is left alone. A persisted tare is restored at boot, so a
restart never re-zeros under load, and `scale tare` from the shell
re-zeros unconditionally on demand. Tare and rotation counts are
persisted across reboots in the settings storage partition (ZMS on
RRAM); the persisted tare is only rewritten when it moves by ~1 g
(~50 raw counts) or more, so the hourly drift correction does not churn
the log.

### Battery

The device runs from 3x AA (up to ~4.8 V fresh), above the nRF54L15 pin and
SAADC limits, so battery voltage is measured through an external divider
into P1.11 / SAADC AIN4 (`channel@0` in `app/app.overlay`; the nRF54L15 has
no internal VDD input, unlike the nRF52 this port came from):

```
3xAA + --[R1 2.2M]-- P1.11 --[R2 220k]-- GND
                         +---||---+   (C 100nF, at the pin)
```

2.2M/220k gives an exact 1/11 ratio (2.2M = 10 x 220k), so the pin sees
<= 0.44 V at 4.8 V, sampled at gain 1 against the 0.9 V internal reference,
and the chain drains <= 2 uA -- the tap is on the raw pack, not the switched
rail (the TPS22929 switches the MCP1702's regulated 3.3 V, which says
nothing about the cells). A 100 nF reservoir across R2 is recommended but not
mandatory here: R1||R2 = 200k already settles within the SADC's 40 us
acquisition ceiling, and the cap mainly pre-stiffens the node and filters
divider noise.
`battery_level()` multiplies the pin millivolts by
`BATTERY_DIVIDER_X100` (1100 = x11.00); the result is published as the
`voltage` field (battery millivolts, e.g. `{"distance": 512, "weight": 3820,
"voltage": 4180}`) of the MQTT payload and logged at boot; `main.c` lists
alternate R1/R2 pairs and their constants.

Use 1 % thin-film resistors; the ratio sets the absolute accuracy.

### Pins

All from `app/app.overlay` -- soldered wiring of the ME54BS01 board:

| Signal | DT handle | Pin |
|--------|-----------|-----|
| LF21235TMR output (rotation input, no pull, rising-edge interrupt) | `zephyr,user rotation-gpios` | P1.04 |
| HX711 / load-cell power enable (load switch) | `zephyr,user hx711_power-gpios` | P1.05 |
| HX711 SCK | `hx711 sck-gpios` | P1.14 |
| HX711 DOUT | `hx711 dout-gpios` | P1.06 |
| Battery divider (2.2M/220k, 1/11) | `zephyr,user io-channels` → SAADC ch0 | AIN4 (P1.11) |

P1.04..P1.07 are the DK `uart20` console pads, so the serial console,
serial shell and UART log backend are all off (`CONFIG_SERIAL=n` +
`&uart20` disabled) -- they would fight the sensors for the pads via
`pinctrl`. Debug output instead goes over SEGGER RTT (shell backend, not
the console) and the network log backend (TCP), the interactive shell is
telnet over Thread; the LF clock on the nRF54L15 runs from the internal
RC oscillator, as in open_catwheel_display -- no 32 kHz crystal is
assumed.

### Sister project: open_catwheel_display

This device only publishes numbers; the glanceable half of the pair is
[open_catwheel_display](../open_catwheel_display) -- the same Minew
ME54BS01 module, on an e-paper panel (IL3895 / SSD16xx fork), running on
3x AAA with a multi-year battery budget of its own. It subscribes to
`homeassistant/sensor/catwheel/display`, which Home Assistant
repopulates from the `catwheel/state` payloads published above, and
renders the current status on e-paper: each cat's average weight and
step/distance counts.

It is mounted next to the wheel on purpose: that is the at-a-glance view
of the cats' workouts -- weight and steps on e-paper beside the wheel,
instead of walking over to the HA panel or waking a tablet.

## building
From the west workspace root (the folder containing `.west/`):
```
west build -b nrf54l15dk/nrf54l15/cpuapp open_catwheel/app -d open_catwheel/build
```
This builds with sysbuild, which also builds the MCUboot bootloader image
(configured via `app/sysbuild.conf`; flash partitions come from the
Partition Manager defaults for the nrf54l15dk).

### Required zephyr-tree patch

`patches/0001-shell_telnet-retry-EAGAIN-on-blocking-send.patch` fixes the
telnet shell dropping the session (`Failed to send 105` / `Error -105,
shutting down`) whenever the TCP send window briefly fills -- normal,
transient backpressure on a lossy 6LoWPAN link behind a SED parent. The
kernel's `net_tcp_queue()` explicitly asks senders to retry later, but
Zephyr's `shell_telnet.c` treats the EAGAIN as fatal. The patch retries
the blocking send for up to ~5 s. Apply after any `west update` wipes it:
```
git -C zephyr apply open_catwheel/patches/0001-shell_telnet-retry-EAGAIN-on-blocking-send.patch
```
(Together with `CONFIG_NET_PKT_TX_COUNT=32` / `CONFIG_NET_BUF_TX_COUNT=32`
in `prj.conf`, which make the stalls themselves rarer.)

## flashing
```
west flash -d open_catwheel/build
```

## Setting with Home Assistant

The sensor publishes number of detections on `homeassistant/sensor/catwheel/state` topic.
HA can auto-create mqtt sensors, so the following example configuration can be used:

```
  mosquitto_pub -r -h MQTT_SERVER_IP -p 1883 -t "homeassistant/sensor/catwheelD/config" -f
  {
    "device_class":"distance",
    "state_topic":"homeassistant/sensor/catwheel/state",
    "unit_of_measurement":"m",
    "value_template":"{{ value_json.distance}}",
    "unique_id":"cat_wheel_01",
    "device":{
       "identifiers":[
           "cat_wheel_01"
       ],
       "name":"cat wheel"
    }
 }

```
Also, separate sensor for weight:
```
  mosquitto_pub -r -h MQTT_SERVER_IP -p 1883 -t "homeassistant/sensor/catwheelW/config" -f f1
  {
    "device_class":"weight",
    "state_topic":"homeassistant/sensor/catwheel/state",
    "unit_of_measurement":"g",
    "value_template":"{{ value_json.weight}}",
    "unique_id":"cat_wheel_02",
    "device":{
       "identifiers":[
           "cat_wheel_01"
       ],
       "name":"cat wheel"
    }
}
```

And battery voltage (`voltage` is raw battery millivolts):
```
  mosquitto_pub -r -h MQTT_SERVER_IP -p 1883 -t "homeassistant/sensor/catwheelB/config" -f
  {
    "device_class":"voltage",
    "state_topic":"homeassistant/sensor/catwheel/state",
    "unit_of_measurement":"mV",
    "value_template":"{{ value_json.voltage }}",
    "unique_id":"cat_wheel_03",
    "device":{
       "identifiers":[
           "cat_wheel_01"
       ],
       "name":"cat wheel"
    }
}
```

## OTA

To update:
```
~/go/bin/mcumgr --conntype udp --connstring=[fdde:ad00:beef::4]:1337 image upload ./foo.bin
```
Then confirm:

```
~/go/bin/mcumgr --conntype udp --connstring=[fdde:ad00:beef::4]:1337 image confirm 46ee8dd9107a71aaf828c3a8030e247ad387d993999aa93a1b4af5411466c8c4
```

Finally, reset:

```
~/go/bin/mcumgr --conntype udp --connstring=[fdde:ad00:beef::4]:1337 reset
```
