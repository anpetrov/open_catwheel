# Open Catwheel run detector

Detect 'onefastcat' wheel turning, and publish MQTT message with number of rotations.
Uses Thread for communication, operates as Sleepy End Device. Consumes 30uA in sleep mode,
with 1 sec poll interval.

## Hardware

A custom PCB built around the EBYTE E73-TBB module (nRF52840), battery-powered,
sitting next to the wheel base. The firmware never sleeps deeper than the nRF52
System ON idle: rotation events must wake it instantly, so the LF clock and
GPIOTE stay alive.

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
is near or not. It is wired to P0.05 with the internal pull-up and a GPIO
interrupt; the push-pull output and the Schmitt-trigger hysteresis inside the
part give clean edges with no external components beyond a supply bypass
capacitor.

A reed switch was *not* used, deliberately: its contact closure has to be
read through an external pull-up resistor, which draws continuous current for
exactly as long as a magnet is near — including the common case of a cat
parking the wheel with a magnet sitting over the sensor — on top of being a
mechanical part that needs contact-bounce handling. The TMR switch idles at a
fixed 1.5 µA and costs nothing to wait on, so the only thing the MCU does
during a cat's workout is count edges.

### Weight measurement

A load cell under the wheel base is read by an HX711 24-bit ADC
(`avia,hx711` driver). The HX711 and the load-cell bridge are power-gated by a
GPIO (P1.11) and are dead except during a measurement: the scale is powered
up, tared (5-sample average), and read once the wheel has been still for 3
seconds, then powered down again. The wheel auto-tares 10 s after boot
(assuming an empty wheel) and hourly; tare and rotation counts are persisted
across reboots in the NVS settings partition.

### Battery

Battery voltage is measured with the nRF52 SAADC on the internal VDD/5
divider (no external divider draws anything); it is read on every published
event and written to the log. On boot the firmware also programs the GPIO
supply (UICR REGOUT0) to 3.3 V so the sensor and the HX711 run at their
nominal voltage.

### Pins

| Pin | Function |
|-----|----------|
| P0.05 | LF21235TMR output (rotation input, pull-up, edge interrupt) |
| P1.11 | HX711 / load-cell power enable |
| P0.30 | HX711 SCK |
| P0.03 | HX711 DOUT |
| P0.06 / P0.08 | UART0 TX/RX (declared in DT; serial is disabled in the defconfig) |
| SAADC ch0 | battery voltage (VDD/5) |

The E73 module has no 32 kHz crystal, so the low-frequency clock runs from the
internal RC oscillator with periodic calibration (see
`boards/vendor/ebyte_e73_custom_nrf52840_defconfig`) — this is what makes the
1 s SED poll interval accurate enough. Debug output goes to RTT, not UART.

## building
From the west workspace root (the folder containing `.west/`):
```
west build -b ebyte_e73_custom/nrf52840 open_catwheel/app -d open_catwheel/build
```
This builds with sysbuild, which also builds the MCUboot bootloader image
(configured via `app/sysbuild.conf` and the flash partitions in
`boards/vendor/ebyte_e73_custom_nrf52840.dts`).

## flashing
```
west flash -d open_catwheel/build --runner pyocd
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
