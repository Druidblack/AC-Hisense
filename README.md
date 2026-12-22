# ESPHome component for AC manufactured by Hisense (RS-485 interface) Replacement of the AEH-W4G1, W4G2 module and others.

<img width="600" height="832" alt="1" src="https://github.com/user-attachments/assets/d6eaaa42-0256-4919-adac-d81741b7d802" />
<img width="591" height="829" alt="11" src="https://github.com/user-attachments/assets/1372d4d7-ebd6-4e26-86b3-24a78268c279" />

This custom component provides full climate control for air conditioners manufactured by Hisense and its OEM brands (Ballu, etc.) that use the RS-485 protocol. It has been tested on:

❄️ **Hisense CITY DC Inverter AS-13UW4RYRCM04G/04W** 

❄️ **Hisense SILVER CRYSTAL SUPER DC Inverter AS-13UW4RVETG01**

❄️ **Newtek NT-77HSDC12**

❄️ **Ballu iGreen Pro DC BSAGI-07HN8, BSAGI-12HN8**  

❄️  **Ballu iGreen Pro DC BSAGI-18HN8_V4**

❄️  **Ballu Platinum DC BSEI-09HN8_V3**

❄️  **Hisense Free Match Multi Split 4AMW81U4RJC**

❄️  **Olmo Premion OSH-12FWH**

❄️  **Hisense Energy Pro QH35XV0AG**

and should work with many other models.

The component exposes a standard Home Assistant Climate entity, along with a set of optional sensors and switches to access all advanced features of the AC (turbo, eco, quiet, sleep, swing, LED, iFeel (temperature from any sensor from the home assistant) etc.).

## Hardware requirements

-   An ESP32 board
-   An RS-485 transceiver (e.g., MAX485) connected to UART pins
-   Wiring:  
    \- A (RS-485) → A of transceiver  
    \- B (RS-485) → B of transceiver  
    \- Transceiver's RXD to ESP RX pin (e.g., GPIO16)  
    \- Transceiver's TXD to ESP TX pin (e.g., GPIO17)  
    \- **direct connection (not cross-connection)**  
    \- Power (3.3V or 5V depending on module) and GND

> ⚠️ The AC uses 5V logic levels on its RS‑485 port. Make sure your transceiver is 3.3V‑tolerant if you power the ESP from 3.3V.

Transceivers with automatic direction switching (TXD/RXD only) need no extra wiring. A bare MAX485 (DI/DE/RE/RO pins) needs the driver enabled while transmitting: wire DE and RE together to one GPIO and set `flow_control_pin`, or keep them separate and set `de_pin` and `re_pin`. The component drives the pin(s) HIGH for the duration of each frame and LOW otherwise.

```yaml
climate:
  - platform: ac_hi
    # ...
    flow_control_pin: GPIO21   # DE + RE bridged
    # or: de_pin: GPIO21 / re_pin: GPIO17
```

<img width="1055" height="1053" alt="image" src="https://github.com/user-attachments/assets/933c420f-395c-4ee8-a7df-6d1056cbf31e" />


## Installation

## Example configuration

A configuration with all optional sensors and switches:

```yaml
esphome:
  name: hisense-ac-lodgy
  friendly_name: hisense_ac_lodgy

esp32:
  board: esp32-c3-devkitm-1
  framework:
    type: esp-idf
    advanced:
      flash_chip: generic

# Enable logging
logger:
  level: DEBUG
  baud_rate: 0
# Enable Home Assistant API
api:
  encryption:
    key: "dv5+rkTEaSrRYK2qyfKW1bVp3Qgx/StqR7x9000c1og"

ota:
  - platform: esphome
    encryption:

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password

  # Enable fallback hotspot (captive portal) in case wifi connection fails
  ap:
    ssid: "Hisense-Ac-Lodgy"
    password: "T5UGzxgtwL5S"

captive_portal:

uart:
  id: ac_uart
  tx_pin: 21
  rx_pin: 20
  baud_rate: 9600
  stop_bits: 1

external_components:
  - source: github://Druidblack/AC-Hi
    refresh: 30s

#external_components:
#  - source:
#      type: local
#      path: ./components
#    components: [ac_hi]

climate:
  - platform: ac_hi
    name: "Hisense AC"
    id: hisense_ac
    uart_id: ac_uart
    update_interval: 2s
    enable_presets: true
    enable_humidity: false # set to true if humidity measurement is supported
# enabled by default
#   adaptive_startup: true    # Adaptive RS-485 initialization
#   ack_state_sync: true    # Accelerated state synchronization via response 0x65
#   supports_vertical_swing: true # false disabling vertical swing
#   supports_horizontal_swing: true # false disabling horizontal swing

# For models that support 4D Auto Swing and HI-NANO

#    vertical_vane_position:
#     name: "AC Vertical Swing"

#    horizontal_vane_position:
#     name: "AC Horizontal Swing"

#    hi_nano_switch:
#     name: "AC Hi-Nano"

# for ifeel to work

    ifeel_mqtt_topic: hisense_ac_lodgy/ir/kelon168/tx
    ifeel_mqtt_payload: hex
    ifeel_mqtt_qos: 0
    ifeel_mqtt_retain: false

# for calculating power consumption
    power:
      name: "Power"
      id: ac_power
      filters:
        - heartbeat: 30s
    voltage:
      name: "Voltage"
    current:
      name: "Current (raw)"

time:
  - platform: homeassistant

# for ifeel to work

mqtt:
  broker: 192.168.1.71
  username: admin
  password: admin

  discovery: false
  discover_ip: false
  discovery_retain: false

  topic_prefix: null

  log_topic: null

  birth_message:
  will_message:
  shutdown_message:

# for ifeel to work

sensor:
  - platform: homeassistant
    id: room_temperature_for_ifeel
    entity_id: sensor.ble_temperature_a4c13836c60e # thermometer from the home assistant
    internal: true

  - platform: total_daily_energy
    name: "Energy Daily"
    power_id: ac_power
    method: trapezoid
    unit_of_measurement: kWh
    device_class: energy
    state_class: total_increasing
    accuracy_decimals: 3
    filters:
      - multiply: 0.001 

switch:
  - platform: template
    id: hisense_ifeel_enabled
    name: "Hisense iFeel"
    optimistic: true
    restore_mode: RESTORE_DEFAULT_OFF
    turn_on_action:
      - ac_hi.ifeel:
          id: hisense_ac
          temperature: !lambda "return id(room_temperature_for_ifeel).state;"
          enabled: true
    turn_off_action:
      - ac_hi.ifeel:
          id: hisense_ac
          temperature: 0
          enabled: false

interval:
  - interval: 2min
    then:
      - if:
          condition:
            switch.is_on: hisense_ifeel_enabled
          then:
            - ac_hi.ifeel:
                id: hisense_ac
                temperature: !lambda "return id(room_temperature_for_ifeel).state;"
                enabled: true


```
   
configuration for the IR transmitter   
```yaml

external_components:
  - source: github://Druidblack/AC-iFeel@main
    components: [ kelon168_mqtt_ir ]
    refresh: 30s

mqtt:
  broker: 192.168.1.71
  username: admin
  password: admin

  discovery: false
  discover_ip: false
  discovery_retain: false
  topic_prefix: null
  log_topic: null
  birth_message:
  will_message:
  shutdown_message:

kelon168_mqtt_ir:
  transmitter_id: ir_tx
  topic: hisense_ac_lodgy/ir/kelon168/tx
  qos: 0
  send_times: 1

```
For flashing the native module (AEH-W4G1)
```yaml
  id: ac_uart
  tx_pin: 20
  rx_pin: 
    number: 21
    inverted: true
  baud_rate: 9600
```

[AEH-W4G2 flashing](https://github.com/pio2398/W4G2/blob/main/docs/install_on_w4g2/instalation.md)

<img width="960" height="1280" alt="photo_2026-10-30_19-50-04" src="https://github.com/user-attachments/assets/5fc01a11-bf6a-4312-8350-3a5f02ff8b01" />

For flashing the native module (AEH-W4G2)

```yaml
# Board: Generic - RTL8710BN (2M/468k)
# Definition: definitions/boards/generic-rtl8710bn-2mb-468k/manifest.yaml

esphome:
  name: ac-bedroom
  friendly_name: AC Bedroom
  platformio_options:
    platform_packages:
      - framework-arduino-api @ https://github.com/hn/ArduinoCore-API#RingBufferFix

rtl87xx:
  board: generic-rtl8710bn-2mb-468k
  framework:
    version: 0.0.0
    source: https://github.com/libretiny-eu/libretiny.git#v1.11.0

logger:
  # level: DEBUG
  baud_rate: 0

api:
  encryption:
    key: ""

ota:
  - platform: esphome

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  ap:
    ssid: AC Bedroom Fallback Hotspot
    password: ""

external_components:
  - source: github://Druidblack/AC-Hisense@main
    components: [ac_hi]
    refresh: 30s

uart:
  id: ac_uart
  tx_pin: GPIO23
  rx_pin: GPIO18
  baud_rate: 9600

climate:
  - platform: ac_hi
    id: hisense_ac
    name: "Hisense AC"
    uart_id: ac_uart
    flow_control_pin: GPIO14
    update_interval: 2s
    enable_presets: true
    enable_humidity: false
```


## Entities provided
<img width="412" height="411" alt="22" src="https://github.com/user-attachments/assets/8fad5a88-fb8d-411f-b24c-99a231ceedea" />
<img width="277" height="952" alt="2" src="https://github.com/user-attachments/assets/966420c5-864d-4781-aad5-31595a1a0833" />
<img width="425" height="709" alt="3" src="https://github.com/user-attachments/assets/ea6627f0-071d-4b82-b2b6-72e0b8f64186" />
<img width="1000" height="402" alt="image" src="https://github.com/user-attachments/assets/5cf4fb46-c9da-45c2-8ab4-5f75a21d4a61" />



### Climate (`climate`)

-   Modes: `OFF`, `COOL`, `HEAT`, `DRY`, `FAN_ONLY` (auto mode is not supported by the AC, auto mode is implemented by enabling smart mode)
-   Fan speeds: `AUTO`, `QUIET`, `LOW`, `MEDIUM`, `HIGH`, `TURBO`
-   Swing modes: `OFF`, `VERTICAL`, `HORIZONTAL`, `BOTH`
-   Presets (if `enable_presets: true`): `ECO`, `BOOST` (turbo), `SLEEP`, `QUIET`, `+8 °C`
-   Target temperature range: 16–30°C in steps of 1°C
-   Current temperature is read from the AC and displayed

### Sleep programs

The `SLEEP` preset activates one of four pre-programmed temperature adjustment curves built into the indoor unit. The AC automatically adjusts the target temperature and reduces fan speed overnight. Sleep ends automatically after ~8 hours.

In **cooling mode**, the programs behave as follows (offsets relative to your set temperature):

| Program | Temperature curve (cooling) |
|---------|-------------|
| Sleep 1 — Hold | +2°C over the first 2 hours, then holds |
| Sleep 2 — Standard | +2°C over 2 hours, then drops back: −1°C at ~6h, −1°C at ~7h |
| Sleep 3 — Wake Cool | +1°C after 1h, +2°C after 2h, then drops: −2°C at ~6h, −1°C at ~7h |
| Sleep 4 — Steady | Maintains your set temperature all night (no curve) |

Hisense describes these as targeting different comfort preferences (Sleep 2 is the default). Sleep 4 is effectively "fixed temperature + quiet fan."

> **Note:** Exact curves may vary by model. The above is documented in Hisense service manuals ([source](https://hisense.es/wp-content/uploads/2017/08/manual-AST-24UW4SDBTG10-1.pdf)).

**How it works:**
- Selecting `SLEEP` preset in HA sends the chosen program code to the AC
- The AC takes over fan speed (drops to quiet) and adjusts the setpoint according to the program's built-in curve
- After ~8 hours the AC returns to normal operation
- The `Sleep Program` select entity picks which program is used the next time you activate Sleep
- The `sleep_stage` sensor reports the currently active program (0 = off, 1–4 = active program)


### Sensors (optional)

Most sensors publish raw values received from the AC:

| Sensor | Description |
| --- | --- |
| `set_temperature` | Target temperature setpoint (°C) |
| `room_temperature` | Current indoor temperature (°C) |
| `outdoor_temperature` | Outdoor air temperature (°C, signed) |
| `outdoor_condenser_temperature` | Outdoor condenser temperature (°C, signed) |
| `pipe_temperature` | Indoor pipe temperature (°C) |
| `wind` | Raw fan speed code (0–18) |
| `sleep_stage` | Sleep stage code (0–4) |
| `mode_code` | AC mode code (0–3) |
| `quiet` | Quiet mode active (binary) |
| `turbo` | Turbo mode active (binary) |
| `economy` | Eco mode active (binary) |
| `swing_up_down` | Vertical swing active (binary) |
| `swing_left_right` | Horizontal swing active (binary) |
| `compressor_frequency_set` | Target compressor frequency (Hz) |
| `compressor_frequency` | Actual compressor frequency (Hz) |
| `compressor_exhaust_temperature` | Compressor Exhaust Temperature (°C) |
| `power_status` | Text sensor showing "ON" or "OFF" |

### Switches (optional)

-   `led_switch`: Controls the indoor unit’s LED backlight.
-   `command_sound` : Command reception sound control.

## How it works

The component communicates with the AC via a simple request/response protocol over RS‑485.

-   **Polling:** Every `update_interval` (default 1s) a short status query (command `0x66`) is sent.
-   **Write commands:** When you change a setting through Home Assistant, the component accumulates changes for 200 ms (debounce) and then sends a full state write (command `0x65`) with a correctly calculated CRC.
-   **Convergence logic:** While HA has priority, the component continues to enforce the desired state until the AC confirms it (by sending a status frame that matches the desired signature). After convergence, remote changes (e.g., from the IR remote) are again accepted and reflected in HA.
-   **CRC validation:** All incoming frames are checked for CRC correctness; invalid frames are discarded.
-   **Write lock timeout:** If the AC does not acknowledge a write within 5 seconds, the lock is released to avoid permanent blocking.

## Acknowledgements

We would like to thank the following people for their contributions to reverse engineering the protocol and developing this solution:

- **vins.vins** ([4pda.to forum post](https://4pda.to/forum/index.php?showtopic=1076299&st=200#entry131868776)) – for initial protocol research and sharing findings.
- **straga** ([GitHub](https://github.com/straga/scrivo_project/tree/master/project/ac_xm_hisense_control)) – for providing additional protocol details and wiring diagram.
- **artshevchenko** ([GitHub](https://github.com/artshevchenko/AC-Hi)) - the source component for ESPHome.
- **adipierro** ([GitHub](https://github.com/adipierro/esphome-hisense-kelon-ir) - IR component for AC hisense control.

If you have contributed to the reverse engineering effort or improved the component, feel free to add your name here via a pull request!

## Protocol specification (reverse engineered)

This section documents the RS‑485 protocol used by Hisense/Ballu ACs. It may be useful for understanding the implementation or for adapting it to other models.

### Frame format

All frames start with header `0xF4 0xF5` and end with tail `0xF4 0xFB`. The length of the frame is variable and is given by `frame[4] + 9` bytes.

| Byte offset | Description |
| --- | --- |
| 0 | 0xF4 (header) |
| 1 | 0xF5 (header) |
| 2 | Unknown (usually 0x00) |
| 3 | Unknown (usually 0x40) |
| 4 | Declared length L – total frame size = L + 9 |
| 5 … 8 | Unknown (often 0x00) |
| 9 … 12 | Unknown (often 0x01 0xFE 0x01 0x00) |
| 13 | Command (0x65 – write, 0x66 – read status, 0x??) |
| 14 … L+4 | Payload |
| L+5 … L+6 | CRC (16‑bit sum of bytes 2 … L+4, big‑endian) |
| L+7 … L+8 | Tail 0xF4 0xFB |

### Status response (command 0x66, byte 13 = 102)

When the AC receives a short query (0x66 frame), it responds with a long status frame (command 102). The payload contains all operational data.

**Relevant bytes (0‑based within the frame):**

| Index | Description | Encoding / Notes |
| --- | --- | --- |
| 16 | Fan speed | Reported values: 0/1/2 = AUTO, 10 = QUIET, 12 = LOW, 14 = MEDIUM, 16 = HIGH |
| 17 | Sleep mode | Raw value. Decode: `(value >> 1)` gives sleep stage: 0 = off, 1 = sleep\_1, 2 = sleep\_2, 4 = sleep\_3, 8 = sleep\_4 |
| 18 | Power + Mode | Bit 3 = power (1=ON). Upper nibble = mode: 0=FAN\_ONLY, 1=HEAT, 2=COOL, 3=DRY |
| 19 | Target temperature | Direct °C value (16–30) |
| 20 | Current indoor temperature | °C |
| 21 | Pipe temperature | °C |
| 32 | Swing | Bits: bit7 = up/down on, bit6 = left/right on |
| 33 | Turbo/Eco flags (RX) | bit1 = turbo, bit2 = eco |
| 35 | Quiet (RX) | bit2 = quiet active |
| 36 | LED (RX) | bit7 = LED on |
| 37 | ... | (unused) |
| 42 | Compressor target frequency | Hz |
| 43 | Compressor actual frequency | Hz |
| 44 | Outdoor air temperature | °C (signed int8\_t) |
| 45 | Compressor discharge temperature | °C (signed int8\_t). Model-dependent, see note below |
| 46 | Outdoor condenser temperature | °C (signed int8\_t). Model-dependent, see note below |
| 50 | Mains voltage | V (byte 51 is always 0, so possibly uint16 LE). Long status frame only |
| 55–56 | Input power | **uint16 big-endian** (55 = high byte, 56 = low byte), in units of 0.25 W (raw × 0.25 = W). Long status frame only |
| 60 | Input current | Raw current count; unit is model-dependent and unconfirmed (about 0.115 A per count measured on one unit). Long status frame only |
| 144–145 | Copy of the input power | uint16 little-endian, same value as bytes 55–56 |

Some indoor units answer the status query with a **150-byte frame** (byte 4 = 0x8D). Bytes 50, 55–56 and 60 of that frame carry the electrical data that the original Wi‑Fi module exposes to the cloud as voltage / power. The power value is in units of 0.25 W, so the component publishes `raw × 0.25` as watts. Byte 60 is a raw current count whose unit is model-dependent and not confirmed (about 0.115 A per count on one unit), so if you need the current, derive it from power / voltage instead. Units that reply with the short frame do not have these fields and the related sensors stay unknown.

Evidence for the 0.25 W unit:

- Unit A (DevType 0x01/0x01, SW 272, protocol 534), measured with a power meter in the electrical panel: raw 4800 ↔ about 1195–1233 W, raw 4900 ↔ about 1259 W.
- Unit B (3×1 multi-split, AEH‑W4G1 module): the raw value integrated over 17 days is 4.1–4.8 times the daily energy reported by the ConnectLife cloud.
- The raw power is always an exact multiple of the raw current count (×100 on unit A, ×200 on unit B), so the unit appears to derive power from the current count rather than measure it independently.

Note: bytes 45 and 46 (compressor discharge / outdoor condenser temperature) are model-dependent. On unit A, byte 45 is always dead and the discharge temperature is reported in byte 46.

If you previously compensated with `multiply: 0.25` on the `power` sensor, remove that filter: the component now reports watts directly.

### Write command (command 0x65)

To change settings, a full state frame is sent. The payload is built from the desired values. The CRC must be calculated over bytes 2 … L+4.

**Encoding rules (TX):**

| Field | Encoding |
| --- | --- |
| Target temperature | `((c & 0x1F) << 1) | 0x01` where c = 16…30 |
| Fan speed | Base codes: AUTO=1, QUIET=10, LOW=12, MEDIUM=14, HIGH=16. **TX value = base + 1** |
| Sleep mode | `((code) << 1) | 0x01` where code = 0,1,2,4,8 for off,1,2,3,4 |
| Power | low nibble of byte 18: ON = 0b1100, OFF = 0b0100 |
| Mode | high nibble of byte 18: FAN\_ONLY = 0x10, HEAT = 0x30, COOL = 0x50, DRY = 0x70 |
| Turbo | byte 33: ON = 0b1100, OFF = 0b0100 (Turbo overrides Eco) |
| Eco | byte 33: ON = 0b110000, OFF = 0b010000 (combined with Turbo) |
| Quiet | byte 35: ON = 0b110000, OFF = 0b010000 |
| Swing | byte 32: UD ON = 0b11000000, OFF = 0b01000000; LR ON = 0b00110000, OFF = 0b00010000; combined by addition |
| LED | byte 36: ON = 0b11000000, OFF = 0b01000000 |

### CRC calculation

CRC is a simple 16‑bit sum (big‑endian) of bytes starting from index 2 up to index `L+4` (i.e., excluding header, tail, and the CRC bytes themselves). The sum is stored as two bytes: high byte at offset `L+5`, low byte at `L+6`.

Example in C++:

```cpp
uint16_t crc = 0;
for (int i = 2; i < frame.size() - 4; i++) {
    crc += frame[i];
}
frame[frame.size() - 4] = (crc >> 8) & 0xFF;
frame[frame.size() - 3] = crc & 0xFF;
```

## Troubleshooting

-   **No communication:** Check wiring, baud rate (9600), and ensure that the RS‑485 transceiver is powered correctly.
-   **Wrong outdoor temperature:** The value is signed. If you see 244°C, it means –12°C was misinterpreted. This has been fixed in the component.
-   **Commands not working:** Enable verbose logging (`esp_log_level: VERBOSE`) and inspect the TX/RX frames. Compare them with the protocol specification.

## Contributing

Issues and pull requests are welcome. Please ensure your code follows the ESPHome style and includes appropriate logging.

## 3D case

JST-SM 2.54mm 4pin

RS485 UART (TTL)
![photo_2026-04-14_21-47-31](https://github.com/user-attachments/assets/c2c558ee-934a-4680-b14d-c3dfddc8d091)
![photo_2026-04-14_21-47-30](https://github.com/user-attachments/assets/b8767bfc-5271-4fe3-9ac7-44be30ae4a80)
![photo_2026-04-14_21-47-30 (2)](https://github.com/user-attachments/assets/ad7305b5-b707-455b-aa96-bc66bff0ad49)

