# BBPL Borewell Automation

This repository contains the ESP8266, ESP32-S3, WT32-ETH01, and PC
components used to collect, display, relay, and archive borewell flowmeter
data. The system supports five flowmeters (IDs `1` through `5`) and carries
both flow rate and cumulative/total volume.

## System overview

```text
Flowmeter / Modbus device
        |
        | RS-485
        v
ESP8266 or ESP32-S3                      Python/Flask PC
flowmeter reader/simulator               192.168.0.242:5000
        |                                         ^
        | UDP port 4210                          |
        v                                         |
WT32-ETH01 gateway <----------------> HTTP /api/flow
        |
        | UART at 115200 baud
        v
Waveshare ESP32-S3-Touch-LCD-7 HMI
        |
        | SD card and GPIO6 threshold output
        v
ESP8266 relay/interlock receiver
```

The normal live data path is:

1. A flowmeter sender creates a flow and volume sample.
2. The WT32-ETH01 receives the 17-byte UDP packet on port `4210`.
3. The WT32 updates its dashboard and sends a `FLOW` line to the HMI.
4. The HMI updates the LCD and, if internet is unavailable, stores the line
   on the SD card.
5. When internet is restored, the HMI replays unsent rows and the WT32 posts
   them to the Flask server.

## Repository layout

| Path | Purpose |
|---|---|
| `01_OnlyFlow.ino` | ESP32-S3/Modbus example that reads a flow value |
| `02_Flow_Unit.ino` | ESP32-S3/Modbus example that reads flow and total flow plus units |
| `ESP8266/ESP8266.ino` | ESP8266 threshold-code receiver |
| `flow_client_esp8266/flow_client_esp8266.ino` | ESP8266 five-meter simulator with UDP and HTTP forwarding |
| `Panel 1/WT32_ETH01/WT32_ETH01.ino` | WT32-ETH01 gateway using dedicated HMI UART pins |
| `Panel 1/waveshare_v7_gfx_ui/waveshare_v7_gfx_ui.ino` | Waveshare 800x480 HMI, UART 44/43, SD logger, and LCD |
| `Panel 2/WT32_ETH01_with_20s_delay/WT32_ETH01_with_20s_delay.ino` | WT32-ETH01 gateway variant with a delayed UART start |
| `Panel 2/waveshare_v7_gfx_ui_i2c/waveshare_v7_gfx_ui_i2c.ino` | HMI variant sharing UART and I2C pins GPIO8/GPIO9 |
| `PC_Flask_Server.py` | Flask live-data API and browser dashboard |
| `Requirements.txt` | Python packages required for the Flask server |

## UDP protocol

UDP packets are 17 bytes and use little-endian packing:

```text
uint8  slave_id
float  flow_rate
float  volume
uint32 utc_epoch
uint32 seq
```

This is a C-compatible 17-byte packet:

```cpp
struct FlowPacket {
  uint8_t  slave_id;
  float    flow_rate;
  float    volume;
  uint32_t utc_epoch;
  uint32_t seq;
};
```

The gateway listens on UDP port `4210`.

## UART protocol

The WT32 and HMI exchange newline-terminated text at `115200` baud:

```text
FLOW,<timestamp>,<F1>,<F2>,<F3>,<F4>,<F5>,<status>
```

For WT32 UDP packets, the fields have the following meaning:

- `F1`: flow rate
- `F2`: volume
- `F3`: UTC epoch
- `F4`: packet sequence
- `F5`: flowmeter/slave ID
- `status=0`: internet unavailable; HMI stores the packet
- `status=1`: internet available; HMI may replay stored packets

The HMI replay format is:

```text
DATA,<timestamp>,<F1>,<F2>,<F3>,<F4>,<F5>
```

Each replayed row is acknowledged by the WT32 only after the Flask HTTP POST
succeeds.

## HMI wiring and panel variants

### Panel 1

- WT32 GPIO17 TX -> HMI GPIO44 RX
- HMI GPIO43 TX -> WT32 GPIO5 RX
- HMI SD pins: MOSI GPIO11, SCK GPIO12, MISO GPIO13
- SD CS: CH422G EXIO4

The `Panel 1` HMI uses dedicated UART pins and the WT32 UART in this variant
starts normally.

### Panel 2/I2C-shared variant

- WT32 GPIO17 TX -> HMI GPIO8/SDA RX
- HMI GPIO9/SCL TX -> WT32 GPIO5 RX
- HMI I2C: SDA GPIO8, SCL GPIO9
- HMI SD pins: MOSI GPIO11, SCK GPIO12, MISO GPIO13
- SD CS: CH422G EXIO4

Because GPIO8/GPIO9 serve both UART and CH422G I2C during HMI startup, the
`WT32_ETH01_with_20s_delay` variant delays starting its UART for 20 seconds.
Keep this delay paired with the I2C-based HMI sketch. In both panel variants,
connect all grounds together.

### ESP8266 threshold relay

The HMI transmits threshold codes from GPIO6 at `9600` baud:

```text
Waveshare GPIO6 -> ESP8266 GPIO14/D5
Waveshare GND    -> ESP8266 GND
```

The ESP8266 serial receiver decodes one issue-mask code and prints the
affected flowmeters at `115200` baud on its USB serial monitor.

The issue-mask bit mapping is:

| Code bit | Flowmeter |
|---|---|
| bit 4 | FM1 |
| bit 3 | FM2 |
| bit 2 | FM3 |
| bit 1 | FM4 |
| bit 0 | FM5 |

The current HMI threshold is `FLOW > 25 m3/h`.

## PC Flask server

The server uses the standard library HTTP server in
`PC_Flask_Server.py`; it does not require Flask despite the filename/comments.

It provides:

- `POST /api/flow` at port `5000`
- `GET /api/flow` at port `5000`
- Live HTML dashboard at `http://<PC-IP>:8080/`
- JSON dashboard data at `http://<PC-IP>:8080/data`

Example POST body:

```json
{
  "slave_id": 1,
  "flow_rate": 24.5,
  "volume": 123.4,
  "utc": 1760000000,
  "seq": 42,
  "timestamp": "1760000000"
}
```

The server stores the latest sample for each flowmeter in memory. It does not
currently maintain a database or persistent interlock-limit table.

## ESP8266 simulator

`flow_client_esp8266/flow_client_esp8266.ino` is a complete Wi-Fi UDP and HTTP
simulator. Before flashing, configure:

```cpp
WIFI_SSID
WIFI_PASS
SERVER_IP
SERVER_PORT
HTTP_URL
FIRST_SLAVE_ID
NUM_METERS
VOLUME_TOTALIZER
```

The sketch can simulate:

- one meter (`NUM_METERS = 1`)
- all five meters (`NUM_METERS = 5`)
- random volume
- running volume totals

Flash ESP8266 Arduino Core `2.7.x` or `3.x`. The simulator uses
`ESP8266WiFi`, `WiFiUdp`, `ESP8266HTTPClient`, and `WiFiClient`; no additional
library is required.

The `01_OnlyFlow.ino` and `02_Flow_Unit.ino` sketches are Modbus RTU examples
for ESP32-S3 RS-485. Their current addresses are:

- flow unit code: register `0x0000`
- flow rate unit/value: register `2001`
- total unit code: register `0x0010`
- total volume/value: register `2009`

## Arduino IDE setup

Use the following board settings for the Waveshare ESP32-S3:

- Board: `ESP32S3 Dev Module`
- PSRAM: `OPI PSRAM`
- Flash size: `16MB`
- USB CDC On Boot: `Enabled`
- Library: `GFX Library for Arduino`

WT32-ETH01 sketches require ESP32 board support and Ethernet support. The
ESP8266 sketches require ESP8266 board support.

Power and ground requirements:

- Program each board through USB while debugging.
- Common the grounds of WT32, Waveshare, ESP8266, and RS-485 equipment.
- Do not power RS-485 and logic wiring through incompatible voltage rails.

## Running the PC server

Python 3:

```bash
python3 PC_Flask_Server.py
```

Optional package setup:

```bash
python3 -m pip install -r Requirements.txt
```

The server auto-detects the LAN IP and prints the exact API and dashboard
URLs. The API and dashboard ports are fixed at `5000` and `8080`.

## Flash and startup order

1. Flash the ESP8266 threshold receiver, if relay decoding is in use.
2. Flash the selected Waveshare HMI variant:
   - `Panel 1/waveshare_v7_gfx_ui/waveshare_v7_gfx_ui.ino`
   - `Panel 2/waveshare_v7_gfx_ui_i2c/waveshare_v7_gfx_ui_i2c.ino`
3. Flash the matching WT32 variant.
4. Start `PC_Flask_Server.py`.
5. Verify the WT32 and HMI UART connection.
6. Start a real Modbus transmitter or flash the ESP8266 simulator.

## Current data storage

The HMI stores unsent live rows in `/DATALOG.CSV` on the SD card. Typical
columns are:

```text
Timestamp,F1,F2,F3,F4,F5,Sent
```

- `F1`: flow
- `F2`: volume
- `F3`: UTC epoch
- `F4`: sequence
- `F5`: flowmeter ID
- `Sent`: acknowledgement state

## Current implementation status

The current repository implements flow and volume transport, HMI display,
SD-card offline buffering, replay after internet restoration, live Flask
posting, and threshold-code output.

The following features described for the target system are **not yet fully
implemented in the checked-in sketches**:

- WT32-hosted per-flowmeter peak-flow and maximum-volume interlock configuration
- WT32-to-HMI interlock-limit updates
- HMI SD storage/reload of interlock limits
- Immediate HMI interlock-decision updates when limits change
- Flask persistence of interlock-limit audit records and a limit database table

Until these features are implemented, the HMI's fixed `FLOW > 25 m3/h`
threshold remains the only threshold/interlock rule, and `PC_Flask_Server.py`
keeps only the latest in-memory sample for each flowmeter.
