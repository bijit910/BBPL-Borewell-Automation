# WT32 + ESP32-S3 + ESP8266 threshold architecture

This is the active ESP8266 receiver version. The earlier STM32-based folder
is separate and remains unchanged as a reference.

## Folders

- `flow_server`: Flask server for live and replayed HTTP records.
- `flow_client_threshold_10s`: Python UDP/HTTP simulator. Run five copies
  with flowmeter IDs 1 through 5 if five simulated clients are required.
- `wt32_eth01_udp_sd_bridge`: unchanged WT32-ETH01 UDP receiver and UART
  bridge.
- `waveshare_esp32s3_sd_esp8266_bridge`: ESP32-S3 SD logger plus threshold
  code transmitter on GPIO6.
- `esp8266_threshold_serial_receiver`: ESP8266 software-serial receiver;
  its hardware `Serial` remains available for the serial monitor.

## ESP8266 wiring

- Waveshare GPIO6 (TX) -> ESP8266 GPIO14 / NodeMCU D5 (software RX)
- Waveshare GND -> ESP8266 GND
- ESP8266 USB remains connected to the PC for the serial monitor

The receiver uses 9600 baud, 8 data bits, no parity, 1 stop bit. The ESP8266
serial monitor uses 115200 baud.

## Threshold code

The Waveshare board evaluates the latest flow value received for each
flowmeter. A value strictly greater than 25 is an issue. It transmits:

```text
code = (issueMask << 1) | anyIssue
```

The issue-mask bit order is FM5, FM4, FM3, FM2, FM1 from bit 0 upward. Thus
FM5 alone is 3, FM4 alone is 5, FM4+FM5 is 7, and FM3 alone is 9. The
Waveshare board sends a code only when it changes. The ESP8266 prints each
received code and its decoded flowmeter list to the hardware serial monitor.

## Programming order

1. Flash `esp8266_threshold_serial_receiver.ino` to the ESP8266.
2. Flash `waveshare_esp32s3_sd_esp8266_bridge.ino` to the Waveshare board.
3. Flash the WT32 sketch if the WT32 copy is being used as the gateway.
4. Start the Flask server.
5. Run one or more threshold-safe Python clients.
