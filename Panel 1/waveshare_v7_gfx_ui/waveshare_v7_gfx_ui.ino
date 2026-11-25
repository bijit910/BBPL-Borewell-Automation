/*
  WAVESHARE ESP32-S3-Touch-LCD-7 (WITHOUT TOUCH) - VERSION 5
  FLOW DATA LOGGER + LIVE DASHBOARD (Arduino_GFX)

  v5 = v4 logger (waveshare_v4_dual_hw_uart.ino) + 800x480 RGB LCD dashboard.
  The logger behaviour is unchanged. The dashboard only DISPLAYS what the
  WT32-ETH01 sends; it never touches the SD file or the replay logic.

  Dashboard (visual style taken from Unit_1_UI.ino, touch + Modbus removed):
    - 5 flowmeter cards on ONE screen (no paging, because there is no touch):
        FLOW RATE / TOTAL FLOW / RUN TIME + ONLINE / OFFLINE badge
    - 6th panel "SYSTEM": WT32 link state, internet state, age of last packet,
      plus the EMC website QR code (https://www.labemc.org/)
    - Header heartbeat dot blinks once per second (shows the UI loop is alive)
    - Footer: "EMC@IOT", SD state, uptime, packet counter

  Why it keeps updating:
    - Display runs in its own FreeRTOS task (core 0). The UART parser (loop,
      core 1) publishes every FLOW packet into a mutex-protected snapshot.
      Long SD writes or a replay wait can never block the display.
    - The display polls every UI_POLL_MS and repaints ONLY the fields whose text
      or colour actually changed (per-field cache), so it never redraws a
      static screen and never shows stale values.
    - A meter is ONLINE only while packets keep arriving (FLOW_STALE_MS).
    - WT32 UART RX buffer enlarged to 4 KB so no packet is lost during SD work.

  Anti-flicker measures (v5.1):
    - RGB panel uses a BOUNCE BUFFER (LCD_BOUNCE_BUFFER_PX). The LCD DMA then
      reads from internal RAM instead of straight from PSRAM, so PSRAM / flash
      cache contention (SD writes, UART, USB serial) can no longer make the
      picture shimmer or shift. This is the standard fix for ESP32-S3 RGB LCDs.
    - The panel (and its interrupt) is initialised from core 0, away from the
      Arduino loop() on core 1 that does the SD and UART work.
    - Only changed fields are painted (no periodic full repaints).

  Arduino IDE settings (Waveshare ESP32-S3-Touch-LCD-7):
    Board: ESP32S3 Dev Module | PSRAM: OPI PSRAM | Flash: 16MB
    USB CDC On Boot: Enabled | Library: "GFX Library for Arduino"

  Wiring - WT32 <-> Waveshare hardware UART (pins come from the defines below):
    WT32 GPIO17 TXD2 -> Waveshare WT32_HARDWARE_RX
    WT32 GPIO5  RXD2 <- Waveshare WT32_HARDWARE_TX
    GND              -> GND

  ESP8266 threshold output:
    Waveshare GPIO6 (hardware-UART2 TX) -> ESP8266 GPIO14/D5 (software RX)
    Common GND                           -> ESP8266 GND

  SD:
    MOSI = GPIO11, SCK = GPIO12, MISO = GPIO13
    CS   = CH422G EXIO4   (CH422G on I2C SDA = GPIO8, SCL = GPIO9)

  CSV:
    Timestamp,F1,F2,F3,F4,F5,Sent

  Packet from WT32:
    FLOW,<timestamp>,F1,F2,F3,F4,F5,<status>
    F1 = flow value, F4 = sequence, F5 = flowmeter id (1..5, 0 = control)

  STATUS=0: store the flow packet in DATALOG.CSV with Sent=0.
  STATUS=1: on 0 -> 1 only, replay unsent rows to the WT32 one at a time and
            mark Sent=1 only after the WT32 acknowledges the Flask POST.
*/

#include <Arduino.h>
#include <Wire.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>
#include <Arduino_GFX_Library.h>

// ---------------- UART ----------------

// The WT32 link uses the Waveshare I2C connector pins. The WT32 firmware
// delays its UART start (WAVESHARE_UART_START_DELAY_MS) so this does not
// disturb the CH422G I2C setup. Keep these equal to YOUR working wiring.
#define WT32_HARDWARE_RX 44    // Waveshare RX (UART RX pin) <- WT32 GPIO17 TX
#define WT32_HARDWARE_TX 43    // Waveshare TX (UART TX pin) -> WT32 GPIO5 RX
#define WT32_BAUD 115200
#define WT32_RX_BUFFER_BYTES 4096
HardwareSerial WT32Serial(1);

// One-way hardware UART to ESP8266. The ESP32-S3 only transmits threshold
// codes, so UART2 is transmit-only and no RX pin is assigned.
#define THRESHOLD_HARDWARE_TX 6
#define THRESHOLD_HARDWARE_BAUD 9600
HardwareSerial ThresholdSerial(2);

// ---------------- Dashboard configuration ----------------

#define NUM_SENSORS          5

#define UI_POLL_MS           100      // display task polling interval
#define UI_FORCE_REFRESH_MS  0UL      // 0 = never; else repaint ALL fields this often (ms)
#define FLOW_STALE_MS        10000UL  // no packet for a meter this long -> OFFLINE
#define LINK_TIMEOUT_MS      10000UL  // no packet at all this long -> "NO DATA"

// Which WT32 field is shown as TOTAL FLOW: 2 = F2, 3 = F3, 0 = none ("---").
// F1 is always the FLOW RATE.  >>> Set this to match your WT32 mapping. <<<
#define UI_TOTAL_FLOW_FIELD  2

// Unit labels (max 5 characters). >>> Set these to match your meters. <<<
#define UI_FLOW_UNIT         "m3/h"
#define UI_TOTAL_UNIT        "m3"

// ---------------- LCD pins (RGB panel) ----------------

#define LCD_DE    5
#define LCD_VSYNC 3
#define LCD_HSYNC 46
#define LCD_PCLK  7

#define LCD_R0  1
#define LCD_R1  2
#define LCD_R2  42
#define LCD_R3  41
#define LCD_R4  40

#define LCD_G0  39
#define LCD_G1  0
#define LCD_G2  45
#define LCD_G3  48
#define LCD_G4  47
#define LCD_G5  21

#define LCD_B0  14
#define LCD_B1  38
#define LCD_B2  18
#define LCD_B3  17
#define LCD_B4  10

#define LCD_WIDTH  800
#define LCD_HEIGHT 480

#define LCD_PCLK_HZ 16000000

// Bounce buffer in pixels (a multiple of LCD_WIDTH). 10 lines = 2 x 16 KB of
// internal RAM. Set to 0 to disable (also use 0 if your "GFX Library for
// Arduino" is too old to accept the extra constructor argument).
#define LCD_BOUNCE_BUFFER_PX (LCD_WIDTH * 10)

// ---------------- Colour palette (RGB565) ----------------

#define COL_BG         0x0000
#define COL_PANEL      0x18E3
#define COL_PANEL_LT   0x3186
#define COL_WHITE      0xFFFF
#define COL_GREEN      0x07E0
#define COL_DKGREEN    0x0320
#define COL_RED        0xF800
#define COL_DKRED      0x4000
#define COL_YELLOW     0xFFE0
#define COL_CYAN       0x07FF
#define COL_GREY       0x7BEF
#define COL_DKBLUE     0x0010

// ---------------- Shared UI data (parser -> display) ----------------
// NOTE: types are defined before any function so the Arduino IDE
// auto-prototype generator can see them.

struct FlowMeterData {
  bool     has_data;      // at least one packet received
  uint32_t last_rx_ms;    // millis() of the last packet for this meter
  float    flow_rate;     // F1
  float    total_flow;    // F2 or F3 (NAN if UI_TOTAL_FLOW_FIELD == 0)
};

struct UiSnapshot {
  FlowMeterData sensors[NUM_SENSORS];
  int8_t   internet_status;   // -1 unknown, 0 offline, 1 online (from packet status)
  bool     any_packet;
  uint32_t last_packet_ms;
  uint32_t packet_count;
  bool     sd_ok;
};

// One painted text field: what is currently on screen (see draw_field()).
struct FieldCache {
  bool     valid;
  uint16_t fg;
  char     text[32];
};

SemaphoreHandle_t dataMutex = NULL;
UiSnapshot        shared_ui;          // protected by dataMutex

#define LCD_PANEL_PINS_AND_TIMING \
    LCD_DE, LCD_VSYNC, LCD_HSYNC, LCD_PCLK, \
    LCD_R0, LCD_R1, LCD_R2, LCD_R3, LCD_R4, \
    LCD_G0, LCD_G1, LCD_G2, LCD_G3, LCD_G4, LCD_G5, \
    LCD_B0, LCD_B1, LCD_B2, LCD_B3, LCD_B4, \
    0, 8, 4, 8, \
    0, 8, 4, 8

#if LCD_BOUNCE_BUFFER_PX > 0
Arduino_ESP32RGBPanel *rgbpanel = new Arduino_ESP32RGBPanel(
    LCD_PANEL_PINS_AND_TIMING,
    1, LCD_PCLK_HZ, false, 0, 0, LCD_BOUNCE_BUFFER_PX
);
#else
Arduino_ESP32RGBPanel *rgbpanel = new Arduino_ESP32RGBPanel(
    LCD_PANEL_PINS_AND_TIMING,
    1, LCD_PCLK_HZ
);
#endif

Arduino_RGB_Display *gfx = new Arduino_RGB_Display(
    LCD_WIDTH, LCD_HEIGHT, rgbpanel, 0, true
);

bool displayReady = false;

void uiResetShared()
{
  memset(&shared_ui, 0, sizeof(shared_ui));
  shared_ui.internet_status = -1;
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    shared_ui.sensors[i].flow_rate  = 0.0f;
    shared_ui.sensors[i].total_flow = NAN;
  }
}

// Called by the UART parser for every valid FLOW packet.
void uiPublishPacket(uint8_t flowmeterId, float flow, float total, int status)
{
  if (dataMutex == NULL)
    return;

  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) != pdTRUE)
    return;   // never block the parser; the next packet will refresh it

  uint32_t now = millis();

  shared_ui.any_packet      = true;
  shared_ui.last_packet_ms  = now;
  shared_ui.internet_status = (status == 1) ? 1 : 0;
  shared_ui.packet_count++;

  if (flowmeterId >= 1 && flowmeterId <= NUM_SENSORS)
  {
    FlowMeterData &m = shared_ui.sensors[flowmeterId - 1];
    m.has_data   = true;
    m.last_rx_ms = now;
    m.flow_rate  = flow;
    m.total_flow = total;
  }

  xSemaphoreGive(dataMutex);
}

void uiSetSdOk(bool ok)
{
  if (dataMutex == NULL)
    return;

  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE)
  {
    shared_ui.sd_ok = ok;
    xSemaphoreGive(dataMutex);
  }
}

// ---------------- SD / CH422G ----------------

#define CH422G_SDA 8
#define CH422G_SCL 9

#define SD_MOSI 11
#define SD_SCK  12
#define SD_MISO 13

#define CH422G_MODE_ADDR 0x24
#define CH422G_OUT_ADDR  0x38

#define EXIO_TP_RST  1
#define EXIO_LCD_BL  2
#define EXIO_LCD_RST 3
#define EXIO_SD_CS   4
#define EXIO_USB_SEL 5

uint8_t ch422gOutputState = 0;

bool ch422gWrite(uint8_t address, uint8_t value)
{
  Wire.beginTransmission(address);
  Wire.write(value);
  uint8_t err = Wire.endTransmission();

  if (err != 0) {
    Serial.printf("[CH422G] I2C error addr=0x%02X err=%u\n", address, err);
    return false;
  }
  return true;
}

bool ch422gSetOutputMode()
{
  // IO_OE = bit 0: EXIO0..EXIO7 are outputs.
  return ch422gWrite(CH422G_MODE_ADDR, 0x01);
}

bool ch422gWriteOutputs()
{
  return ch422gWrite(CH422G_OUT_ADDR, ch422gOutputState);
}

bool ch422gSetPin(uint8_t pin, bool level)
{
  if (level) ch422gOutputState |=  (1U << pin);
  else       ch422gOutputState &= ~(1U << pin);
  return ch422gWriteOutputs();
}

// Brings up I2C + CH422G: LCD reset released, backlight still OFF,
// SD chip-select held LOW, USB_SEL LOW (USB mode).
bool initializeBoardIO()
{
  Serial.println("[BOARD] Initializing CH422G using Arduino Wire...");

  // IMPORTANT: do not use ESP32_IO_Expander here.
  // That library uses the old I2C driver on some versions,
  // which conflicts with Arduino-ESP32's driver_ng.
  Wire.begin(CH422G_SDA, CH422G_SCL);
  Wire.setClock(400000);
  delay(20);

  if (!ch422gSetOutputMode()) {
    Serial.println("[ERROR] CH422G output-mode setup failed.");
    return false;
  }

  ch422gOutputState = 0;
  ch422gOutputState |= (1U << EXIO_TP_RST);   // touch reset released (no touch fitted)
  // EXIO_LCD_BL  low  = backlight off until the panel is initialised
  // EXIO_LCD_RST low  = LCD held in reset
  // EXIO_SD_CS   low  = SD selected (CS is permanently asserted)
  // EXIO_USB_SEL low  = USB mode
  if (!ch422gWriteOutputs()) {
    Serial.println("[ERROR] CH422G output setup failed.");
    return false;
  }
  delay(10);

  // Release LCD reset.
  if (!ch422gSetPin(EXIO_LCD_RST, true)) {
    Serial.println("[ERROR] CH422G LCD reset release failed.");
    return false;
  }
  delay(100);
  return true;
}

bool initializeSD()
{
  Serial.println("[SD] Initializing SD card...");

  SPI.setHwCs(false);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, -1);

  // This is the same SD initialization method documented by Waveshare:
  // the SD CS is controlled externally by CH422G EXIO4.
  if (!SD.begin(-1)) {
    Serial.println("[ERROR] SD card mount failed!");
    return false;
  }

  uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("[ERROR] No SD card detected.");
    return false;
  }

  Serial.print("[SD] Card type: ");
  if (cardType == CARD_MMC) Serial.println("MMC");
  else if (cardType == CARD_SD) Serial.println("SDSC");
  else if (cardType == CARD_SDHC) Serial.println("SDHC");
  else Serial.println("UNKNOWN");

  Serial.printf("[SD] Size: %llu MB\n",
                SD.cardSize() / (1024ULL * 1024ULL));
  return true;
}

// ---------------- Files ----------------

const char *DATA_FILE = "/DATALOG.CSV";
const char *TEMP_FILE = "/TEMP.CSV";

String uartLine;
int lastInternetStatus = -1;

bool sdReady = false;

// ------------------------------------------------------------
// ESP8266 threshold-code state
//
// issueMask bit 0 = FM5, bit 1 = FM4, ..., bit 4 = FM1.
// code = (issueMask << 1) | anyIssue, producing 0, 3, 5, 7, 9, ...
static const float FLOW_THRESHOLD = 25.0f;
uint8_t thresholdIssueMask = 0;
int lastThresholdCode = -1;

uint8_t thresholdBitForFlowmeter(uint8_t id)
{
  if (id < 1 || id > 5)
    return 0;

  return (uint8_t)(1U << (5 - id));
}

void updateThresholdOutput(uint8_t flowmeterId, float flow)
{
  uint8_t bit = thresholdBitForFlowmeter(flowmeterId);
  if (bit == 0)
    return;

  if (flow > FLOW_THRESHOLD)
    thresholdIssueMask |= bit;
  else
    thresholdIssueMask &= (uint8_t)~bit;

  uint8_t code = (uint8_t)((thresholdIssueMask << 1) |
                           (thresholdIssueMask != 0 ? 1 : 0));

  // Do not repeat the same sequence. ESP8266 keeps its previous GPIO state.
  if (code == lastThresholdCode)
    return;

  ThresholdSerial.println(code);
  ThresholdSerial.flush();
  lastThresholdCode = code;

  Serial.printf(
    "[ESP8266] threshold code=%u issueMask=%u FM%u flow=%.2f\n",
    code, thresholdIssueMask, flowmeterId, flow
  );
}

// ============================================================
// CSV FILE
// ============================================================

void createLogFileIfNeeded()
{
  if (SD.exists(DATA_FILE))
    return;

  File f = SD.open(DATA_FILE, FILE_WRITE);

  if (!f)
  {
    Serial.println("[ERROR] Cannot create DATALOG.CSV");
    return;
  }

  f.println("Timestamp,F1,F2,F3,F4,F5,Sent");
  f.close();

  Serial.println("[SD] Created DATALOG.CSV");
}

bool parseFlowPacket(
  const String &line,
  String &timestamp,
  String &f1,
  String &f2,
  String &f3,
  String &f4,
  String &f5,
  String &status
)
{
  if (!line.startsWith("FLOW,"))
    return false;

  String fields[8];
  int start = 0;

  for (int i = 0; i < 7; i++)
  {
    int comma = line.indexOf(',', start);

    if (comma < 0)
      return false;

    fields[i] = line.substring(start, comma);
    start = comma + 1;
  }

  fields[7] = line.substring(start);

  if (fields[0] != "FLOW")
    return false;

  timestamp = fields[1];
  f1 = fields[2];
  f2 = fields[3];
  f3 = fields[4];
  f4 = fields[5];
  f5 = fields[6];
  status = fields[7];

  return true;
}

void appendFlowRecord(
  const String &timestamp,
  const String &f1,
  const String &f2,
  const String &f3,
  const String &f4,
  const String &f5
)
{
  File f = SD.open(DATA_FILE, FILE_APPEND);

  if (!f)
  {
    Serial.println("[ERROR] Cannot open DATALOG.CSV.");
    return;
  }

  f.print(timestamp); f.print(",");
  f.print(f1);        f.print(",");
  f.print(f2);        f.print(",");
  f.print(f3);        f.print(",");
  f.print(f4);        f.print(",");
  f.print(f5);        f.println(",0");

  f.close();

  Serial.println("[SD] Saved record: Sent=0");
}

// ============================================================
// SEND ALL UNSENT DATA TO WT32
// ============================================================

int countUnsentRecords()
{
  File f = SD.open(DATA_FILE, FILE_READ);

  if (!f)
    return 0;

  int count = 0;

  while (f.available())
  {
    String line = f.readStringUntil('\n');
    line.trim();

    if (line.length() == 0)
      continue;

    if (line.startsWith("Timestamp"))
      continue;

    if (line.endsWith(",0"))
      count++;
  }

  f.close();

  return count;
}

void handleFlowPacket(const String &line);

bool waitForWT32Reply(uint8_t expectedId, uint32_t expectedSeq,
                      uint32_t timeoutMs = 5000)
{
  String line;
  uint32_t started = millis();

  while (millis() - started < timeoutMs)
  {
    while (WT32Serial.available())
    {
      char c = (char)WT32Serial.read();

      if (c == '\n')
      {
        line.trim();

        if (line.startsWith("ACK,"))
        {
          int comma1 = line.indexOf(',');
          int comma2 = line.indexOf(',', comma1 + 1);
          if (comma1 >= 0 && comma2 >= 0)
          {
            uint8_t id = (uint8_t)line.substring(comma1 + 1, comma2).toInt();
            uint32_t seq = (uint32_t)line.substring(comma2 + 1).toInt();
            if (id == expectedId && seq == expectedSeq)
              return true;
          }
        }
        else if (line.startsWith("NACK,"))
        {
          Serial.print("[SYNC] WT32 rejected DATA: ");
          Serial.println(line);
          return false;
        }
        else if (line.startsWith("FLOW,"))
        {
          // Live WT32 samples may arrive while replay is in progress.
          // Process them without interrupting the current replay record.
          // (This also keeps the dashboard updating during a replay.)
          handleFlowPacket(line);
        }

        line = "";
      }
      else if (c != '\r')
      {
        line += c;
        if (line.length() > 220)
          line = "";
      }
    }

    delay(1);
  }

  Serial.printf("[SYNC] ACK timeout for id=%u seq=%lu\n",
                expectedId, (unsigned long)expectedSeq);
  return false;
}

bool parseReplayIdentity(const String &dataPart,
                         uint8_t &id, uint32_t &seq)
{
  // dataPart = timestamp,F1,F2,F3,F4(seq),F5(id)
  String fields[6];
  int start = 0;

  for (int i = 0; i < 5; ++i)
  {
    int comma = dataPart.indexOf(',', start);
    if (comma < 0) return false;
    fields[i] = dataPart.substring(start, comma);
    start = comma + 1;
  }
  fields[5] = dataPart.substring(start);

  if (fields[4].length() == 0 || fields[5].length() == 0)
    return false;

  seq = (uint32_t)fields[4].toInt();
  id = (uint8_t)fields[5].toInt();
  return id > 0;
}

bool sendUnsentDataAsChunk()
{
  File original = SD.open(DATA_FILE, FILE_READ);

  if (!original)
  {
    Serial.println("[ERROR] Cannot open DATALOG.CSV for reading.");
    return false;
  }

  // FILE_WRITE appends on ESP32. Remove an old temporary file first so a
  // previous interrupted synchronization cannot contaminate this one.
  if (SD.exists(TEMP_FILE))
    SD.remove(TEMP_FILE);

  File temp = SD.open(TEMP_FILE, FILE_WRITE);

  if (!temp)
  {
    original.close();
    Serial.println("[ERROR] Cannot create TEMP.CSV.");
    return false;
  }

  int unsentCount = countUnsentRecords();

  Serial.printf(
    "[SYNC] %d unsent records found.\n",
    unsentCount
  );

  WT32Serial.printf(
    "BEGIN_OFFLINE_DATA,%d\n",
    unsentCount
  );

  int sentNow = 0;
  bool syncOk = true;

  while (original.available())
  {
    String line = original.readStringUntil('\n');
    line.trim();

    if (line.length() == 0)
      continue;

    if (line.startsWith("Timestamp"))
    {
      temp.println(line);
      continue;
    }

    if (line.endsWith(",0") && syncOk)
    {
      int lastComma = line.lastIndexOf(',');

      if (lastComma < 0)
      {
        temp.println(line);
        continue;
      }

      String dataPart = line.substring(0, lastComma);

      uint8_t expectedId = 0;
      uint32_t expectedSeq = 0;
      if (!parseReplayIdentity(dataPart, expectedId, expectedSeq))
      {
        Serial.println("[SYNC] Invalid stored record identity; retaining it.");
        temp.println(line);
        syncOk = false;
        continue;
      }

      // Send without the Sent flag.
      WT32Serial.print("DATA,");
      WT32Serial.println(dataPart);

      // Wait until WT32 has received HTTP 2xx from Flask. Only then mark
      // this SD row as sent.
      if (waitForWT32Reply(expectedId, expectedSeq))
      {
        temp.print(dataPart);
        temp.println(",1");
        sentNow++;
      }
      else
      {
        temp.println(line);
        syncOk = false;
      }
    }
    else
    {
      temp.println(line);
    }
  }

  if (syncOk)
    WT32Serial.println("END_OFFLINE_DATA,OK");
  else
    WT32Serial.println("END_OFFLINE_DATA,INCOMPLETE");

  original.close();
  temp.close();

  // Replace original with updated file.
  SD.remove(DATA_FILE);

  if (!SD.rename(TEMP_FILE, DATA_FILE))
  {
    Serial.println("[ERROR] Could not rename TEMP.CSV.");
    return false;
  }

  Serial.printf(
    "[SYNC] Sent %d records. %s\n",
    sentNow,
    syncOk ? "All acknowledged and marked Sent=1." :
             "Unacknowledged records retained as Sent=0."
  );

  return syncOk;
}

// ============================================================
// FLOW PACKET PROCESSING
// ============================================================

void handleFlowPacket(const String &line)
{
  String timestamp;
  String f1, f2, f3, f4, f5;
  String status;

  if (!parseFlowPacket(
        line,
        timestamp,
        f1,
        f2,
        f3,
        f4,
        f5,
        status))
  {
    Serial.print("[UART] Invalid packet: ");
    Serial.println(line);
    return;
  }

  Serial.print("[FLOW RX] ");
  Serial.println(line);

  // F1 is the flow value and F5 is the flowmeter ID in the WT32 mapping.
  // The status-1 control packet uses id 0 and is ignored by this calculation.
  uint8_t flowmeterId = (uint8_t)f5.toInt();
  updateThresholdOutput(flowmeterId, f1.toFloat());

  // Publish to the dashboard. Every valid packet counts (status 0 or 1);
  // id 0 only refreshes the link/internet state, ids 1..5 update a card.
  if (status == "0" || status == "1")
  {
    float total = NAN;
#if UI_TOTAL_FLOW_FIELD == 2
    total = f2.toFloat();
#elif UI_TOTAL_FLOW_FIELD == 3
    total = f3.toFloat();
#endif
    uiPublishPacket(flowmeterId, f1.toFloat(), total, (status == "1") ? 1 : 0);
  }

  if (status == "0")
  {
    // Internet OFF -> save to SD.
    appendFlowRecord(
      timestamp,
      f1, f2, f3, f4, f5
    );
    lastInternetStatus = 0;
  }
  else if (status == "1")
  {
    // Internet RESTORED -> sync only on 0 -> 1 transition.
    if (lastInternetStatus != 1)
    {
      Serial.println(
        "[MODE] Internet restored -> synchronizing SD data."
      );

      // Set this before replay starts. During replay, live FLOW packets
      // continue arriving and must not recursively start another replay.
      lastInternetStatus = 1;

      bool ok = sdReady && sendUnsentDataAsChunk();
      if (!ok)
        lastInternetStatus = 0;
    }
    else
    {
      lastInternetStatus = 1;
    }
  }
  else
  {
    Serial.println("[ERROR] Invalid Internet status.");
    return;
  }

}

// ============================================================
// UART PROCESSING
// ============================================================

void processWT32UART()
{
  while (WT32Serial.available())
  {
    char c = (char)WT32Serial.read();

    if (c == '\n')
    {
      uartLine.trim();

      if (uartLine.length() > 0)
      {
        handleFlowPacket(uartLine);
      }

      uartLine = "";
    }
    else if (c != '\r')
    {
      uartLine += c;

      if (uartLine.length() > 220)
      {
        Serial.println("[ERROR] UART packet too long.");
        uartLine = "";
      }
    }
  }
}

// ============================================================
// DASHBOARD DRAWING (Arduino_GFX)
//
// Anti-flicker rules:
//  1. Every dynamic field is painted ONLY when its text or colour changed
//     (FieldCache). Unchanged fields cost nothing.
//  2. Text is painted with a background colour and padded to a fixed width,
//     so a repaint overwrites in place: never clear-then-draw.
//  3. No periodic full repaint (UI_FORCE_REFRESH_MS = 0 by default).
// ============================================================

#define CARD_W      252
#define CARD_H      178
#define SLOT_SYSTEM 5       // 6th panel (bottom-right)
#define VALUE_CHARS 9       // size-3 value field: 9 chars * 18 px = 162 px
#define UNIT_CHARS  5       // size-2 unit field:  5 chars * 12 px =  60 px

// Field cache slots: 0..4 = flowmeter cards, 5 = system panel,
// 6 = header, 7 = footer.
#define SLOT_HEADER   6
#define SLOT_FOOTER   7
#define CACHE_SLOTS   8
#define CACHE_FIELDS  6

static FieldCache g_cache[CACHE_SLOTS][CACHE_FIELDS];

static const int16_t SLOT_X[3] = {10, 274, 538};
static const int16_t SLOT_Y[2] = {58, 246};

static void get_slot_pos(int slot, int &x, int &y)
{
  x = SLOT_X[slot % 3];
  y = SLOT_Y[slot / 3];
}

static void ui_invalidate_cache()
{
  memset(g_cache, 0, sizeof(g_cache));
}

static void draw_rounded_panel(int16_t x, int16_t y, int16_t w, int16_t h,
                               uint16_t fill, uint16_t border)
{
  gfx->fillRoundRect(x, y, w, h, 8, fill);
  gfx->drawRoundRect(x, y, w, h, 8, border);
}

static void draw_text(int16_t x, int16_t y, uint8_t size,
                      uint16_t fg, uint16_t bg, const char *s)
{
  gfx->setTextSize(size);
  gfx->setTextColor(fg, bg);
  gfx->setCursor(x, y);
  gfx->print(s);
}

// Paint text left-aligned in a fixed-width field of 'width' characters, but
// only if what would be shown differs from what is already on screen.
static void draw_field(FieldCache &fc, int16_t x, int16_t y, uint8_t size,
                       int width, uint16_t fg, uint16_t bg, const char *s)
{
  char buf[32];
  snprintf(buf, sizeof(buf), "%-*s", width, s);

  if (fc.valid && fc.fg == fg && strcmp(fc.text, buf) == 0)
    return;   // unchanged: do not touch the screen

  draw_text(x, y, size, fg, bg, buf);

  fc.valid = true;
  fc.fg = fg;
  strncpy(fc.text, buf, sizeof(fc.text) - 1);
  fc.text[sizeof(fc.text) - 1] = '\0';
}

// Format a float so it always fits VALUE_CHARS characters.
static void format_number(char *out, size_t n, float v)
{
  if (isnan(v) || isinf(v)) {
    snprintf(out, n, "---");
    return;
  }
  snprintf(out, n, "%.2f", v);
  if (strlen(out) > VALUE_CHARS) snprintf(out, n, "%.1f", v);
  if (strlen(out) > VALUE_CHARS) snprintf(out, n, "%.0f", v);
  if (strlen(out) > VALUE_CHARS) snprintf(out, n, "%.2e", v);
}

// ---- EMC website QR code (https://www.labemc.org/) ----
// 25x25 modules, version 2. One row per entry, bit 24 = leftmost module,
// 1 = dark. Drawn once as black modules on a white square (with quiet zone).
#define QR_N          25
#define QR_MODULE_PX  4
#define QR_QUIET      3                                  // quiet zone, in modules
#define QR_BOX        ((QR_N + 2 * QR_QUIET) * QR_MODULE_PX)   // 124 px square

static const uint32_t QR_ROWS[QR_N] = {
  0x1FD577F,
  0x1057841,
  0x174E25D,
  0x175465D,
  0x174325D,
  0x1048541,
  0x1FD557F,
  0x001F700,
  0x16E104B,
  0x19976B1,
  0x0B76C0F,
  0x0B162ED,
  0x0DD9EFB,
  0x002F569,
  0x09F27BA,
  0x128A983,
  0x07D89F2,
  0x001CD1C,
  0x1FD9D57,
  0x1052313,
  0x17493F5,
  0x175A3D3,
  0x175C84E,
  0x104EA97,
  0x1FD4C87
};

static inline bool qr_module(int r, int c)
{
  return (QR_ROWS[r] >> (QR_N - 1 - c)) & 1U;
}

static void ui_draw_qr(int16_t bx, int16_t by)
{
  gfx->fillRect(bx, by, QR_BOX, QR_BOX, COL_WHITE);   // white base + quiet zone

  for (int r = 0; r < QR_N; r++)
  {
    int c = 0;
    while (c < QR_N)
    {
      if (!qr_module(r, c)) { c++; continue; }
      int start = c;                                   // merge horizontal runs
      while (c < QR_N && qr_module(r, c)) c++;
      gfx->fillRect(bx + (QR_QUIET + start) * QR_MODULE_PX,
                    by + (QR_QUIET + r) * QR_MODULE_PX,
                    (c - start) * QR_MODULE_PX, QR_MODULE_PX, COL_BG);
    }
  }
}

// ---- static parts (drawn once) ----

static void ui_draw_header_static()
{
  gfx->fillRect(0, 0, LCD_WIDTH, 50, COL_DKBLUE);
  draw_text(15, 15, 2, COL_WHITE, COL_DKBLUE, "Unit 1 - Flowmeters 1-5");
}

static void ui_draw_footer_static()
{
  gfx->fillRect(0, 430, LCD_WIDTH, 50, COL_DKBLUE);
  draw_text(15, 445, 2, COL_WHITE, COL_DKBLUE, "EMC@IOT");
}

static void ui_draw_cards_static()
{
  gfx->fillRect(0, 50, LCD_WIDTH, 380, COL_BG);

  for (int i = 0; i < NUM_SENSORS; i++)
  {
    int x, y;
    get_slot_pos(i, x, y);
    draw_rounded_panel(x, y, CARD_W, CARD_H, COL_PANEL, COL_PANEL_LT);

    char title[24];
    snprintf(title, sizeof(title), "Flowmeter %d", i + 1);
    draw_text(x + 15, y + 12, 2, COL_WHITE, COL_PANEL, title);
    draw_text(x + 15, y + 42,  1, COL_GREY, COL_PANEL, "FLOW RATE");
    draw_text(x + 15, y + 82,  1, COL_GREY, COL_PANEL, "TOTAL FLOW");
    draw_text(x + 15, y + 122, 1, COL_GREY, COL_PANEL, "RUN TIME");
  }

  int x, y;
  get_slot_pos(SLOT_SYSTEM, x, y);
  draw_rounded_panel(x, y, CARD_W, CARD_H, COL_PANEL, COL_PANEL_LT);
  draw_text(x + 10, y + 10, 2, COL_WHITE, COL_PANEL, "System");
  draw_text(x + 10, y + 34,  1, COL_GREY, COL_PANEL, "WT32 LINK");
  draw_text(x + 10, y + 74,  1, COL_GREY, COL_PANEL, "INTERNET");
  draw_text(x + 10, y + 114, 1, COL_GREY, COL_PANEL, "LAST PACKET");

  // QR code on the right, company name (size 1 = 6 px/char, 25 chars = 150 px)
  // centred underneath it.
  const int16_t qx = x + 110;
  const int16_t qy = y + 16;
  ui_draw_qr(qx, qy);
  int16_t tx = qx + QR_BOX / 2 - 75;
  if (tx + 150 > x + CARD_W - 10)          // keep a 10 px margin to the panel edge
    tx = x + CARD_W - 10 - 150;
  draw_text(tx, qy + QR_BOX + 8, 1, COL_WHITE, COL_PANEL,
            "Electro Meter Corporation");
}

static void ui_draw_static()
{
  gfx->fillScreen(COL_BG);
  ui_draw_header_static();
  ui_draw_cards_static();
  ui_draw_footer_static();
  ui_invalidate_cache();   // the background was repainted: all fields are blank
}

static void ui_show_fatal(const char *title, const char *detail)
{
  gfx->fillRect(0, 50, LCD_WIDTH, 380, COL_BG);
  draw_text(40, 180, 4, COL_RED,   COL_BG, title);
  draw_text(40, 240, 2, COL_WHITE, COL_BG, detail);
}

// ---- dynamic parts (painted only when changed) ----

static void ui_draw_header_status(bool link_ok, bool blink)
{
  uint16_t dot = link_ok ? (blink ? COL_GREEN : COL_DKGREEN)
                         : (blink ? COL_RED   : COL_DKRED);
  gfx->fillCircle(640, 25, 8, dot);
  draw_field(g_cache[SLOT_HEADER][0], 660, 17, 2, 7,
             link_ok ? COL_GREEN : COL_RED, COL_DKBLUE,
             link_ok ? "LIVE" : "NO DATA");
}

static void ui_draw_card_values(int idx, bool conn, const FlowMeterData &m,
                                uint32_t run_sec)
{
  int x, y;
  get_slot_pos(idx, x, y);
  FieldCache *fc = g_cache[idx];

  char tmp[48];
  const int unit_x = x + 15 + VALUE_CHARS * 18 + 10;

  // ONLINE / OFFLINE badge (fixed 7 chars, right aligned inside the card)
  draw_field(fc[0], x + CARD_W - 12 - 7 * 12, y + 12, 2, 7,
             conn ? COL_GREEN : COL_RED, COL_PANEL,
             conn ? " ONLINE" : "OFFLINE");

  // FLOW RATE
  if (conn) {
    format_number(tmp, sizeof(tmp), m.flow_rate);
    draw_field(fc[1], x + 15, y + 58, 3, VALUE_CHARS, COL_CYAN, COL_PANEL, tmp);
    draw_field(fc[2], unit_x, y + 61, 2, UNIT_CHARS, COL_YELLOW, COL_PANEL, UI_FLOW_UNIT);
  } else {
    draw_field(fc[1], x + 15, y + 58, 3, VALUE_CHARS, COL_GREY, COL_PANEL, "---");
    draw_field(fc[2], unit_x, y + 61, 2, UNIT_CHARS, COL_YELLOW, COL_PANEL, "");
  }

  // TOTAL FLOW
  if (conn && !isnan(m.total_flow)) {
    format_number(tmp, sizeof(tmp), m.total_flow);
    draw_field(fc[3], x + 15, y + 98, 3, VALUE_CHARS, COL_GREEN, COL_PANEL, tmp);
    draw_field(fc[4], unit_x, y + 101, 2, UNIT_CHARS, COL_YELLOW, COL_PANEL, UI_TOTAL_UNIT);
  } else {
    draw_field(fc[3], x + 15, y + 98, 3, VALUE_CHARS, COL_GREY, COL_PANEL, "---");
    draw_field(fc[4], unit_x, y + 101, 2, UNIT_CHARS, COL_YELLOW, COL_PANEL, "");
  }

  // RUN TIME (accumulates only while the meter is ONLINE)
  snprintf(tmp, sizeof(tmp), "%02lu:%02lu:%02lu",
           (unsigned long)(run_sec / 3600UL),
           (unsigned long)((run_sec / 60UL) % 60UL),
           (unsigned long)(run_sec % 60UL));
  draw_field(fc[5], x + 15, y + 138, 3, VALUE_CHARS, COL_WHITE, COL_PANEL, tmp);
}

static void ui_draw_system_values(bool link_ok, bool any_packet,
                                  int8_t internet, uint32_t age_sec)
{
  int x, y;
  get_slot_pos(SLOT_SYSTEM, x, y);
  FieldCache *fc = g_cache[SLOT_SYSTEM];
  char tmp[24];

  // Left column: size 2, 8 characters = 96 px (x+10 .. x+106), clear of the QR.
  // WT32 link
  draw_field(fc[0], x + 10, y + 44, 2, 8,
             link_ok ? COL_GREEN : COL_RED, COL_PANEL,
             link_ok ? "OK" : "NO DATA");

  // Internet (status field of the last packet)
  if (internet == 1)
    draw_field(fc[1], x + 10, y + 84, 2, 8, COL_GREEN,  COL_PANEL, "ONLINE");
  else if (internet == 0)
    draw_field(fc[1], x + 10, y + 84, 2, 8, COL_YELLOW, COL_PANEL, "OFFLINE");
  else
    draw_field(fc[1], x + 10, y + 84, 2, 8, COL_GREY,   COL_PANEL, "---");

  // Age of the last packet
  if (!any_packet) {
    snprintf(tmp, sizeof(tmp), "---");
  } else if (age_sec > 999UL) {
    snprintf(tmp, sizeof(tmp), ">999s");
  } else {
    snprintf(tmp, sizeof(tmp), "%lus ago", (unsigned long)age_sec);
  }
  draw_field(fc[2], x + 10, y + 124, 2, 8, COL_WHITE, COL_PANEL, tmp);
}

static void ui_draw_footer_dynamic(bool sd_ok, uint32_t packets)
{
  FieldCache *fc = g_cache[SLOT_FOOTER];
  char buf[48];

  draw_field(fc[0], 290, 445, 2, 11, sd_ok ? COL_GREEN : COL_RED, COL_DKBLUE,
             sd_ok ? "SD: READY" : "SD: NO CARD");

  unsigned long s = millis() / 1000UL;
  unsigned long h = s / 3600UL;
  unsigned long m = (s % 3600UL) / 60UL;
  s = s % 60UL;
  snprintf(buf, sizeof(buf), "Up %02lu:%02lu:%02lu  Pkts %lu",
           h, m, s, (unsigned long)packets);
  draw_field(fc[1], 440, 445, 2, 28, COL_WHITE, COL_DKBLUE, buf);
}

// ============================================================
// DISPLAY TASK (core 0) - never blocks on SD / UART / replay
// ============================================================

void TaskDisplay(void *pvParameters)
{
  UiSnapshot snap;

  uint32_t running_ms[NUM_SENSORS];
  uint32_t last_conn_ms[NUM_SENSORS];
  bool     was_connected[NUM_SENSORS];

  for (int i = 0; i < NUM_SENSORS; i++)
  {
    running_ms[i]    = 0;
    last_conn_ms[i]  = 0;
    was_connected[i] = false;
  }

  int8_t   prev_link     = -1;
  uint32_t last_force_ms = millis();
  (void)last_force_ms;
  uint32_t last_tick_ms  = 0;
  bool     blink         = false;
  bool     first         = true;

  for (;;)
  {
    // Take a consistent copy of the shared data, then release the mutex
    // immediately. If it is busy, just try again on the next poll.
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) == pdTRUE)
    {
      memcpy(&snap, &shared_ui, sizeof(snap));
      xSemaphoreGive(dataMutex);
    }
    else
    {
      vTaskDelay(pdMS_TO_TICKS(UI_POLL_MS));
      continue;
    }

    // Sampled AFTER the copy, so now >= every timestamp inside snap.
    uint32_t now = millis();

#if UI_FORCE_REFRESH_MS > 0
    // Optional full repaint (disabled by default).
    if (now - last_force_ms >= UI_FORCE_REFRESH_MS)
    {
      last_force_ms = now;
      ui_invalidate_cache();
    }
#endif

    // ---- flowmeter cards (each field repaints only if it changed) ----
    for (int i = 0; i < NUM_SENSORS; i++)
    {
      const FlowMeterData &m = snap.sensors[i];

      bool conn = m.has_data && ((uint32_t)(now - m.last_rx_ms) < FLOW_STALE_MS);

      if (conn && !was_connected[i])
        last_conn_ms[i] = m.last_rx_ms;
      else if (!conn && was_connected[i])
        running_ms[i] += (uint32_t)(m.last_rx_ms - last_conn_ms[i]);
      was_connected[i] = conn;

      uint32_t run_ms  = running_ms[i] + (conn ? (uint32_t)(now - last_conn_ms[i]) : 0UL);
      uint32_t run_sec = run_ms / 1000UL;

      ui_draw_card_values(i, conn, m, run_sec);
    }

    // ---- system panel ----
    bool     link_ok = snap.any_packet &&
                       ((uint32_t)(now - snap.last_packet_ms) < LINK_TIMEOUT_MS);
    uint32_t age_sec = snap.any_packet ? (uint32_t)(now - snap.last_packet_ms) / 1000UL : 0;

    ui_draw_system_values(link_ok, snap.any_packet, snap.internet_status, age_sec);

    // ---- 1 Hz heartbeat + footer ----
    bool tick = first || (now - last_tick_ms >= 1000UL);
    if (tick)
    {
      last_tick_ms = now;
      blink = !blink;
      ui_draw_footer_dynamic(snap.sd_ok, snap.packet_count);
    }
    if (tick || (int8_t)link_ok != prev_link)
      ui_draw_header_status(link_ok, blink);
    prev_link = link_ok ? 1 : 0;

    first = false;
    vTaskDelay(pdMS_TO_TICKS(UI_POLL_MS));
  }
}

// ============================================================
// SETUP
// ============================================================

bool initializeDisplay()
{
  if (!gfx->begin())
  {
    Serial.println("[ERROR] Display init failed. Logger continues without display.");
    return false;
  }

  gfx->fillScreen(COL_BG);
  ui_draw_static();
  ch422gSetPin(EXIO_LCD_BL, true);   // backlight on only after the first frame

  Serial.println("[LCD] Display ready (800x480).");
  return true;
}

// The RGB panel's DMA interrupt is allocated on the core that calls
// gfx->begin(). Initialise it from a task pinned to core 0 so that interrupt
// stays away from loop() (core 1), which does the SD and UART work.
static volatile bool displayInitDone = false;
static volatile bool displayInitOk   = false;

static void displayInitTask(void *pvParameters)
{
  displayInitOk   = initializeDisplay();
  displayInitDone = true;
  vTaskDelete(NULL);
}

void haltForever()
{
  while (true)
  {
    delay(1000);
  }
}

void setup()
{
  // USB CDC/debug serial.
  // Enable "USB CDC On Boot" in Arduino IDE.
  Serial.begin(115200);

  delay(500);

  Serial.println();
  Serial.println("================================================");
  Serial.println(" WAVESHARE ESP32-S3-LCD-7 FLOW LOGGER + DASHBOARD");
  Serial.println(" WITHOUT TOUCH");
  Serial.println("================================================");

  dataMutex = xSemaphoreCreateMutex();
  if (dataMutex == NULL)
  {
    Serial.println("[FATAL] Mutex creation failed.");
    haltForever();
  }
  uiResetShared();

  // I2C + CH422G first (LCD reset, SD chip-select, USB select).
  if (!initializeBoardIO())
  {
    Serial.println("[FATAL] Board I/O initialization failed.");
    haltForever();
  }

  // Display next (from core 0, see displayInitTask), so SD errors can be
  // shown on screen. Wait for it, but never hang forever.
  xTaskCreatePinnedToCore(displayInitTask, "DispInit", 8192, NULL, 1, NULL, 0);
  {
    uint32_t t0 = millis();
    while (!displayInitDone && (millis() - t0) < 10000UL)
      delay(10);
  }
  displayReady = displayInitDone && displayInitOk;
  if (!displayReady)
    Serial.println("[LCD] Display not available. Logger continues without it.");

  sdReady = initializeSD();
  uiSetSdOk(sdReady);

  if (!sdReady)
  {
    Serial.println("[FATAL] SD initialization failed.");
    if (displayReady)
    {
      ui_show_fatal("SD CARD ERROR", "Insert / reseat the SD card and reset the board.");
      ui_draw_footer_dynamic(false, 0);
    }
    haltForever();
  }

  createLogFileIfNeeded();

  // GPIO8/GPIO9 were used by Wire for CH422G/SD initialization. No further
  // I2C transactions are needed after setup (the CH422G latches its outputs),
  // so release the bus before the UART is configured.
  Wire.end();

  // The RX buffer must be enlarged BEFORE begin().
  WT32Serial.setRxBufferSize(WT32_RX_BUFFER_BYTES);
  WT32Serial.begin(
    WT32_BAUD,
    SERIAL_8N1,
    WT32_HARDWARE_RX,
    WT32_HARDWARE_TX
  );
  Serial.printf("[UART] WT32 hardware UART1 @ %d baud, RX=GPIO%d TX=GPIO%d\n",
                WT32_BAUD, WT32_HARDWARE_RX, WT32_HARDWARE_TX);

  // Preserve the existing one-way ESP8266 connection, but route it through
  // hardware UART2. GPIO6 is TX-only; the ESP8266 still uses its existing
  // software-serial RX pin and baud rate.
  ThresholdSerial.begin(
    THRESHOLD_HARDWARE_BAUD,
    SERIAL_8N1,
    -1,
    THRESHOLD_HARDWARE_TX
  );
  Serial.println("[ESP8266] GPIO6 hardware UART2 TX -> GPIO14/D5 software RX @ 9600 baud");

  // Send startup synchronization after initialization. Keep the live state
  // unsynchronized so the first FLOW packet sends its current code once,
  // including code 0 when all flowmeters are below the threshold.
  ThresholdSerial.println(0);
  ThresholdSerial.flush();
  lastThresholdCode = -1;
  Serial.println("[ESP8266] Startup threshold code 0 sent.");

  // Start the dashboard last. From here on only TaskDisplay draws.
  if (displayReady)
  {
    xTaskCreatePinnedToCore(TaskDisplay, "Display", 8192, NULL, 1, NULL, 0);
  }

  Serial.println("[SYSTEM] Ready.");
  Serial.println("================================================");
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
  processWT32UART();
  delay(1);   // yield; at 115200 baud the 4 KB RX buffer is never at risk
}
