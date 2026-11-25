/*
  WAVESHARE ESP32-S3-Touch-LCD-7 / ESP32-S3-LCD-7 - VERSION 4
  WITHOUT TOUCH - FLOW DATA LOGGER

  Hardware:
    Waveshare ESP32-S3-Touch-LCD-7 (without touch)
    WT32-ETH01
    Micro-SD / TF card

  WT32 <-> Waveshare hardware UART:
    WT32 GPIO17 TXD2  -> Waveshare GPIO8 (hardware UART RX)
    WT32 GPIO5  RXD2  <- Waveshare GPIO9 (hardware UART TX)
    GND                -> GND

  ESP8266 threshold output:
    Waveshare GPIO6 (hardware-UART2 TX) -> ESP8266 GPIO14/D5 (software RX)
    Common GND                           -> ESP8266 GND

  UART:
    WT32 hardware UART1 routed through the ESP32-S3 GPIO matrix: 115200 8N1
      GPIO8 = RX from WT32
      GPIO9 = TX to WT32

    GPIO8/GPIO9 are initialized for CH422G I2C first. After SD setup,
    I2C is released and those pins are reused for the WT32 hardware UART.

    GPIO6 is routed to the TX output of hardware UART2. It is transmit-only;
    no RX pin is assigned for the ESP8266 link.

  SD:
    MOSI = GPIO11
    SCK  = GPIO12
    MISO = GPIO13
    CS   = CH422G EXIO4
    CH422G I2C:
      SDA = GPIO8
      SCL = GPIO9

  CSV:
    Timestamp,F1,F2,F3,F4,F5,Sent

  STATUS=0:
    Store the flow packet in DATALOG.CSV with Sent=0.

  STATUS=1:
    Only when status changes from 0 -> 1, send unsent records to WT32
    one at a time. Mark a row Sent=1 only after WT32 acknowledges that
    the Flask HTTP POST succeeded.

  NOTE:
    Timestamp is supplied by the client device as its UTC epoch value.
    The logger stores and replays that value without replacing it with
    the ESP32-S3 or server time.
*/

#include <Arduino.h>
#include <Wire.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>

// ---------------- UART ----------------

#define WT32_HARDWARE_RX 8   // Waveshare RX from WT32 GPIO17 TX
#define WT32_HARDWARE_TX 9   // Waveshare TX to WT32 GPIO5 RX
#define WT32_BAUD 115200
HardwareSerial WT32Serial(1);

// One-way hardware UART to ESP8266. The ESP32-S3 only transmits threshold
// codes, so UART2 is transmit-only and no RX pin is assigned.
#define THRESHOLD_HARDWARE_TX 6
#define THRESHOLD_HARDWARE_BAUD 9600
HardwareSerial ThresholdSerial(2);

// ---------------- SD / CH422G ----------------

#define CH422G_SDA 8
#define CH422G_SCL 9

#define SD_MOSI 11
#define SD_SCK  12
#define SD_MISO 13

#define CH422G_MODE_ADDR 0x24
#define CH422G_OUT_ADDR  0x38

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

bool initializeSD()
{
  Serial.println("[SD] Initializing CH422G using Arduino Wire...");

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

  // Board control states.
  // EXIO4 = SD_CS, active LOW.
  // EXIO5 = USB_SEL, LOW = USB mode.
  ch422gOutputState = 0;
  ch422gOutputState |= (1U << 1);  // TP_RST high
  ch422gOutputState |= (1U << 2);  // LCD backlight high
  ch422gOutputState |= (1U << 3);  // LCD reset high
  ch422gOutputState &= ~(1U << EXIO_SD_CS);
  ch422gOutputState &= ~(1U << EXIO_USB_SEL);

  if (!ch422gWriteOutputs()) {
    Serial.println("[ERROR] CH422G output setup failed.");
    return false;
  }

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
// SETUP
// ============================================================

void setup()
{
  // USB CDC/debug serial.
  // Enable "USB CDC On Boot" in Arduino IDE.
  Serial.begin(115200);

  delay(500);

  Serial.println();
  Serial.println("================================================");
  Serial.println(" WAVESHARE ESP32-S3-LCD-7 FLOW LOGGER");
  Serial.println(" WITHOUT TOUCH");
  Serial.println("================================================");

  Serial.println("[UART] WT32 hardware-UART connection:");
  Serial.println("  Waveshare GPIO9 TX -> WT32 GPIO5 RX");
  Serial.println("  Waveshare GPIO8 RX <- WT32 GPIO17 TX");

  sdReady = initializeSD();

  if (!sdReady)
  {
    Serial.println("[FATAL] SD initialization failed.");

    while (true)
    {
      delay(1000);
    }
  }

  createLogFileIfNeeded();

  // GPIO8/GPIO9 were used by Wire for CH422G/SD initialization. No further
  // I2C transactions are needed after setup, so release the bus before
  // reusing the same pins for the WT32 hardware UART.
  Wire.end();

  WT32Serial.begin(
    WT32_BAUD,
    SERIAL_8N1,
    WT32_HARDWARE_RX,
    WT32_HARDWARE_TX
  );
  Serial.printf("[UART] WT32 hardware UART1 @ %d baud, GPIO8 RX/GPIO9 TX\n",
                WT32_BAUD);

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

  Serial.println("[SYSTEM] Ready.");
  Serial.println("================================================");
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
  processWT32UART();
}

