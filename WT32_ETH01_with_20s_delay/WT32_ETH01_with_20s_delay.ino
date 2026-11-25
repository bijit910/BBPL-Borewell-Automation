/*
 * WT32-ETH01 UDP gateway + Waveshare ESP32-S3 SD-card bridge
 * -----------------------------------------------------------
 * This is the replacement WT32 sketch. It uses the same UART data format as
 * the Waveshare ESP32-S3 SD logger plus ACK/NACK replies for reliable replay.
 *
 * WT32 -> Waveshare UART (GPIO17 TX, GPIO5 RX):
 *   FLOW,timestamp,F1,F2,F3,F4,F5,status
 *
 * For a WT32 UDP FlowPacket, the five fields are mapped as follows:
 *   F1 = flow_rate
 *   F2 = volume
 *   F3 = client-generated utc_epoch
 *   F4 = sequence number
 *   F5 = slave_id
 *
 * This preserves the existing Waveshare SD logger data format. When status
 * is 0, the Waveshare board stores the row. When
 * status changes to 1, it returns its unsent rows as:
 *   DATA,timestamp,F1,F2,F3,F4,F5
 *
 * WT32 parses each returned DATA row and posts it to the PC cloud server.
 * A DATA row is acknowledged to the Waveshare only after the HTTP POST
 * succeeds.  This prevents the SD logger from marking data as sent while
 * the Flask server is unavailable.
 *
 * Serial commands:
 *   0       internet unavailable; subsequent flow data is sent to SD
 *   1       internet available; asks SD board to return unsent data
 *   1 <id>  retain the original local-generator command
 *   stop    stop the original local generator
 *
 * Live HTTP ownership:
 *   The Python client posts live samples directly to Flask. WT32 does not
 *   duplicate those live HTTP posts; it posts only DATA rows replayed from
 *   the SD card. This keeps UDP reception responsive and avoids duplicates.
 *
 * Note: The original sketch used "0" to stop the local generator. In this
 * bridge sketch, "0" is reserved for the requested internet-status signal;
 * use "stop" when the local generator must be stopped.
 */

#include <ETH.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <HardwareSerial.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

// ---------------- LAN8720 pins for WT32-ETH01 ----------------
#define ETH_PHY_TYPE   ETH_PHY_LAN8720
#define ETH_PHY_ADDR   1
#define ETH_PHY_MDC    23
#define ETH_PHY_MDIO   18
#define ETH_PHY_POWER  16
#define ETH_CLK_MODE   ETH_CLOCK_GPIO0_IN

// ---------------- UART to Waveshare ESP32-S3 -----------------
#define WAVESHARE_UART_RX 5    // WT32 RXD2 <- Waveshare UART TX
#define WAVESHARE_UART_TX 17   // WT32 TXD2 -> Waveshare UART RX
#define WAVESHARE_BAUD     115200

// The Waveshare shares GPIO8/GPIO9 between its I2C bus (display/SD setup) and
// this UART. If GPIO17 idles high while the Waveshare is still doing I2C, the
// display fails to start. So the UART is NOT started until this delay after
// power-up; until then GPIO17 stays an unconfigured (high-impedance) input.
#define WAVESHARE_UART_START_DELAY_MS 20000UL

// ---------------- Static network config ----------------------
static IPAddress local_ip (192, 168, 0, 172);
static IPAddress gateway  (192, 168, 0, 1);
static IPAddress subnet   (255, 255, 255, 0);
static IPAddress dns1     (192, 168, 0, 1);
static IPAddress dns2     (8, 8, 8, 8);

// ---------------- PC flow_server (HTTP) ----------------------
static const char*     SERVER_HOST = "192.168.0.242";
static const uint16_t  SERVER_PORT = 5000;
static const char*     SERVER_PATH = "/api/flow";

// ---------------- UDP receiver -------------------------------
static const uint16_t UDP_PORT = 4210;

// ---------------- Local flowmeter defaults -------------------
#define DEFAULT_LOCAL_ID  4
#define SEND_INTERVAL_MS  5000UL
#define IST_OFFSET_SEC    19800

// ---------------- Packet (UDP RX only) ------------------------
#pragma pack(push, 1)
struct FlowPacket {
  uint8_t  slave_id;
  float    flow_rate;
  float    volume;
  uint32_t utc_epoch;
  uint32_t seq;
};
#pragma pack(pop)

// ---------------- Slot table ---------------------------------
struct Slot {
  bool     used    = false;
  uint8_t  id      = 0;
  float    flow    = 0;
  float    volume  = 0;
  uint32_t utc     = 0;
  uint32_t seq     = 0;
  uint32_t last_rx = 0;
  IPAddress from;
};

static const int MAX_SLOTS = 16;
Slot slots[MAX_SLOTS];

// ---------------- Globals ------------------------------------
WiFiUDP udp;
WebServer http(80);
HardwareSerial WaveshareSerial(2);

struct ReplayRecord {
  uint8_t  id;
  float    flow;
  float    volume;
  uint32_t utc;
  uint32_t seq;
};

static const UBaseType_t REPLAY_QUEUE_LENGTH = 8;
QueueHandle_t replay_queue = nullptr;
SemaphoreHandle_t waveshare_tx_mutex = nullptr;

bool        waveshare_uart_ready = false;   // set once the delayed UART start ran
bool        internet_available = true;
bool        local_running      = false;
uint8_t     local_id           = DEFAULT_LOCAL_ID;
uint32_t    last_send          = 0;
uint32_t    seq_local          = 0;
String      cmd_buf            = "";
String      waveshare_line     = "";

// ============================================================
// Gateway helpers

Slot* findSlot(uint8_t id) {
  for (int i = 0; i < MAX_SLOTS; ++i) {
    if (slots[i].used && slots[i].id == id) return &slots[i];
  }
  return nullptr;
}

Slot* allocSlot(uint8_t id) {
  Slot* s = findSlot(id);
  if (s) return s;

  for (int i = 0; i < MAX_SLOTS; ++i) {
    if (!slots[i].used) {
      slots[i].used = true;
      slots[i].id = id;
      return &slots[i];
    }
  }
  return nullptr;
}

String fmtIST(uint32_t utc) {
  if (utc < 1600000000UL) return String("--:--:--");

  time_t t = (time_t)(utc + IST_OFFSET_SEC);
  struct tm tmv;
  gmtime_r(&t, &tmv);

  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d",
           tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
  return String(buf);
}

String wireTimestamp(uint32_t utc) {
  // Preserve the timestamp generated by the client device exactly. The
  // numeric UTC epoch is the authoritative event timestamp throughout the
  // UDP -> UART -> SD -> replay -> HTTP path.
  return String(utc);
}

// ============================================================
// UART protocol to the unchanged Waveshare SD logger

void sendWaveshareText(const char* text) {
  // UART not started yet (see WAVESHARE_UART_START_DELAY_MS): do not touch it.
  if (!waveshare_uart_ready) return;

  if (waveshare_tx_mutex != nullptr) {
    xSemaphoreTake(waveshare_tx_mutex, portMAX_DELAY);
  }

  WaveshareSerial.print(text);

  if (waveshare_tx_mutex != nullptr) {
    xSemaphoreGive(waveshare_tx_mutex);
  }
}

void sendFlowToWaveshare(uint8_t id, float flow, float volume,
                         uint32_t utc, uint32_t seq, uint8_t status) {
  // The existing logger expects exactly:
  // FLOW,timestamp,F1,F2,F3,F4,F5,STATUS
  // See the mapping in the file header.
  char line[128];
  snprintf(line, sizeof(line), "FLOW,%s,%.4f,%.4f,%lu,%lu,%u,%u\n",
           wireTimestamp(utc).c_str(),
           flow, volume,
           (unsigned long)utc,
           (unsigned long)seq,
           id, status);
  sendWaveshareText(line);
}

void sendInternetRestoredSignal() {
  // The existing SD sketch synchronizes on a 0 -> 1 status transition.
  // A zero-valued FLOW row with STATUS=1 is a control packet; the SD sketch
  // does not store it because it enters its status==1 branch.
  // This is only a mode-control packet; it is not a flow record and carries
  // no WT32-generated event timestamp.
  sendFlowToWaveshare(0, 0.0f, 0.0f, 0, 0, 1);
  Serial.println("[UART] Sent internet-restored signal to Waveshare.");
}

bool parseReturnedData(const String& line,
                       uint8_t& id, float& flow, float& volume,
                       uint32_t& utc, uint32_t& seq) {
  if (!line.startsWith("DATA,")) return false;

  // DATA,timestamp,F1,F2,F3,F4,F5
  String fields[7];
  int start = 0;

  for (int i = 0; i < 6; ++i) {
    int comma = line.indexOf(',', start);
    if (comma < 0) return false;
    fields[i] = line.substring(start, comma);
    start = comma + 1;
  }
  fields[6] = line.substring(start);

  if (fields[0] != "DATA") return false;

  flow = fields[2].toFloat();
  volume = fields[3].toFloat();
  utc = (uint32_t)fields[4].toInt();
  seq = (uint32_t)fields[5].toInt();
  id = (uint8_t)fields[6].toInt();

  return fields[2].length() > 0 && fields[3].length() > 0 &&
         fields[4].length() > 0 && fields[5].length() > 0 &&
         fields[6].length() > 0 && id > 0;
}

// ============================================================
// HTTP client

bool postToServer(uint8_t id, float flow, float volume,
                  uint32_t utc, uint32_t seq) {
  HTTPClient httpCli;
  String url = String("http://") + SERVER_HOST + ":" +
               SERVER_PORT + SERVER_PATH;

  if (!httpCli.begin(url)) {
    Serial.println("[HTTP] begin() failed");
    return false;
  }

  // Keep the gateway responsive while the Flask server is unavailable.
  httpCli.setTimeout(1500);
  httpCli.addHeader("Content-Type", "application/json");
  httpCli.addHeader("Accept", "application/json");

  String body = "{";
  body += "\"slave_id\":"  + String(id)        + ",";
  body += "\"flow_rate\":" + String(flow, 4)   + ",";
  body += "\"volume\":"    + String(volume, 4) + ",";
  body += "\"utc\":"       + String(utc)       + ",";
  body += "\"seq\":"       + String(seq)       + ",";
  // Do not use WT32 time here. This is the original client timestamp.
  body += "\"timestamp\":" + String(utc);
  body += "}";

  int code = httpCli.POST((uint8_t*)body.c_str(), body.length());
  if (code > 0) {
    Serial.printf("[HTTP] POST id=%u seq=%lu -> %d\n",
                  id, (unsigned long)seq, code);
  } else {
    Serial.printf("[HTTP] POST failed: %s\n",
                  httpCli.errorToString(code).c_str());
  }

  httpCli.end();
  return code >= 200 && code < 300;
}

void sendReplayReply(uint8_t id, uint32_t seq, bool ok) {
  char line[64];
  if (ok) {
    snprintf(line, sizeof(line), "ACK,%u,%lu\n",
             id, (unsigned long)seq);
  } else {
    snprintf(line, sizeof(line), "NACK,%u,%lu\n",
             id, (unsigned long)seq);
  }
  sendWaveshareText(line);
}

void replayHttpTask(void*) {
  ReplayRecord record;

  for (;;) {
    if (xQueueReceive(replay_queue, &record, portMAX_DELAY) != pdTRUE) {
      continue;
    }

    bool ok = postToServer(record.id, record.flow, record.volume,
                           record.utc, record.seq);
    sendReplayReply(record.id, record.seq, ok);

    if (!ok) {
      Serial.printf("[REPLAY] HTTP failed; DATA retained on SD id=%u seq=%lu\n",
                    record.id, (unsigned long)record.seq);
    }
  }
}

void processWaveshareUART() {
  if (!waveshare_uart_ready) return;

  while (WaveshareSerial.available()) {
    char c = (char)WaveshareSerial.read();

    if (c == '\n') {
      waveshare_line.trim();

      if (waveshare_line.startsWith("DATA,")) {
        uint8_t id;
        float flow;
        float volume;
        uint32_t utc;
        uint32_t seq;

        if (parseReturnedData(waveshare_line, id, flow, volume, utc, seq)) {
          Serial.printf("[SD->WT32] DATA id=%u flow=%.2f vol=%.2f seq=%lu\n",
                        id, flow, volume, (unsigned long)seq);

          ReplayRecord record = {id, flow, volume, utc, seq};
          if (replay_queue == nullptr ||
              xQueueSend(replay_queue, &record, 0) != pdTRUE) {
            Serial.println("[REPLAY] Queue full; returning NACK.");
            sendReplayReply(id, seq, false);
          } else {
            Serial.println("[REPLAY] Queued for HTTP delivery.");
          }
        } else {
          Serial.print("[UART] Invalid DATA packet: ");
          Serial.println(waveshare_line);
        }
      } else if (waveshare_line.startsWith("END_OFFLINE_DATA")) {
        if (waveshare_line.indexOf("INCOMPLETE") >= 0)
          Serial.println("[SD->WT32] Offline-data replay incomplete; rows retained.");
        else
          Serial.println("[SD->WT32] Offline-data replay finished.");
      } else if (waveshare_line.length() > 0) {
        Serial.print("[WAVESHARE] ");
        Serial.println(waveshare_line);
      }

      waveshare_line = "";
    } else if (c != '\r') {
      waveshare_line += c;
      if (waveshare_line.length() > 220) {
        Serial.println("[ERROR] Waveshare UART line too long.");
        waveshare_line = "";
      }
    }
  }
}

// Starts the Waveshare UART once WAVESHARE_UART_START_DELAY_MS has elapsed
// since power-up. Called from loop(), so Ethernet/NTP/UDP/HTTP start normally
// in the meantime. Until then GPIO17 is left untouched (high impedance).
void startWaveshareUartIfDue() {
  if (waveshare_uart_ready) return;
  if (millis() < WAVESHARE_UART_START_DELAY_MS) return;

  WaveshareSerial.begin(
    WAVESHARE_BAUD,
    SERIAL_8N1,
    WAVESHARE_UART_RX,
    WAVESHARE_UART_TX
  );
  waveshare_uart_ready = true;

  Serial.println("[UART] Waveshare UART started after startup delay.");
  Serial.println("[UART] Waveshare link: WT32 GPIO17 TX -> Waveshare RX");
  Serial.println("[UART]                  WT32 GPIO5 RX <- Waveshare TX");

  // Initialize the SD logger's status state. This is harmless if its status
  // is already 1, and allows it to replay any rows left from a prior boot.
  // It must be sent here (not at the end of setup) because the UART did not
  // exist earlier and the packet would have been lost.
  if (internet_available) {
    sendInternetRestoredSignal();
  }
}

// ============================================================
// Existing HTTP dashboard

String pageHtml() {
  String h;
  h += F("<!doctype html><html><head><meta charset='utf-8'>"
         "<meta http-equiv='refresh' content='2'>"
         "<title>WT32 Flowmeter Gateway</title>"
         "<style>"
         "body{font-family:system-ui,Arial;margin:24px;background:#f4f6f8}"
         "h1{margin-top:0}"
         "table{border-collapse:collapse;width:100%;background:#fff;"
         "box-shadow:0 1px 3px rgba(0,0,0,.1)}"
         "th,td{padding:8px 12px;border-bottom:1px solid #e6e6e6;text-align:left}"
         "th{background:#2c3e50;color:#fff}"
         "tr:hover{background:#f0f7ff}.local{background:#fff8e1}"
         "code{background:#eef;padding:1px 5px;border-radius:3px}"
         "</style></head><body>");
  h += F("<h1>WT32 Flowmeter Gateway</h1>");
  h += "<p>IP: " + ETH.localIP().toString();
  h += " | Uptime: " + String(millis() / 1000);
  h += " s | Internet signal: <b>";
  h += internet_available ? "1 (AVAILABLE)" : "0 (UNAVAILABLE)";
  h += "</b></p>";

  h += "<p>PC server: <code>http://";
  h += SERVER_HOST;
  h += ":" + String(SERVER_PORT) + SERVER_PATH + "</code></p>";

  h += F("<table><tr><th>Flowmeter</th><th>Flow (m³/h)</th>"
         "<th>Volume (m³)</th><th>IST</th><th>Seq</th>"
         "<th>Age (s)</th><th>Source</th></tr>");

  uint32_t now = millis();
  for (int i = 0; i < MAX_SLOTS; ++i) {
    Slot& s = slots[i];
    if (!s.used) continue;

    uint32_t age = (now - s.last_rx) / 1000;
    bool isLocal = (s.id == local_id);

    h += isLocal ? "<tr class='local'>" : "<tr>";
    h += "<td><b>" + String(s.id) + "</b>";
    if (isLocal) h += " (LOCAL)";
    h += "</td>";
    h += "<td>" + String(s.flow, 2) + "</td>";
    h += "<td>" + String(s.volume, 2) + "</td>";
    h += "<td>" + fmtIST(s.utc) + "</td>";
    h += "<td>" + String(s.seq) + "</td>";
    h += "<td>" + String(age) + "</td>";
    h += "<td>" + (isLocal ? String("LOCAL") : s.from.toString()) + "</td>";
    h += "</tr>";
  }

  h += F("</table></body></html>");
  return h;
}

void handleRoot() {
  http.send(200, "text/html", pageHtml());
}

void handleJson() {
  String j = "[";
  bool first = true;

  for (int i = 0; i < MAX_SLOTS; ++i) {
    Slot& s = slots[i];
    if (!s.used) continue;
    if (!first) j += ",";
    first = false;

    j += "{\"id\":" + String(s.id) +
         ",\"flow\":" + String(s.flow, 3) +
         ",\"volume\":" + String(s.volume, 3) +
         ",\"utc\":" + String(s.utc) +
         ",\"seq\":" + String(s.seq) +
         ",\"age_s\":" + String((millis() - s.last_rx) / 1000) + "}";
  }

  j += "]";
  http.send(200, "application/json", j);
}

// ============================================================
// Serial commands

void setInternetAvailability(bool available) {
  internet_available = available;

  Serial.printf("[MODE] Internet signal = %u\n", available ? 1 : 0);

  if (available) {
    sendInternetRestoredSignal();
  }
}

void startLocalGeneratorFromCommand(const String& rest) {
  long v = rest.toInt();
  if (v < 1 || v > 255) {
    Serial.println("Invalid id (must be 1..255)");
    return;
  }

  local_id = (uint8_t)v;
  if (!local_running) {
    local_running = true;
    last_send = 0;
    Serial.printf("Local state: RUNNING as flowmeter #%u\n", local_id);
  } else {
    Serial.printf("Local id changed to #%u\n", local_id);
  }
}

void handleSerialCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  // Requested internet-status signals.
  if (line == "0") {
    setInternetAvailability(false);
    return;
  }
  if (line == "1") {
    setInternetAvailability(true);
    return;
  }

  // Original local-generator command remains available as "1 <id>".
  if (line.startsWith("1 ")) {
    String rest = line.substring(1);
    rest.trim();
    startLocalGeneratorFromCommand(rest);
    return;
  }

  if (line.equalsIgnoreCase("stop")) {
    local_running = false;
    Serial.println("Local state: STOPPED");
    return;
  }

  Serial.println("Commands: 0 | 1 | 1 <id> | stop");
}

void processSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      handleSerialCommand(cmd_buf);
      cmd_buf = "";
    } else {
      cmd_buf += (char)c;
      if (cmd_buf.length() > 32) cmd_buf = "";
    }
  }
}

// ============================================================
// Setup and loop

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== WT32-ETH01 UDP Gateway + Waveshare SD Bridge ===");

  // NOTE: WaveshareSerial.begin() is intentionally NOT called here.
  // It is started from loop() after WAVESHARE_UART_START_DELAY_MS so that
  // GPIO17 does not drive the Waveshare's I2C data line during its startup.
  waveshare_tx_mutex = xSemaphoreCreateMutex();
  replay_queue = xQueueCreate(REPLAY_QUEUE_LENGTH, sizeof(ReplayRecord));
  if (waveshare_tx_mutex == nullptr || replay_queue == nullptr) {
    Serial.println("[FATAL] Cannot initialize UART/HTTP replay resources.");
    while (true) delay(1000);
  }
  xTaskCreate(
    replayHttpTask,
    "replay-http",
    8192,
    nullptr,
    1,
    nullptr
  );
  Serial.printf("[UART] Waveshare UART will start %lu s after power-up.\n",
                (unsigned long)(WAVESHARE_UART_START_DELAY_MS / 1000UL));

  // ---- Ethernet ----
  if (!ETH.begin(ETH_PHY_TYPE, ETH_PHY_ADDR, ETH_PHY_MDC, ETH_PHY_MDIO,
                 ETH_PHY_POWER, ETH_CLK_MODE)) {
    Serial.println("ETH.begin() failed");
  }
  ETH.config(local_ip, gateway, subnet, dns1, dns2);

  Serial.print("Waiting for link");
  unsigned long t0 = millis();
  while (!ETH.linkUp() && millis() - t0 < 20000) {
    Serial.print(".");
    delay(300);
  }
  Serial.println();
  Serial.print("ETH IP : "); Serial.println(ETH.localIP());
  Serial.print("GW     : "); Serial.println(ETH.gatewayIP());
  Serial.print("Mask   : "); Serial.println(ETH.subnetMask());

  // ---- NTP (UTC) ----
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  Serial.print("Syncing NTP");
  t0 = millis();
  while (time(nullptr) < 1600000000UL && millis() - t0 < 10000) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();
  time_t now = time(nullptr);
  Serial.printf("NTP: %s\n", now > 1600000000UL ? "OK" : "FAILED (utc=0)");

  if (udp.begin(UDP_PORT)) Serial.printf("UDP RX : 0.0.0.0:%u\n", UDP_PORT);
  else Serial.println("UDP begin failed");

  http.on("/", handleRoot);
  http.on("/data", handleJson);
  http.begin();
  Serial.println("HTTP   : :80");

  Serial.printf("HTTP TX: -> http://%s:%u%s\n",
                SERVER_HOST, SERVER_PORT, SERVER_PATH);
  Serial.println("Commands: 0=offline, 1=online, 1 <id>=start local, stop");
  Serial.print("Dashboard: http://");
  Serial.println(ETH.localIP());

  // The initial "internet restored" signal is sent by
  // startWaveshareUartIfDue() once the delayed UART start has happened.
}

void loop() {
  startWaveshareUartIfDue();
  http.handleClient();
  processSerial();
  processWaveshareUART();

  // ---- UDP RX from PC clients ----
  // Print a diagnostic for every datagram.  UDP sendto() succeeding on the
  // PC only proves that the PC handed the datagram to its network stack; it
  // does not prove that this WT32 received it.
  int sz = udp.parsePacket();
  if (sz > 0) {
    IPAddress sender = udp.remoteIP();
    Serial.printf("[UDP] datagram from %s:%u, %d bytes\n",
                  sender.toString().c_str(), udp.remotePort(), sz);

    if (sz != (int)sizeof(FlowPacket)) {
      // Drain an incompatible datagram so it cannot remain pending.
      uint8_t discard[64];
      while (udp.available()) udp.read(discard, sizeof(discard));
      Serial.printf("[UDP] ignored: expected exactly %u bytes\n",
                    (unsigned)sizeof(FlowPacket));
    } else {
      FlowPacket pkt;
      int n = udp.read((char*)&pkt, sizeof(pkt));

      if (n == sizeof(pkt)) {
        Slot* s = allocSlot(pkt.slave_id);
        if (s) {
          s->flow = pkt.flow_rate;
          s->volume = pkt.volume;
          s->utc = pkt.utc_epoch;
          s->seq = pkt.seq;
          s->last_rx = millis();
          s->from = udp.remoteIP();

          Serial.printf("[RX] from %s id=%u flow=%.2f vol=%.2f ist=%s seq=%lu\n",
                        s->from.toString().c_str(), pkt.slave_id,
                        pkt.flow_rate, pkt.volume,
                        fmtIST(pkt.utc_epoch).c_str(),
                        (unsigned long)pkt.seq);

        sendFlowToWaveshare(pkt.slave_id, pkt.flow_rate, pkt.volume,
                            pkt.utc_epoch, pkt.seq,
                            internet_available ? 1 : 0);
      }
      } else {
        Serial.printf("[UDP] read failed: got %d of %u bytes\n",
                      n, (unsigned)sizeof(FlowPacket));
      }
    }
  }

  // ---- Original local generator, now routed according to 0/1 status ----
  if (local_running && millis() - last_send >= SEND_INTERVAL_MS) {
    last_send = millis();
    seq_local++;

    float flow = random(0, 501) / 10.0f;
    float volume = random(0, 4000) / 10.0f;
    uint32_t utc = (uint32_t)time(nullptr);
    if (utc < 1600000000UL) utc = 0;

    Slot* s = allocSlot(local_id);
    if (s) {
      s->flow = flow;
      s->volume = volume;
      s->utc = utc;
      s->seq = seq_local;
      s->last_rx = millis();
      s->from = ETH.localIP();
    }

    sendFlowToWaveshare(local_id, flow, volume, utc, seq_local,
                        internet_available ? 1 : 0);
  }
}
