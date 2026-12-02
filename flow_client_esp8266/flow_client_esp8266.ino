/*
 * ESP8266 Flowmeter Simulator - WT32-ETH01 UDP client + HTTP (Flask) forwarder
 * ---------------------------------------------------------------------------
 * Port of flow_client_threshold_10s.py (PC / Tkinter) to the ESP8266.
 *
 *  - Joins the router over Wi-Fi (STA mode, 2.4 GHz only).
 *  - Every INTERVAL_MS sends a 17-byte UDP packet to the WT32-ETH01:
 *        uint8   slave_id
 *        float32 flow_rate   (m3/h)
 *        float32 volume      (m3)
 *        uint32  utc_epoch   (0 if the clock is not synced)
 *        uint32  seq
 *    (little-endian, packed - identical to the Python "<BffII" layout)
 *  - Queues the same sample and POSTs it as JSON to the Flask endpoint.
 *  - Flow is random but stays on one side of 25 m3/h for at least 10 s.
 *
 * Board : NodeMCU 1.0 (ESP-12E) or Generic ESP8266 module
 * Core  : ESP8266 Arduino core 2.7.x or 3.x   (no extra libraries needed)
 * Serial: 115200 baud (replaces the GUI log window)
 *
 * The flowmeter number (the GUI "Flowmeter No." field) is set below.
 * Flash one board per meter (FIRST_SLAVE_ID = 1..5, NUM_METERS = 1), OR
 * flash a single board that simulates all five (FIRST_SLAVE_ID = 1,
 * NUM_METERS = 5).
 */

#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include <WiFiClient.h>
#include <ESP8266HTTPClient.h>
#include <time.h>

// ============================ CONFIGURATION ===============================
// ---- Wi-Fi
static const char* WIFI_SSID = "Confrence Room 1";
static const char* WIFI_PASS = "admin@4321";

// ---- Flowmeter number(s)  (1..255)
#define FIRST_SLAVE_ID  5     // ID of the first simulated meter
#define NUM_METERS      1     // 1 = this board is one meter, 5 = IDs 1..5

// ---- UDP target (WT32-ETH01)
static const char*    SERVER_IP      = "192.168.0.172";
static const uint16_t SERVER_PORT    = 4210;
static const uint16_t LOCAL_UDP_PORT = 4211;     // unused local source port
static const uint32_t INTERVAL_MS    = 5000;     // must be >= 200

// ---- HTTP target (Flask / PHP)
static const bool     HTTP_ENABLE            = true;
static const char*    HTTP_URL               = "http://192.168.0.242:5000/api/flow";
static const uint16_t HTTP_TIMEOUT_MS        = 1500;  // blocks the loop at most this long
static const uint32_t HTTP_RETRY_BACKOFF_MS  = 5000;  // pause after a failed connect
#define HTTP_QUEUE_SIZE 128

// ---- Time (UTC epoch). Needs internet, or point it at a LAN NTP server.
static const char* NTP_SERVER_1 = "pool.ntp.org";
static const char* NTP_SERVER_2 = "time.google.com";

// ---- Threshold-safe generation
static const float    FLOW_THRESHOLD        = 25.0f;
static const uint32_t MIN_THRESHOLD_HOLD_MS = 10000;
static const uint8_t  CHANGE_PROBABILITY_PCT = 35;

// 0 = volume is random 0..399.9 on every sample (same as the Python script)
// 1 = volume is a running total that only increases (flow integrated over time)
#define VOLUME_TOTALIZER 0
// ==========================================================================

static_assert(FIRST_SLAVE_ID >= 1 && (FIRST_SLAVE_ID + NUM_METERS - 1) <= 255,
              "Flowmeter numbers must be within 1..255");

struct __attribute__((packed)) FlowPacket {
  uint8_t  slave_id;
  float    flow_rate;
  float    volume;
  uint32_t utc;
  uint32_t seq;
};
static_assert(sizeof(FlowPacket) == 17, "UDP packet must be 17 bytes");

struct Meter {
  uint8_t  id;
  bool     isHigh;
  uint32_t stateStartedMs;
  uint32_t nextSendMs;
  uint32_t seq;
  float    volume;       // only used when VOLUME_TOTALIZER = 1
};

struct HttpSample {
  uint8_t  id;
  float    flow;
  float    volume;
  uint32_t seq;
  uint32_t utc;
};

static Meter      meters[NUM_METERS];
static WiFiUDP    udp;
static IPAddress  serverIp;

static HttpSample httpQ[HTTP_QUEUE_SIZE];
static uint16_t   qHead = 0, qTail = 0, qCount = 0;
static uint32_t   httpRetryAtMs = 0;
static bool       timeSynced = false;

// ---------------------------------------------------------------------------
static float randomFloat(float lo, float hi) {
  return lo + (hi - lo) * ((float)random(0, 1000001) / 1000000.0f);
}

static uint32_t currentUtc() {
  time_t t = time(nullptr);
  if (t < 1600000000) return 0;          // clock not valid yet (same rule as Python)
  return (uint32_t)t;
}

// Returns the next flow value; enforces the minimum dwell time per side.
static float nextFlow(Meter& m, uint32_t now, bool& changed) {
  changed = false;
  if ((now - m.stateStartedMs) >= MIN_THRESHOLD_HOLD_MS &&
      random(0, 100) < (long)CHANGE_PROBABILITY_PCT) {
    m.isHigh = !m.isHigh;
    m.stateStartedMs = now;
    changed = true;
  }
  if (m.isHigh) return randomFloat(FLOW_THRESHOLD + 0.1f, 50.0f);
  return randomFloat(0.0f, FLOW_THRESHOLD - 0.1f);
}

// ---------------------------------------------------------------------------
static bool qPush(const HttpSample& s) {
  if (qCount >= HTTP_QUEUE_SIZE) return false;
  httpQ[qTail] = s;
  qTail = (qTail + 1) % HTTP_QUEUE_SIZE;
  qCount++;
  return true;
}

static void qPop() {
  if (qCount == 0) return;
  qHead = (qHead + 1) % HTTP_QUEUE_SIZE;
  qCount--;
}

// Sends at most one queued sample per call so UDP timing is not starved.
static void serviceHttp() {
  if (!HTTP_ENABLE || qCount == 0) return;
  if (WiFi.status() != WL_CONNECTED) return;

  uint32_t now = millis();
  if ((int32_t)(now - httpRetryAtMs) < 0) return;      // backing off

  const HttpSample& s = httpQ[qHead];

  char body[160];
  snprintf(body, sizeof(body),
           "{\"slave_id\":%u,\"flow_rate\":%.4f,\"volume\":%.4f,"
           "\"utc\":%lu,\"seq\":%lu,\"timestamp\":%lu}",
           (unsigned)s.id, (double)s.flow, (double)s.volume,
           (unsigned long)s.utc, (unsigned long)s.seq, (unsigned long)s.utc);

  WiFiClient client;
  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setUserAgent("FlowSim/1.0");

  if (!http.begin(client, HTTP_URL)) {
    Serial.println("HTTP begin() failed");
    httpRetryAtMs = millis() + HTTP_RETRY_BACKOFF_MS;
    return;
  }
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept", "application/json");

  int code = http.POST((uint8_t*)body, strlen(body));
  String err = (code <= 0) ? HTTPClient::errorToString(code) : String();
  http.end();

  if (code > 0) {
    // Server answered (any status): sample is done, as in the PC client.
    Serial.printf("HTTP FM%u seq=%lu -> %d\n", (unsigned)s.id,
                  (unsigned long)s.seq, code);
    qPop();
  } else {
    // Could not reach the server: keep the sample and retry after a pause.
    Serial.printf("HTTP unreachable (%s); %u sample(s) queued\n",
                  err.c_str(), (unsigned)qCount);
    httpRetryAtMs = millis() + HTTP_RETRY_BACKOFF_MS;
  }
}

// ---------------------------------------------------------------------------
static void sendSample(Meter& m, uint32_t now) {
  bool changed;
  float flow = nextFlow(m, now, changed);
  if (changed) {
    Serial.printf("FM%u threshold state changed to %s\n", (unsigned)m.id,
                  m.isHigh ? "HIGH (>25)" : "NORMAL (<=25)");
  }

#if VOLUME_TOTALIZER
  m.volume += flow * ((float)INTERVAL_MS / 1000.0f) / 3600.0f;
  float volume = m.volume;
#else
  float volume = randomFloat(0.0f, 399.9f);
#endif

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi down - sample skipped");
    return;
  }

  FlowPacket pkt;
  pkt.slave_id  = m.id;
  pkt.flow_rate = flow;
  pkt.volume    = volume;
  pkt.utc       = currentUtc();
  pkt.seq       = ++m.seq;

  udp.beginPacket(serverIp, SERVER_PORT);
  udp.write((const uint8_t*)&pkt, sizeof(pkt));
  bool ok = udp.endPacket();

  Serial.printf("UDP  FM%u seq=%lu flow=%6.2f m3/h  vol=%7.2f m3  utc=%lu%s\n",
                (unsigned)m.id, (unsigned long)pkt.seq,
                (double)flow, (double)volume, (unsigned long)pkt.utc,
                ok ? "" : "  [send failed]");

  if (HTTP_ENABLE) {
    HttpSample hs = { m.id, flow, volume, pkt.seq, pkt.utc };
    if (!qPush(hs)) {
      Serial.println("HTTP queue full; UDP sample was still sent");
    }
  }
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("ESP8266 Flowmeter Simulator - UDP client + HTTP forwarder");

  randomSeed((uint32_t)FIRST_SLAVE_ID * 7919UL);   // same seed rule as the Python script
  // For different values on every boot use: randomSeed(RANDOM_REG32);

  // ---- Wi-Fi
  char host[24];
  snprintf(host, sizeof(host), "FlowSim-%u", (unsigned)FIRST_SLAVE_ID);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.hostname(host);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.printf("Connecting to \"%s\"", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 30000) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected, IP ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Not connected yet - will keep retrying in the background");
  }

  // ---- Time (UTC)
  configTime(0, 0, NTP_SERVER_1, NTP_SERVER_2);

  // ---- UDP
  if (!serverIp.fromString(SERVER_IP)) {
    Serial.println("ERROR: SERVER_IP is not a valid IPv4 address");
  }
  udp.begin(LOCAL_UDP_PORT);

  // ---- Meters (staggered so five meters do not burst at the same instant)
  uint32_t now = millis();
  for (uint8_t i = 0; i < NUM_METERS; i++) {
    meters[i].id             = (uint8_t)(FIRST_SLAVE_ID + i);
    meters[i].isHigh         = false;
    meters[i].stateStartedMs = now;
    meters[i].nextSendMs     = now + (uint32_t)i * INTERVAL_MS / NUM_METERS;
    meters[i].seq            = 0;
    meters[i].volume         = 0.0f;
  }

  Serial.printf("UDP  -> %s:%u, %u meter(s) from #%u, every %lu ms\n",
                SERVER_IP, (unsigned)SERVER_PORT, (unsigned)NUM_METERS,
                (unsigned)FIRST_SLAVE_ID, (unsigned long)INTERVAL_MS);
  if (HTTP_ENABLE) Serial.printf("HTTP -> POST %s (timeout %u ms)\n", HTTP_URL, (unsigned)HTTP_TIMEOUT_MS);
  else             Serial.println("HTTP forwarding disabled");
}

void loop() {
  uint32_t now = millis();

  for (uint8_t i = 0; i < NUM_METERS; i++) {
    Meter& m = meters[i];
    if ((int32_t)(now - m.nextSendMs) >= 0) {
      m.nextSendMs += INTERVAL_MS;                          // fixed schedule, no drift
      if ((int32_t)(now - m.nextSendMs) > 0) {              // fell far behind: resync
        m.nextSendMs = now + INTERVAL_MS;
      }
      sendSample(m, now);
    }
  }

  serviceHttp();

  if (!timeSynced && time(nullptr) >= 1600000000) {
    timeSynced = true;
    Serial.println("NTP time synced - packets now carry real UTC");
  }

  yield();
}
