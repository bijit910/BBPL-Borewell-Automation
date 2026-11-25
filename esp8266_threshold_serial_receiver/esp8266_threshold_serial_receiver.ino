/*
 * ESP8266 threshold-code receiver
 * -------------------------------
 * Waveshare ESP32-S3 GPIO6 (TX) -> ESP8266 GPIO14 / NodeMCU D5 (RX)
 * Common GND                       -> ESP8266 GND
 *
 * Hardware Serial (Serial) remains connected to the USB serial monitor.
 * SoftwareSerial is used only for the incoming threshold code, so the
 * monitor remains available and does not share the input pin.
 *
 * Received code:
 *     code = (issueMask << 1) | anyIssue
 *
 * issueMask bit mapping:
 *     bit 0 = FM5, bit 1 = FM4, bit 2 = FM3, bit 3 = FM2, bit 4 = FM1
 *     bit 0 of code = any flowmeter is above the threshold
 */

#include <Arduino.h>
#include <SoftwareSerial.h>

static const uint8_t WAVESHARE_RX_PIN = 14;  // GPIO14 / NodeMCU D5
static const uint32_t WAVESHARE_BAUD = 9600;

// RX only: -1 deliberately leaves the software-UART TX side unused.
SoftwareSerial waveshareSerial(WAVESHARE_RX_PIN, -1);
String inputLine;
int lastCode = -1;

void printIssueState(uint8_t code)
{
  uint8_t issueMask = code >> 1;
  bool anyIssue = (code & 0x01) != 0;

  Serial.print("[DECODE] code=");
  Serial.print(code);
  Serial.print(" issueMask=");
  Serial.print(issueMask);
  Serial.print(" any=");
  Serial.print(anyIssue ? 1 : 0);
  Serial.print(" issues=");

  bool first = true;
  for (uint8_t fm = 1; fm <= 5; ++fm)
  {
    uint8_t bit = (uint8_t)(1U << (5 - fm));
    if ((issueMask & bit) != 0)
    {
      if (!first)
        Serial.print(",");
      Serial.print("FM");
      Serial.print(fm);
      first = false;
    }
  }

  if (first)
    Serial.print("none");

  Serial.println();
}

void processCodeLine()
{
  inputLine.trim();
  if (inputLine.length() == 0)
    return;

  bool numeric = true;
  for (size_t i = 0; i < inputLine.length(); ++i)
  {
    if (!isDigit(inputLine[i]))
    {
      numeric = false;
      break;
    }
  }

  if (!numeric)
  {
    Serial.print("[RX] Ignored non-numeric input: ");
    Serial.println(inputLine);
    inputLine = "";
    return;
  }

  long parsed = inputLine.toInt();
  if (parsed < 0 || parsed > 63)
  {
    Serial.print("[RX] Code out of range: ");
    Serial.println(parsed);
    inputLine = "";
    return;
  }

  uint8_t code = (uint8_t)parsed;
  Serial.print("[RX] Waveshare code: ");
  Serial.println(code);

  if (code != lastCode)
  {
    lastCode = code;
    printIssueState(code);
  }
  else
  {
    Serial.println("[RX] Duplicate code; state unchanged.");
  }

  inputLine = "";
}

void setup()
{
  // Hardware UART0 remains available for the USB serial monitor.
  Serial.begin(115200);
  delay(300);

  waveshareSerial.begin(
    WAVESHARE_BAUD,
    SWSERIAL_8N1,
    WAVESHARE_RX_PIN,
    -1,
    false
  );

  Serial.println();
  Serial.println("ESP8266 threshold serial receiver ready");
  Serial.println("Monitor: hardware Serial @ 115200");
  Serial.println("Input: Waveshare GPIO6 -> GPIO14/D5 software RX @ 9600");
}

void loop()
{
  while (waveshareSerial.available())
  {
    char c = (char)waveshareSerial.read();

    if (c == '\r')
      continue;

    if (c == '\n')
    {
      processCodeLine();
    }
    else if (isDigit(c))
    {
      inputLine += c;
      if (inputLine.length() > 3)
        inputLine = "";
    }
    else if (inputLine.length() == 0)
    {
      Serial.print("[RX] Unexpected character: ");
      Serial.println(c);
    }
  }
}
