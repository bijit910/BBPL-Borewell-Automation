/*
 * STM32 Blue Pill threshold receiver
 * -----------------------------------
 * Drop-in replacement for the ESP8266 threshold receiver.
 *
 * The Waveshare ESP32-S3 continues sending the same decimal threshold code
 * on GPIO6 at 9600 baud. No WT32, Waveshare, PC client, or Flask-server code
 * needs to change.
 *
 * UART:
 *   Waveshare GPIO6 TX -> STM32 PA10 RX
 *   Waveshare GND      -> STM32 GND
 *
 * Outputs:
 *   PA0 -> flowmeter 1 alarm/relay
 *   PA1 -> flowmeter 2 alarm/relay
 *   PA2 -> flowmeter 3 alarm/relay
 *   PA3 -> flowmeter 4 alarm/relay
 *   PA4 -> flowmeter 5 alarm/relay
 *   PA5 -> any-flowmeter alarm/relay
 *
 * Threshold code format:
 *   code = (issueMask << 1) | anyIssue
 *
 * issueMask bit mapping is reversed to match the Waveshare code:
 *   bit 0 = FM5, bit 1 = FM4, bit 2 = FM3, bit 3 = FM2, bit 4 = FM1
 */

#include <Arduino.h>
#include <SoftwareSerial.h>

static const uint32_t WAVESHARE_BAUD = 9600;

// RX only. PA9 is supplied because some STM32 Arduino SoftwareSerial
// implementations require a TX pin argument; PA9 is intentionally unused.
SoftwareSerial waveshareSerial(PA10, PA9);

const uint8_t flowAlarmPins[5] = {PA0, PA1, PA2, PA3, PA4};
const uint8_t anyAlarmPin = PA5;

String inputLine;
int lastCode = -1;

void applyThresholdCode(uint8_t code)
{
  const uint8_t issueMask = code >> 1;
  const bool anyIssue = (code & 0x01) != 0;

  for (uint8_t flowmeter = 1; flowmeter <= 5; ++flowmeter)
  {
    const uint8_t issueBit = (uint8_t)(1U << (5 - flowmeter));
    digitalWrite(
      flowAlarmPins[flowmeter - 1],
      (issueMask & issueBit) ? HIGH : LOW
    );
  }

  digitalWrite(anyAlarmPin, anyIssue ? HIGH : LOW);

  Serial.print("[STM32] code=");
  Serial.print(code);
  Serial.print(" issueMask=");
  Serial.print(issueMask);
  Serial.print(" any=");
  Serial.println(anyIssue ? 1 : 0);
}

void processInputByte(char c)
{
  if (c == '\r')
    return;

  if (c == '\n')
  {
    inputLine.trim();

    if (inputLine.length() == 0)
      return;

    // Show exactly what arrived from the Waveshare display before decoding.
    Serial.print("[STM32 RX RAW] ");
    Serial.println(inputLine);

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
      Serial.print("[STM32] Ignored input: ");
      Serial.println(inputLine);
      inputLine = "";
      return;
    }

    long parsed = inputLine.toInt();
    if (parsed > 63)
    {
      Serial.print("[STM32] Code out of range: ");
      Serial.println(parsed);
    }
    else if (parsed != lastCode)
    {
      lastCode = (int)parsed;
      applyThresholdCode((uint8_t)parsed);
    }

    inputLine = "";
    return;
  }

  if (isDigit(c))
  {
    inputLine += c;

    // Valid codes are 0..63, so more than two digits is invalid.
    if (inputLine.length() > 2)
      inputLine = "";
  }
  else
  {
    inputLine += c;
  }
}

void setup()
{
  Serial.begin(115200);

  for (uint8_t i = 0; i < 5; ++i)
  {
    pinMode(flowAlarmPins[i], OUTPUT);
    digitalWrite(flowAlarmPins[i], LOW);
  }

  pinMode(anyAlarmPin, OUTPUT);
  digitalWrite(anyAlarmPin, LOW);

  waveshareSerial.begin(WAVESHARE_BAUD);

  Serial.println("STM32 Blue Pill threshold receiver ready");
  Serial.println("Waveshare GPIO6 TX -> PA10 RX @ 9600 baud");
  Serial.println("Outputs: PA0..PA4=FM1..FM5, PA5=any issue");
}

void loop()
{
  while (waveshareSerial.available())
    processInputByte((char)waveshareSerial.read());
}
