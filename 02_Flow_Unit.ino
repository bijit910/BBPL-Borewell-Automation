#include <ModbusMaster.h>

// Waveshare ESP32-S3 Pin Definitions
#define RXD_PIN 15 
#define TXD_PIN 16 
#define SLAVE_ID 2

// Modbus Master Instance
ModbusMaster node;

// -------------------------------------------------------------
// ARRAY 1: Flow Rate Units (Index 0 to 14)
// -------------------------------------------------------------
const char* FLOW_RATE_UNITS[] = {
  "m3/h",   // 0
  "m3/m",   // 1
  "m3/s",   // 2
  "L/h",    // 3
  "L/m",    // 4
  "L/s",    // 5
  "USG/h",  // 6
  "USG/m",  // 7
  "USG/s",  // 8
  "kg/h",   // 9
  "kg/m",   // 10
  "kg/s",   // 11
  "t/h",    // 12
  "t/m",    // 13
  "t/s"     // 14
};
const uint8_t NUM_FLOW_UNITS = sizeof(FLOW_RATE_UNITS) / sizeof(FLOW_RATE_UNITS[0]);

// -------------------------------------------------------------
// ARRAY 2: Total / Volumetric Flow Units (Index 0 to 4)
// -------------------------------------------------------------
const char* TOTAL_FLOW_UNITS[] = {
  "L",      // 0
  "m3",     // 1
  "USG",    // 2
  "kg",     // 3
  "t"       // 4
};
const uint8_t NUM_TOTAL_UNITS = sizeof(TOTAL_FLOW_UNITS) / sizeof(TOTAL_FLOW_UNITS[0]);

// Helper function to assemble two 16-bit registers into a 32-bit Float
float registersToFloat(uint16_t reg0, uint16_t reg1) {
  union {
    uint32_t i;
    float f;
  } u;
  u.i = ((uint32_t)reg0 << 16) | reg1;
  return u.f;
}

// Safely lookup Flow Rate Unit string from Array 1
const char* getFlowRateUnitStr(uint16_t code) {
  if (code < NUM_FLOW_UNITS) {
    return FLOW_RATE_UNITS[code];
  }
  return "Unknown Unit";
}

// Safely lookup Total Flow Unit string from Array 2
const char* getTotalFlowUnitStr(uint16_t code) {
  if (code < NUM_TOTAL_UNITS) {
    return TOTAL_FLOW_UNITS[code];
  }
  return "Unknown Unit";
}

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Serial.println("==========================================");
  Serial.println(" MagFlow 2400 Reader with Unit Mapping ");
  Serial.println("==========================================");

  // Serial1: 9600 Baud, 8E1
  Serial1.begin(9600, SERIAL_8E1, RXD_PIN, TXD_PIN);
  node.begin(SLAVE_ID, Serial1);

  Serial.println("System initialized. Querying flow meter...\n");
}

void loop() {
  uint8_t result;

  // =============================================================
  // 1. READ FLOW RATE & FLOW RATE UNIT
  // =============================================================
  node.clearResponseBuffer();
  delay(100); // Inter-frame delay for RS485 stability

  // Read Flow Rate Unit Code (Int at Address 0x0000, length 1)
  uint16_t flowUnitCode = 0;
  result = node.readHoldingRegisters(0x0000, 1);
  if (result == node.ku8MBSuccess) {
    flowUnitCode = node.getResponseBuffer(0);
  }

  node.clearResponseBuffer();
  delay(100);

  // Read Flow Rate Value (Float at Decimal Address 2001, length 2)
  float flowRateValue = 0.0;
  result = node.readHoldingRegisters(2001, 2);
  if (result == node.ku8MBSuccess) {
    flowRateValue = registersToFloat(node.getResponseBuffer(0), node.getResponseBuffer(1));
    
    // Print Flow Rate value with mapped unit from Array 1
    Serial.print("Flow Rate: ");
    Serial.print(flowRateValue, 4);
    Serial.print(" ");
    Serial.println(getFlowRateUnitStr(flowUnitCode));
  } else {
    Serial.print("[ERROR] Flow Rate Read Failed! Modbus Code: 0x");
    Serial.println(result, HEX);
  }

  // =============================================================
  // 2. READ TOTAL / VOLUMETRIC FLOW & TOTAL FLOW UNIT
  // =============================================================
  node.clearResponseBuffer();
  delay(100);

  // Read Total Flow Unit Code (Int at Address 0x0010, length 1)
  uint16_t totalUnitCode = 0;
  result = node.readHoldingRegisters(0x0010, 1);
  if (result == node.ku8MBSuccess) {
    totalUnitCode = node.getResponseBuffer(0);
  }

  node.clearResponseBuffer();
  delay(100);

  // Read Total Flow Value (Float at Decimal Address 2009, length 2)
  float totalFlowValue = 0.0;
  result = node.readHoldingRegisters(2009, 2);
  if (result == node.ku8MBSuccess) {
    totalFlowValue = registersToFloat(node.getResponseBuffer(0), node.getResponseBuffer(1));

    // Print Total Flow value with mapped unit from Array 2
    Serial.print("Total Flow: ");
    Serial.print(totalFlowValue, 4);
    Serial.print(" ");
    Serial.println(getTotalFlowUnitStr(totalUnitCode));
  } else {
    Serial.print("[ERROR] Total Flow Read Failed! Modbus Code: 0x");
    Serial.println(result, HEX);
  }

  Serial.println("------------------------------------------");
  delay(2000); // Poll every 2 seconds
}