#include <ModbusMaster.h>

// Waveshare ESP32-S3 RS485 Pin Definitions
#define RXD_PIN 15 
#define TXD_PIN 16 

// Modbus Settings from Images
#define SLAVE_ID        2
#define FLOW_ADDR_DEC   2001  // Decimal 2001 (Hex 0x07D1)
#define REG_COUNT       2

ModbusMaster node;

// Function to convert two 16-bit registers into a 32-bit IEEE-754 Float
float registersToFloat(uint16_t reg0, uint16_t reg1) {
  union {
    uint32_t i;
    float f;
  } u;
  // Standard Big-Endian assembly (High word in reg0, Low word in reg1)
  u.i = ((uint32_t)reg0 << 16) | reg1;
  return u.f;
}

void setup() {
  // Serial Monitor Output
  Serial.begin(115200);
  while (!Serial);

  Serial.println("==========================================");
  Serial.println(" ESP32-S3 Modbus RTU Reader ");
  Serial.println(" Config: 9600 Baud, 8E1, Slave ID 2 ");
  Serial.println("==========================================");

  // Initialize Hardware Serial1 (9600 Baud, 8 Data bits, Even Parity, 1 Stop Bit)
  Serial1.begin(9600, SERIAL_8E1, RXD_PIN, TXD_PIN);

  // Initialize Modbus communication
  node.begin(SLAVE_ID, Serial1);
  
  Serial.println("Initialization complete. Starting read loop...\n");
}

void loop() {
  uint8_t result;

  // Clear serial buffer and allow RS485 bus idle time
  node.clearResponseBuffer();
  delay(100);

  // Read 2 Holding Registers starting at Decimal 2001 (Function Code 03)
  result = node.readHoldingRegisters(FLOW_ADDR_DEC, REG_COUNT);

  if (result == node.ku8MBSuccess) {
    uint16_t rawReg0 = node.getResponseBuffer(0);
    uint16_t rawReg1 = node.getResponseBuffer(1);
    
    float flowValue = registersToFloat(rawReg0, rawReg1);

    Serial.print("[SUCCESS] Reg 2001: ");
    Serial.print(rawReg0);
    Serial.print(" | Reg 2002: ");
    Serial.print(rawReg1);
    Serial.print("  ==>  Value: ");
    Serial.println(flowValue, 4);
  } 
  else {
    Serial.print("[ERROR] Modbus Read Failed! Error Code: 0x");
    Serial.println(result, HEX);
  }

  delay(2000); // Poll every 2 seconds
}