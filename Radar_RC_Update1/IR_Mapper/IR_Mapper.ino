// IR_Mapper.ino — Minimal mapper for IRremote v3+
// Wiring: IR receiver SIG -> D2, VCC -> 5V, GND -> GND

#include <Arduino.h>
#include <IRremote.hpp>

#define IR_RECEIVE_PIN 2

// Storage for captured commands (8-bit codes)
uint8_t IR_UP=0xFF, IR_DOWN=0xFF, IR_LEFT=0xFF, IR_RIGHT=0xFF;
uint8_t IR_OK=0xFF, IR_1=0xFF, IR_2=0xFF, IR_3=0xFF;

char awaiting = 0; // which label we’re arming for the next press

void printHelp() {
  Serial.println(F("\n=== IR Mapper ==="));
  Serial.println(F("Type one of these, then TAP the button on your remote:"));
  Serial.println(F("  u d l r o 1 2 3   -> UP DOWN LEFT RIGHT OK 1 2 3"));
  Serial.println(F("Other commands:"));
  Serial.println(F("  p  -> print #define lines for your main sketch"));
  Serial.println(F("  h  -> show this help"));
  Serial.println(F("\nTip: TAP, don’t hold (repeat frames are ignored)."));
}

void printDefines() {
  Serial.println(F("\n// Copy these into your main sketch:"));
  Serial.print(F("#define IR_UP    0x"));    if (IR_UP==0xFF) Serial.print("??"); else Serial.print(IR_UP, HEX); Serial.println();
  Serial.print(F("#define IR_DOWN  0x"));    if (IR_DOWN==0xFF) Serial.print("??"); else Serial.print(IR_DOWN, HEX); Serial.println();
  Serial.print(F("#define IR_LEFT  0x"));    if (IR_LEFT==0xFF) Serial.print("??"); else Serial.print(IR_LEFT, HEX); Serial.println();
  Serial.print(F("#define IR_RIGHT 0x"));    if (IR_RIGHT==0xFF) Serial.print("??"); else Serial.print(IR_RIGHT, HEX); Serial.println();
  Serial.print(F("#define IR_OK    0x"));    if (IR_OK==0xFF) Serial.print("??"); else Serial.print(IR_OK, HEX); Serial.println();
  Serial.print(F("#define IR_1     0x"));    if (IR_1==0xFF) Serial.print("??"); else Serial.print(IR_1, HEX); Serial.println();
  Serial.print(F("#define IR_2     0x"));    if (IR_2==0xFF) Serial.print("??"); else Serial.print(IR_2, HEX); Serial.println();
  Serial.print(F("#define IR_3     0x"));    if (IR_3==0xFF) Serial.print("??"); else Serial.print(IR_3, HEX); Serial.println();
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println(F("[boot] IR Mapper ready on D2 @115200"));
  printHelp();
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK); // avoid D13 conflicts
}

void loop() {
  // Handle keyboard commands
  if (Serial.available()) {
    char c = tolower(Serial.read());
    if (strchr("udlro123", c)) {
      awaiting = c;
      Serial.print(F("Armed for '")); Serial.write(c); Serial.println(F("'. Tap that remote button now."));
    } else if (c=='p') {
      printDefines();
    } else if (c=='h') {
      printHelp();
    }
  }

  // Decode IR
  if (IrReceiver.decode()) {
    // Skip auto-repeat frames
    if (!(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
      // Show a short summary
      IrReceiver.printIRResultShort(&Serial); // e.g., Protocol=NEC Address=0x0 Command=0x46

      uint8_t cmd = IrReceiver.decodedIRData.command;

      if (awaiting) {
        switch (awaiting) {
          case 'u': IR_UP = cmd;    Serial.print(F("Set UP    = 0x")); Serial.println(cmd, HEX); break;
          case 'd': IR_DOWN = cmd;  Serial.print(F("Set DOWN  = 0x")); Serial.println(cmd, HEX); break;
          case 'l': IR_LEFT = cmd;  Serial.print(F("Set LEFT  = 0x")); Serial.println(cmd, HEX); break;
          case 'r': IR_RIGHT = cmd; Serial.print(F("Set RIGHT = 0x")); Serial.println(cmd, HEX); break;
          case 'o': IR_OK = cmd;    Serial.print(F("Set OK    = 0x")); Serial.println(cmd, HEX); break;
          case '1': IR_1 = cmd;     Serial.print(F("Set 1     = 0x")); Serial.println(cmd, HEX); break;
          case '2': IR_2 = cmd;     Serial.print(F("Set 2     = 0x")); Serial.println(cmd, HEX); break;
          case '3': IR_3 = cmd;     Serial.print(F("Set 3     = 0x")); Serial.println(cmd, HEX); break;
        }
        awaiting = 0;
        printDefines();
      } else {
        // If not armed, just show the command byte so you can note it
        Serial.print(F("Command=0x")); Serial.println(cmd, HEX);
      }
    }
    IrReceiver.resume();
  }
}

