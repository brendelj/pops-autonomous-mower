// Dedicated navigation controller v0.2 — integration scaffold.
// No RC inputs, motor PWM, motor enable or wheel mixer.
#include <Arduino.h>
#include <SPI.h>
#include <math.h>
static const int PIN_UWB_SCK    = 22;
static const int PIN_UWB_MOSI   = 21;
static const int PIN_UWB_MISO   = 34;  // input-only pin is OK for MISO
static const int PIN_UWB_CS     = 15;
static const int PIN_UWB_IRQ    = 35;  // input-only pin is OK for IRQ
static const int PIN_UWB_RST    = 2;
static const int PIN_UWB_WAKE   = 0;


// Proposed UART pins, freed from legacy motor outputs. Verify wiring.
// Disabled by default until the board wiring is confirmed.
static constexpr bool CART_LINK_ENABLED = false;
static constexpr int CART_RX = 16, CART_TX = 17;
static constexpr uint32_t AUTO_COMMAND_TIMEOUT_MS = 500;
static constexpr uint32_t SEND_INTERVAL_MS = 100;
struct AutoCommand { float forward, turn; bool valid; uint32_t timestampMs; };
AutoCommand autoCommand = {0,0,false,0};
struct UWBRanges { float a1,a2,a3,a4; bool valid; uint32_t timestampMs; };
UWBRanges uwbRanges = {0,0,0,0,false,0};
SPIClass uwbSPI(VSPI);

void setupUWB() {
  pinMode(PIN_UWB_CS, OUTPUT);
  digitalWrite(PIN_UWB_CS, HIGH);

  pinMode(PIN_UWB_RST, OUTPUT);
  pinMode(PIN_UWB_WAKE, OUTPUT);
  pinMode(PIN_UWB_IRQ, INPUT);

  digitalWrite(PIN_UWB_WAKE, LOW);

  // BU04/DW3000 reset pulse.
  // RSTN is active low.
  digitalWrite(PIN_UWB_RST, LOW);
  delay(5);
  digitalWrite(PIN_UWB_RST, HIGH);
  delay(10);

  uwbSPI.begin(PIN_UWB_SCK,
               PIN_UWB_MISO,
               PIN_UWB_MOSI,
               PIN_UWB_CS);

  // TODO:
  // Initialize DW3000/BU04 ranging library here.
  // Configure this unit as the mower/tag.
  // Configure anchor IDs A1, A2, A3, A4.
}

bool updateUWBRanges() {
  // TODO:
  // Replace with real two-way-ranging calls.
  //
  // Example desired result:
  // uwbRanges.a1 = rangeToAnchor(1);
  // uwbRanges.a2 = rangeToAnchor(2);
  // uwbRanges.a3 = rangeToAnchor(3);
  // uwbRanges.a4 = rangeToAnchor(4);
  // uwbRanges.valid = true;
  // uwbRanges.timestampMs = millis();
  //
  // return true;

  return false;
}


// Nonzero commands remain inhibited until a real position, heading,
// cart status and navigation safety interface are implemented.
void clearAutonomousDrive() { autoCommand = {0,0,false,0}; }
void setAutonomousDrive(float forward,float turn) {
  if (!isfinite(forward)||!isfinite(turn)) { clearAutonomousDrive(); return; }
  autoCommand = {constrain(forward,-1.0f,1.0f),constrain(turn,-1.0f,1.0f),true,millis()};
}
void processAutonomousDrive() {
  if (autoCommand.valid && millis()-autoCommand.timestampMs > AUTO_COMMAND_TIMEOUT_MS)
    clearAutonomousDrive();
  static uint32_t lastSend=0;
  if (millis()-lastSend < SEND_INTERVAL_MS) return;
  lastSend=millis();
  // Never authorize motion from placeholder ranges or USB bench input.
  if (CART_LINK_ENABLED) Serial2.println("DRV,0,0");
}
void readCartFeedback() {
  if (!CART_LINK_ENABLED) return;
  static String line;
  static bool discard=false;
  for (int i=0;i<128 && Serial2.available();++i) {
    char c=Serial2.read();
    if(c=='\n') {
      if(!discard && line.length()) {
        Serial.print("CART: "); Serial.println(line);
      }
      line=""; discard=false;
    } else if(c!='\r' && !discard) {
      if(line.length()<80) line+=c;
      else {line="";discard=true;}
    }
  }
}
void processSerialCommands() {
  static String line;
  static bool discard=false;
  for(int i=0;i<64 && Serial.available();++i) {
    char c=Serial.read();
    if(c=='\n') {
      if(!discard) {
        line.trim();
        if(line.equalsIgnoreCase("X")) {
          clearAutonomousDrive();
          if(CART_LINK_ENABLED) Serial2.println("STOP");
          Serial.println("Neutral requested");
        } else if(line.startsWith("A ") || line.startsWith("a ")) {
          float f,t; char extra;
          if(sscanf(line.c_str()+2,"%f %f %c",&f,&t,&extra)==2) {
            setAutonomousDrive(f,t);
            Serial.println("Bench request recorded; motion inhibited");
          } else clearAutonomousDrive();
        } else if(line.equalsIgnoreCase("C")) {
          Serial.println("RC calibration belongs to motor controller");
        }
      }
      line="";discard=false;
    } else if(c!='\r' && !discard) {
      if(line.length()<80) line+=c;
      else {line="";discard=true;}
    }
  }
}
void setup() {
  Serial.begin(115200);
  if(CART_LINK_ENABLED) Serial2.begin(115200,SERIAL_8N1,CART_RX,CART_TX);
  setupUWB();
  Serial.println("Navigation v0.2: propulsion inhibited; UWB integration pending");
}
void loop() {
  updateUWBRanges();
  readCartFeedback();
  processSerialCommands();
  processAutonomousDrive();
  delay(5);
}
