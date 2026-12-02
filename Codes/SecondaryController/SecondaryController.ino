//////////////////////////////////////////////////////////////////////////////////////////////////////////
//
//  Title: Secondary Controller Firmware for the ESD Station
//  Description: The code defines secondary controller logic, which is responsible 
//               for reading the HZR-171 wrist strap tester signals, controlling 
//               the GM67 barcode reader, requesting time from the DS3231 RTC,
//               and communicating with the main controller via ESP-NOW. 
//               
//  Owner: Randy Zamora Rojas
//  Last revision: December 2026
//
//  Project: Smart wrist strap tester station for electronic laboratories (Final Graduation Project)
//  Institution: Costa Rica Institute of Technology (TEC)
//  Department: School of Electronics Engineering 
//
//////////////////////////////////////////////////////////////////////////////////////////////////////////

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include "EspNowProtocol.h"

// This ESP32-C5 reads four digital signals from the HZR-171:
// LOW, HIGH, OK, and BP (Button Pressed).
// It removes short electrical glitches with a 30 ms debounce, sends the stable
// values to the MainController, and operates the GM67 only when requested.
// Refer to the project documentation to understand better this logic.

// ----- Hardware pins and timing settings -------------------------------------

constexpr uint8_t WRIST_LOW_PIN = 8;
constexpr uint8_t WRIST_HIGH_PIN = 1;
constexpr uint8_t WRIST_PASS_PIN = 6;
constexpr uint8_t TEST_STARTED_PIN = 0;
constexpr uint8_t BARCODE_TX_PIN = 23;
constexpr uint8_t BARCODE_RX_PIN = 24;
constexpr uint8_t RTC_SDA_PIN = 9;
constexpr uint8_t RTC_SCL_PIN = 10;
constexpr uint8_t RTC_ADDRESS = 0x68;
constexpr uint32_t BARCODE_BAUD = 9600;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 1000;
constexpr uint32_t INPUT_DEBOUNCE_MS = 30;
constexpr uint32_t INPUT_ACTIVITY_HOLD_MS = 50;
constexpr uint32_t GM67_DECODE_REFRESH_MS = 2000;
constexpr uint32_t GM67_SESSION_LIMIT_MS = 45000;
constexpr uint32_t GM67_STARTUP_OFF_DELAY_MS = 3000;
constexpr uint32_t GM67_BARCODE_GAP_MS = 80;

// Barcode reader GM67 commands 

const uint8_t GM67_HOST_MODE[] = {0x07, 0xC6, 0x04, 0x08, 0x00, 0x8A, 0x08, 0xFE, 0x95};
const uint8_t GM67_START_DECODE[] = {0x04, 0xE4, 0x04, 0x00, 0xFF, 0x14};
const uint8_t GM67_STOP_DECODE[] = {0x04, 0xE5, 0x04, 0x00, 0xFF, 0x13};
const uint8_t GM67_LED_ON[] = {0x05, 0xE7, 0x04, 0x00, 0x01, 0xFF, 0x0F};
const uint8_t GM67_LED_OFF[] = {0x05, 0xE8, 0x04, 0x00, 0x01, 0xFF, 0x0E};
const uint8_t GM67_SCAN_ENABLE[] = {0x04, 0xE9, 0x04, 0x00, 0xFF, 0x0F};
const uint8_t GM67_SCAN_DISABLE[] = {0x04, 0xEA, 0x04, 0x00, 0xFF, 0x0E};
const uint8_t GM67_INTERFACE_SERIAL[] = {0x08, 0xC6, 0x04, 0x08, 0x00, 0xF2, 0x01, 0x00, 0xFE, 0x33};
const uint8_t GM67_LIGHT_ALWAYS_OFF[] = {0x08, 0xC6, 0x04, 0x08, 0x00, 0xF2, 0x02, 0x02, 0xFE, 0x30};
const uint8_t GM67_AIMER_WHEN_READING[] = {0x08, 0xC6, 0x04, 0x08, 0x00, 0xF2, 0x03, 0x00, 0xFE, 0x31};


// Broadcast mode for ESP-NOW

const uint8_t BROADCAST_ADDRESS[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Global variables

EsdNowMessage statusMessage{};
String barcodeBuffer;
bool gm67StartupOffPending = true;
uint32_t lastBarcodeByteMs = 0;
uint32_t sequenceNumber = 0;
uint32_t lastSendMs = 0;
uint32_t lastInputChangeMs = 0;
uint8_t lastRawFlags = 0;
uint8_t stableFlags = 0;
volatile bool badgeCommandPending = false;
volatile bool badgePrepareCommandPending = false;
volatile bool badgeStopCommandPending = false;
volatile bool dateTimeCommandPending = false;
volatile uint16_t requestedYear = 2026;
volatile uint8_t requestedMonth = 1, requestedDay = 1;
volatile uint8_t requestedHour = 0, requestedMinute = 0;
volatile uint32_t lastBadgeCommandSequence = 0;
volatile uint32_t lastBadgePrepareSequence = 0;
bool badgeScanArmed = false;
uint32_t lastDecodeStartMs = 0;
uint32_t badgeSessionStartedMs = 0;
bool rtcAvailable = false;
uint32_t lastInputHighMs[4] = {0, 0, 0, 0};
bool inputHighSeen[4] = {false, false, false, false};

// ESP32-C5 provides UART1 for the external barcode reader. 
HardwareSerial BarcodeSerial(1);

//-------------------- Secondary controller functions 

// The RTC module sends the date and time in BCD format, 
// this function helps to convert the minutes, hours, day, month, and year 
// from 8 bits BCD format to decimal format.

uint8_t bcdToDecimal(uint8_t value) {
  return ((value >> 4) * 10) + (value & 0x0F);
}

bool rtcIsPresent() {
  Wire.beginTransmission(RTC_ADDRESS);
  return Wire.endTransmission() == 0;
}

// This function ask the RTC module for the current date and time

bool readRtc(uint16_t &year, uint8_t &month, uint8_t &day,
             uint8_t &hour, uint8_t &minute, uint8_t &second) {
  Wire.beginTransmission(RTC_ADDRESS);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(RTC_ADDRESS, static_cast<uint8_t>(7)) != 7) return false;

  second = bcdToDecimal(Wire.read() & 0x7F);
  minute = bcdToDecimal(Wire.read() & 0x7F);
  const uint8_t hourRegister = Wire.read();
  Wire.read();  // Day of week is not required by the controller yet.
  day = bcdToDecimal(Wire.read() & 0x3F);
  const uint8_t monthRegister = Wire.read();
  month = bcdToDecimal(monthRegister & 0x1F);
  year = 2000 + bcdToDecimal(Wire.read());

  if (hourRegister & 0x40) {
    const uint8_t hour12 = bcdToDecimal(hourRegister & 0x1F);
    hour = (hour12 % 12) + ((hourRegister & 0x20) ? 12 : 0);
  } else {
    hour = bcdToDecimal(hourRegister & 0x3F);
  }
  return true;
}

void printRtcTimestamp() {
  uint16_t year;
  uint8_t month, day, hour, minute, second;
  if (!rtcAvailable || !readRtc(year, month, day, hour, minute, second)) {
    Serial.print("RTC unavailable | ");
    rtcAvailable = false;
    return;
  }
  Serial.printf("%04u-%02u-%02u %02u:%02u:%02u | ", year, month, day,
                hour, minute, second);
}

// This function is for decode the ESP-NOW message

void onEspNowReceive(const esp_now_recv_info_t *info, const uint8_t *data,
                     int length) {
  if (length != sizeof(EsdNowMessage)) return;
  EsdNowMessage command{};
  memcpy(&command, data, sizeof(command));
  if (command.magic != ESD_MESSAGE_MAGIC ||
      command.version != ESD_PROTOCOL_VERSION) return;
  if (command.type == MESSAGE_READ_BADGE &&
      command.sequence != lastBadgeCommandSequence) {
    lastBadgeCommandSequence = command.sequence;
    badgeCommandPending = true;
  } else if (command.type == MESSAGE_PREPARE_BADGE &&
             command.sequence != lastBadgePrepareSequence) {
    lastBadgePrepareSequence = command.sequence;
    badgePrepareCommandPending = true;
  } else if (command.type == MESSAGE_STOP_BADGE) {
    badgeStopCommandPending = true;
  } else if (command.type == MESSAGE_SET_DATETIME) {
    requestedYear = command.rtcYear;
    requestedMonth = command.rtcMonth;
    requestedDay = command.rtcDay;
    requestedHour = command.rtcHour;
    requestedMinute = command.rtcMinute;
    dateTimeCommandPending = true;
  }
}

// To send a command to the GM67 barcode reader

void sendGm67Command(const uint8_t *command, size_t length) {
  // The GM67 serial protocol requires a wake byte and at least 50 ms before
  // every effective command. Without it, mode/disable commands can be ignored
  // and the reader remains in its factory automatic-scanning mode.
  BarcodeSerial.write(static_cast<uint8_t>(0x00));
  BarcodeSerial.flush();
  delay(60);
  BarcodeSerial.write(command, length);
  BarcodeSerial.flush();
  delay(80);
  while (BarcodeSerial.available()) BarcodeSerial.read();
}

bool inputIsActive(uint8_t pin, uint8_t index, uint32_t now) {
  if (digitalRead(pin)) {
    lastInputHighMs[index] = now;
    inputHighSeen[index] = true;
    return true;
  }

  // A 60 Hz square wave goes LOW every 8.3 ms. Retaining each detected HIGH
  // for 50 ms converts that activity into a steady logical 1, while a signal
  // that stops pulsing returns to 0 after the hold and debounce intervals.
  return inputHighSeen[index] &&
         now - lastInputHighMs[index] < INPUT_ACTIVITY_HOLD_MS;
}

uint8_t readInputFlags() {
  const uint32_t now = millis();
  return (inputIsActive(WRIST_LOW_PIN, 0, now) ? 0x01 : 0) |
         (inputIsActive(WRIST_HIGH_PIN, 1, now) ? 0x02 : 0) |
         (inputIsActive(WRIST_PASS_PIN, 2, now) ? 0x04 : 0) |
         (inputIsActive(TEST_STARTED_PIN, 3, now) ? 0x08 : 0);
}

// To send date and time to the RTC to configure it

uint8_t decimalToBcd(uint8_t value) {
  return static_cast<uint8_t>(((value / 10) << 4) | (value % 10));
}

bool writeRtc(uint16_t year, uint8_t month, uint8_t day,
              uint8_t hour, uint8_t minute) {
  if (year < 2000 || year > 2099 || month < 1 || month > 12 ||
      day < 1 || day > 31 || hour > 23 || minute > 59) return false;
  Wire.beginTransmission(RTC_ADDRESS);
  Wire.write(0x00);
  Wire.write(decimalToBcd(0));
  Wire.write(decimalToBcd(minute));
  Wire.write(decimalToBcd(hour));
  Wire.write(decimalToBcd(1));
  Wire.write(decimalToBcd(day));
  Wire.write(decimalToBcd(month));
  Wire.write(decimalToBcd(static_cast<uint8_t>(year - 2000)));
  return Wire.endTransmission() == 0;
}

// ----- ESP-NOW status transmission ------------------------------------------

bool initializeEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  // ESP32-C5 is dual-band. Selecting 2.4 GHz.
  if (!WiFi.setBandMode(WIFI_BAND_MODE_2G_ONLY)) {
    Serial.println("Failed to select the 2.4 GHz Wi-Fi band.");
    return false;
  }
  if (esp_wifi_set_channel(ESD_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("Failed to set ESP-NOW channel.");
    return false;
  }
  if (esp_now_init() != ESP_OK) {
    Serial.println("Failed to initialize ESP-NOW.");
    return false;
  }
  esp_now_register_recv_cb(onEspNowReceive);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, BROADCAST_ADDRESS, 6);
  peer.channel = ESD_ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add ESP-NOW broadcast peer.");
    return false;
  }

  Serial.print("WROOM MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.printf("ESP-NOW ready on channel %u.\n", ESD_ESPNOW_CHANNEL);
  return true;
}

// Filling ESP-NOW message spaces

void sendStatus() {
  statusMessage.magic = ESD_MESSAGE_MAGIC;
  statusMessage.version = ESD_PROTOCOL_VERSION;
  statusMessage.source = NODE_WROOM;
  statusMessage.type = MESSAGE_WROOM_STATUS;
  statusMessage.sequence = ++sequenceNumber;
  statusMessage.uptimeMs = millis();
  statusMessage.wristLow = (stableFlags & 0x01) != 0;
  statusMessage.wristHigh = (stableFlags & 0x02) != 0;
  statusMessage.wristPass = (stableFlags & 0x04) != 0;
  statusMessage.testStarted = (stableFlags & 0x08) != 0;
  statusMessage.badgeReaderActive = badgeScanArmed;
  uint16_t rtcYear;
  uint8_t rtcMonth, rtcDay, rtcHour, rtcMinute, rtcSecond;
  if (rtcAvailable && readRtc(rtcYear, rtcMonth, rtcDay, rtcHour, rtcMinute,
                              rtcSecond)) {
    statusMessage.rtcYear = rtcYear;
    statusMessage.rtcMonth = rtcMonth;
    statusMessage.rtcDay = rtcDay;
    statusMessage.rtcHour = rtcHour;
    statusMessage.rtcMinute = rtcMinute;
    statusMessage.rtcSecond = rtcSecond;
  }

  const esp_err_t result = esp_now_send(BROADCAST_ADDRESS,
      reinterpret_cast<const uint8_t *>(&statusMessage), sizeof(statusMessage));
  printRtcTimestamp();
  Serial.printf("ESP-NOW ESP32-C5 packet #%lu: %s\n",
                static_cast<unsigned long>(sequenceNumber),
                result == ESP_OK ? "queued" : "ERROR");
  lastSendMs = millis();
}

// ----- One-shot badge-reading session ---------------------------------------

// This function is used to copy the barcode buffer to the ESP-NOW and then 
// finish the barcode reading session.

void finishBarcode() {
  barcodeBuffer.trim();
  while (barcodeBuffer.startsWith(",")) barcodeBuffer.remove(0, 1);
  barcodeBuffer.trim();
  if (barcodeBuffer.isEmpty()) return;

  barcodeBuffer.toCharArray(statusMessage.barcode,
                            sizeof(statusMessage.barcode));
  Serial.print("Barcode: ");
  Serial.println(statusMessage.barcode);
  barcodeBuffer = "";
  badgeScanArmed = false;
  sendGm67Command(GM67_STOP_DECODE, sizeof(GM67_STOP_DECODE));
  sendGm67Command(GM67_SCAN_DISABLE, sizeof(GM67_SCAN_DISABLE));
  sendGm67Command(GM67_LED_OFF, sizeof(GM67_LED_OFF));
  // A decoded badge is a one-shot event, so repeat its status packet briefly.
  // This prevents one lost ESP-NOW broadcast from requiring a second scan.
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    sendStatus();
    delay(20);
  }
}

// This functions is used to abort or stop completely the barcode reading session,
// without taking the barcode buffer into account.

void stopBadgeRead(const char *reason) {
  badgeCommandPending = false;
  badgePrepareCommandPending = false;
  badgeStopCommandPending = false;
  barcodeBuffer = "";
  const bool wasArmed = badgeScanArmed;
  badgeScanArmed = false;
  // Always transmit the physical OFF commands. The module can power up with
  // its aimer/illumination active even when our software state already says
  // no scan is armed, and every HMI screen transition must be authoritative.
  sendGm67Command(GM67_STOP_DECODE, sizeof(GM67_STOP_DECODE));
  sendGm67Command(GM67_SCAN_DISABLE, sizeof(GM67_SCAN_DISABLE));
  sendGm67Command(GM67_LED_OFF, sizeof(GM67_LED_OFF));
  Serial.println(reason);
  if (wasArmed) sendStatus();
}

// Read the barcode

void readBarcodeReader() {
  while (BarcodeSerial.available()) {
    const char character = static_cast<char>(BarcodeSerial.read());
    if (!badgeScanArmed) continue;
    if (character == '\r' || character == '\n') {
      finishBarcode();
    } else if (isPrintable(character) &&
               barcodeBuffer.length() < sizeof(statusMessage.barcode) - 1) {
      barcodeBuffer += character;
      lastBarcodeByteMs = millis();
    }
  }
}

// Start scaning the barcode

void startOneBadgeRead() {
  badgeCommandPending = false;
  gm67StartupOffPending = false;
  barcodeBuffer = "";
  memset(statusMessage.barcode, 0, sizeof(statusMessage.barcode));
  while (BarcodeSerial.available()) BarcodeSerial.read();
  badgeScanArmed = true;
  const uint32_t scanStartedMs = millis();
  badgeSessionStartedMs = scanStartedMs;
  // HOST_MODE was sent during the HMI's preparation interval. Start only the
  // active decode commands here so configuration beeps cannot overlap scanning.
  sendGm67Command(GM67_SCAN_ENABLE, sizeof(GM67_SCAN_ENABLE));
  sendGm67Command(GM67_START_DECODE, sizeof(GM67_START_DECODE));
  lastDecodeStartMs = scanStartedMs;
  Serial.println("GM67 badge read started; 15-second limit active.");
  sendStatus();
}

// Enabling the barcode reader

void prepareBadgeReader() {
  badgePrepareCommandPending = false;
  gm67StartupOffPending = false;
  // Laser-only and manual settings are persistent and configured at startup.
  // Reassert only host control after the supply has had 1.5 seconds to settle.
  sendGm67Command(GM67_HOST_MODE, sizeof(GM67_HOST_MODE));
  Serial.println("GM67 host mode prepared; waiting for scan start.");
}

// Remains the barcode reader active for 15 s to give 
// chance to the user to present the badge to the reader.

void keepBadgeReaderActive(uint32_t now) {
  if (badgeScanArmed && now - badgeSessionStartedMs >= GM67_SESSION_LIMIT_MS) {
    stopBadgeRead("GM67 badge read stopped after the 15-second limit.");
    return;
  }
  if (!badgeScanArmed || now - lastDecodeStartMs < GM67_DECODE_REFRESH_MS) {
    return;
  }

  // The GM67 factory single-decode window is about three seconds. Re-enable
  // scanning and restart decoding before that limit so the red aimer remains
  // active for the complete 45-second HMI badge-identification session.
  sendGm67Command(GM67_SCAN_ENABLE, sizeof(GM67_SCAN_ENABLE));
  sendGm67Command(GM67_START_DECODE, sizeof(GM67_START_DECODE));
  lastDecodeStartMs = now;
}

// -------------------------- Secondary Controller SETUP

void setup() {
  Serial.begin(115200);
  BarcodeSerial.begin(BARCODE_BAUD, SERIAL_8N1, BARCODE_RX_PIN, BARCODE_TX_PIN);
  delay(300);
  // Explicitly retain TTL-UART output to avoid a USB mode for the GM67 when power-up
  sendGm67Command(GM67_INTERFACE_SERIAL, sizeof(GM67_INTERFACE_SERIAL));
  sendGm67Command(GM67_LIGHT_ALWAYS_OFF, sizeof(GM67_LIGHT_ALWAYS_OFF));
  sendGm67Command(GM67_AIMER_WHEN_READING, sizeof(GM67_AIMER_WHEN_READING));
  sendGm67Command(GM67_HOST_MODE, sizeof(GM67_HOST_MODE));
  sendGm67Command(GM67_STOP_DECODE, sizeof(GM67_STOP_DECODE));
  sendGm67Command(GM67_SCAN_DISABLE, sizeof(GM67_SCAN_DISABLE));
  sendGm67Command(GM67_LED_OFF, sizeof(GM67_LED_OFF));
  Serial.println("GM67 configured for host-triggered one-shot reading.");

  // HZR-171 tester signals
  pinMode(WRIST_LOW_PIN, INPUT);
  pinMode(WRIST_HIGH_PIN, INPUT);
  pinMode(WRIST_PASS_PIN, INPUT);
  pinMode(TEST_STARTED_PIN, INPUT);

  Wire.begin(RTC_SDA_PIN, RTC_SCL_PIN);
  Wire.setClock(100000);
  rtcAvailable = rtcIsPresent();
  Serial.printf("DS3231 on SDA GPIO%u / SCL GPIO%u: %s\n", RTC_SDA_PIN,
                RTC_SCL_PIN, rtcAvailable ? "detected" : "NOT DETECTED");
  if (rtcAvailable) {
    Serial.print("DS3231 stored time: ");
    printRtcTimestamp();
    Serial.println();
  }

  stableFlags = lastRawFlags = readInputFlags();
  Serial.printf("Tester GPIO initial: LOW=%u HIGH=%u PASS=%u START=%u\n",
                (stableFlags & 0x01) != 0, (stableFlags & 0x02) != 0,
                (stableFlags & 0x04) != 0, (stableFlags & 0x08) != 0);
  initializeEspNow();
  sendStatus();
}

// -------------------------- Secondary Controller LOOP

void loop() {

  // Flags are used to understand when a specific action have to be 
  // executed, for example, write the RTC, prepare the badge reader, 
  // start the badge reader, etc.

  readBarcodeReader();
  if (badgeScanArmed && !barcodeBuffer.isEmpty() &&
      millis() - lastBarcodeByteMs >= GM67_BARCODE_GAP_MS) {
    finishBarcode();
  }

  if (gm67StartupOffPending &&
      millis() >= GM67_STARTUP_OFF_DELAY_MS) {
    gm67StartupOffPending = false;
    sendGm67Command(GM67_HOST_MODE, sizeof(GM67_HOST_MODE));
    sendGm67Command(GM67_STOP_DECODE, sizeof(GM67_STOP_DECODE));
    sendGm67Command(GM67_SCAN_DISABLE, sizeof(GM67_SCAN_DISABLE));
    sendGm67Command(GM67_LED_OFF, sizeof(GM67_LED_OFF));
  }

  if (badgeStopCommandPending) {
    stopBadgeRead("GM67 badge read stopped because the HMI left the barcode screen.");
  }
  if (dateTimeCommandPending) {
    dateTimeCommandPending = false;
    rtcAvailable = writeRtc(requestedYear, requestedMonth, requestedDay,
                            requestedHour, requestedMinute);
    Serial.printf("DS3231 date/time update: %04u-%02u-%02u %02u:%02u:00 %s\n",
                  requestedYear, requestedMonth, requestedDay, requestedHour,
                  requestedMinute, rtcAvailable ? "OK" : "FAILED");
    sendStatus();
  }
  if (badgePrepareCommandPending) prepareBadgeReader();
  if (badgeCommandPending) startOneBadgeRead();
  const uint32_t now = millis();
  keepBadgeReaderActive(now);

  // A change becomes trusted only after every signal stays stable for 30 ms.
  const uint8_t rawFlags = readInputFlags();
  if (rawFlags != lastRawFlags) {
    lastRawFlags = rawFlags;
    lastInputChangeMs = now;
    Serial.printf("Tester GPIO change: LOW=%u HIGH=%u PASS=%u START=%u\n",
                  (rawFlags & 0x01) != 0, (rawFlags & 0x02) != 0,
                  (rawFlags & 0x04) != 0, (rawFlags & 0x08) != 0);
  }
  if (rawFlags != stableFlags && now - lastInputChangeMs >= INPUT_DEBOUNCE_MS) {
    stableFlags = rawFlags;
    sendStatus();
  }
  if (now - lastSendMs >= HEARTBEAT_INTERVAL_MS) {
    sendStatus();
  }
  delay(2);
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////