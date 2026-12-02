//////////////////////////////////////////////////////////////////////////////////////////////////////////
//
//  Title: ESP-NOW Protocol Structure for the ESD Station
//  Description: This code defines the ESP-NOW message structure used in the project, each 
//               microcontroller uses the same EspNowProtocol.h file.
//  Owner: Randy Zamora Rojas
//  Last revision: December 2026
//
//  Project: Smart wrist strap tester station for electronic laboratories (Final Graduation Project)
//  Institution: Costa Rica Institute of Technology (TEC)
//  Department: School of Electronics Engineering 
//
//////////////////////////////////////////////////////////////////////////////////////////////////////////

#pragma once
#include <Arduino.h>

// WIFI Channel 6 of the 2.4 GHz band
constexpr uint8_t ESD_ESPNOW_CHANNEL = 6;
// The MAGIC works as a access password to verify that the message is from a microcontroller of the prototype
constexpr uint32_t ESD_MESSAGE_MAGIC = 0x45534431;
// Structure version 2, each time the structure is modified, the version number must be incremented
constexpr uint8_t ESD_PROTOCOL_VERSION = 2;


// Message source definition, to identify which microcontroller is sending the message
// The secondary controller uses 1, the camera controller uses 2 and the main controller uses 0
enum EsdNode : uint8_t { NODE_WROOM = 1, NODE_CAMERA = 2 };

// Message type definition, to identify which type of information include the message 
enum EsdMessageType : uint8_t {
  MESSAGE_WROOM_STATUS = 1,
  MESSAGE_CAMERA_STATUS = 2,
  MESSAGE_ENROLL_FACE = 3,
  MESSAGE_READ_BADGE = 4,
  MESSAGE_DELETE_ALL_FACES = 5,
  MESSAGE_STOP_BADGE = 6,
  MESSAGE_SET_DATETIME = 7,
  MESSAGE_DELETE_FACE = 8,
  MESSAGE_CAMERA_LOW_POWER = 9,
  MESSAGE_CAMERA_NORMAL_POWER = 10,
  MESSAGE_PREPARE_BADGE = 11,
  MESSAGE_DELETE_ALL_FACES_ACK = 12,
  MESSAGE_DELETE_FACE_ACK = 13,
};

// ESP-NOW message structure definition 
struct __attribute__((packed)) EsdNowMessage {
  uint32_t magic;
  uint8_t version;
  uint8_t source;
  uint8_t type;
  uint8_t reserved;
  uint32_t sequence;
  uint32_t uptimeMs;
  uint8_t wristLow;
  uint8_t wristHigh;
  uint8_t wristPass;
  uint8_t testStarted;
  uint8_t faceDetected;
  int16_t faceId;
  uint8_t enrollmentState;
  uint16_t faceX;
  uint16_t faceY;
  uint16_t faceWidth;
  uint16_t faceHeight;
  uint16_t cameraWidth;
  uint16_t cameraHeight;
  uint8_t badgeReaderActive;
  uint16_t rtcYear;
  uint8_t rtcMonth;
  uint8_t rtcDay;
  uint8_t rtcHour;
  uint8_t rtcMinute;
  uint8_t rtcSecond;
  char barcode[48];
};

// Compile code to check the ESP-NOW message structure size is no greater than 250 bytes, actually is 92 bytes.
static_assert(sizeof(EsdNowMessage) <= 250,
              "ESP-NOW packet must remain within the payload limit");

//////////////////////////////////////////////////////////////////////////////////////////////////////////
