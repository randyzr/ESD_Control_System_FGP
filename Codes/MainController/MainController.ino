//////////////////////////////////////////////////////////////////////////////////////////////////////////
//
//  Title: Main Controller Firmware for the ESD Station
//  Description: The code defines main controller logic, which is responsible 
//               for coordinating the overall system operation, managing communication 
//               with the secondary controllers, and handling user interactions via the screen.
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
#include <Wire.h>
#include <Adafruit_SHT31.h>
#include <ESP_I2S.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include "ElecrowHmiDisplay.h"
#include "EspNowProtocol.h"
#include "HmiWorkflow.h"

// This ESP32-S3 owns the touchscreen. It does not read the HZR-171 or camera
// directly. Instead, it receives status messages from the other controllers,
// passes those values to the HMI workflow, and performs requested actions.
//
// Suggested reading order:
//   1. setup() and loop() at the bottom of this file.
//   2. processEspNowMessage() to see how remote data enters the workflow.
//   3. processWorkflowActions() to see how the workflow requests hardware work.
//   4. HmiWorkflow.h to study the screen state machine.

// ----- Hardware pins and timing settings -------------------------------------

// I2C wiring currently used by the principal ESP32-S3.
constexpr uint8_t I2C_SDA_PIN = 19;
constexpr uint8_t I2C_SCL_PIN = 20;

// Elecrow CrowPanel 7-inch HMI onboard speaker (I2S amplifier).
constexpr int8_t SPEAKER_I2S_BCLK_PIN = 42;
constexpr int8_t SPEAKER_I2S_LRCLK_PIN = 18;
constexpr int8_t SPEAKER_I2S_DATA_PIN = 17;
constexpr uint32_t SPEAKER_SAMPLE_RATE = 16000;
constexpr int16_t SPEAKER_AMPLITUDE = 12000;
constexpr char CAMERA_WARNING_WAV[] = "/audio/camera_warning.wav";

// SD SPI pinout
constexpr int8_t SD_MOSI_PIN = 11;
constexpr int8_t SD_MISO_PIN = 13;
constexpr int8_t SD_SCK_PIN = 12;
constexpr int8_t SD_CS_PIN = 10;

// SHT31 temperature and humidity sensor addresses and 
// GT911 touchscreen controller addresses.
constexpr uint8_t SHT31_ADDRESS_PRIMARY = 0x44;
constexpr uint8_t SHT31_ADDRESS_SECONDARY = 0x45;
constexpr uint8_t GT911_ADDRESS_PRIMARY = 0x14;
constexpr uint8_t GT911_ADDRESS_SECONDARY = 0x5D;
constexpr uint16_t GT911_STATUS_REGISTER = 0x814E;
constexpr uint16_t GT911_FIRST_POINT_REGISTER = 0x814F;
constexpr unsigned long READ_INTERVAL_MS = 2000;
constexpr unsigned long SENSOR_RETRY_INTERVAL_MS = 5000;

Adafruit_SHT31 sht31 = Adafruit_SHT31();
I2SClass speakerI2s;
Elecrow7InchHMI display;
HmiWorkflow *workflow = nullptr;

// Global variables

bool sht31Detected = false;
uint8_t activeSht31Address = 0;
unsigned long lastReadTime = 0;
unsigned long lastRetryTime = 0;
float lastTemperatureC = NAN;
float lastRelativeHumidity = NAN;
bool speakerReady = false;
bool sdCardReady = false;
File warningAudioFile;
volatile bool warningAudioPlaying = false;
bool warningAudioFading = false;
uint32_t warningAudioFadeStartedMs = 0;
uint32_t warningAudioBytesRemaining = 0;
TaskHandle_t warningAudioTaskHandle = nullptr;
constexpr uint32_t WARNING_AUDIO_FADE_MS = 500;
bool touchWasDown = false;
bool touchReleaseEvent = false;
uint16_t touchStartX = 0;
uint16_t touchStartY = 0;
uint16_t touchLastY = 0;
uint16_t reportScrollAnchorY = 0;
bool reportSwipeCandidate = false;
uint8_t activeGt911Address = GT911_ADDRESS_PRIMARY;
portMUX_TYPE espNowMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool wroomPacketPending = false;
volatile bool cameraPacketPending = false;
EsdNowMessage pendingWroomMessage{};
EsdNowMessage pendingCameraMessage{};
EsdNowMessage wroomStatus{};
EsdNowMessage cameraStatus{};
unsigned long lastWroomPacketMs = 0;
unsigned long lastCameraPacketMs = 0;
int16_t lastEnrolledId = -1;
bool enrollmentRequestedFromHmi = false;
uint32_t commandSequence = 0;
bool deleteAllFacesTransactionActive = false;
uint32_t deleteAllFacesTransactionSequence = 0;
uint32_t lastDeleteAllFacesSendMs = 0;
bool deleteFaceTransactionActive = false;
uint32_t deleteFaceTransactionSequence = 0;
uint32_t lastDeleteFaceSendMs = 0;
int16_t deleteFaceTransactionId = -1;
bool badgeRequestPending = false;
bool badgeReaderSessionActive = false;
uint32_t lastBadgeRequestMs = 0;
const uint8_t BROADCAST_ADDRESS[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void playMelody();
void playFailureSound();
void processWorkflowActions();

// This function decode the ESP-NOW message, but only is 
// excecuted when a message arrives. 

void onEspNowReceive(const esp_now_recv_info_t *info, const uint8_t *data,
                     int length) {
  if (length != sizeof(EsdNowMessage)) return;

  EsdNowMessage incoming{};
  memcpy(&incoming, data, sizeof(incoming));
  if (incoming.magic != ESD_MESSAGE_MAGIC ||
      incoming.version != ESD_PROTOCOL_VERSION) return;

  portENTER_CRITICAL(&espNowMux);
  if (incoming.source == NODE_WROOM) {
    pendingWroomMessage = incoming;
    wroomPacketPending = true;
  } else if (incoming.source == NODE_CAMERA) {
    pendingCameraMessage = incoming;
    cameraPacketPending = true;
  }
  portEXIT_CRITICAL(&espNowMux);
}

bool initializeEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  if (esp_wifi_set_channel(ESD_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("Failed to set ESP-NOW channel.");
    return false;
  }
  if (esp_now_init() != ESP_OK) {
    Serial.println("Failed to initialize ESP-NOW.");
    return false;
  }
  // Here the ESP-NOW library understand the function onEspNowReceive() as a callback function.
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
  Serial.print("Principal HMI MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.printf("ESP-NOW receiver ready on channel %u.\n", ESD_ESPNOW_CHANNEL);
  return true;
}

void processEspNowMessage(EsdNowMessage incoming) {
  incoming.barcode[sizeof(incoming.barcode) - 1] = '\0';
  if (incoming.source == NODE_WROOM && incoming.type == MESSAGE_WROOM_STATUS) {
    wroomStatus = incoming;
    if (incoming.badgeReaderActive) {
      badgeReaderSessionActive = true;
      badgeRequestPending = false;
    }
    lastWroomPacketMs = millis();
    workflow->onTestStatus(incoming.testStarted, incoming.wristLow,
                           incoming.wristHigh, incoming.wristPass, millis());
    workflow->onDateTime(incoming.rtcYear, incoming.rtcMonth, incoming.rtcDay,
                         incoming.rtcHour, incoming.rtcMinute,
                         incoming.rtcSecond);
    // The result packet correctly reports badgeReaderActive=false because the
    // C5 stops the reader before sending it. Accept the result whenever the
    // workflow is still waiting for a badge, even if the transport flag has
    // already transitioned to inactive.
    if (incoming.barcode[0] &&
        (badgeReaderSessionActive || badgeRequestPending ||
         workflow->badgeSessionRequested())) {
      badgeReaderSessionActive = false;
      badgeRequestPending = false;
      workflow->onBadge(incoming.barcode);
    }
    Serial.printf("WROOM #%lu: low=%u high=%u pass=%u test=%u barcode=%s\n",
                  static_cast<unsigned long>(incoming.sequence), incoming.wristLow,
                  incoming.wristHigh, incoming.wristPass, incoming.testStarted,
                  incoming.barcode);
  } else if (incoming.source == NODE_CAMERA &&
             incoming.type == MESSAGE_CAMERA_STATUS) {
    cameraStatus = incoming;
    lastCameraPacketMs = millis();
    // Complete a successful enrollment before repainting live tracking data.
    // Otherwise this packet redraws the enrollment guide immediately before
    // the full Test screen and can produce a visible one-frame jump.
    workflow->onEnrollmentStatus(incoming.faceId, incoming.enrollmentState);
    workflow->onFaceStatus(incoming.faceDetected, incoming.faceId,
                           incoming.faceX, incoming.faceY,
                           incoming.faceWidth, incoming.faceHeight,
                           incoming.cameraWidth, incoming.cameraHeight);
    if (incoming.enrollmentState == 2) {
      lastEnrolledId = incoming.faceId;
      enrollmentRequestedFromHmi = false;
    } else if (incoming.enrollmentState == 3) {
      enrollmentRequestedFromHmi = false;
    } else if (incoming.enrollmentState == 1) {
      enrollmentRequestedFromHmi = false;
    }
    Serial.printf("CAMERA #%lu: face=%u id=%d enrollment=%u\n",
                  static_cast<unsigned long>(incoming.sequence),
                  incoming.faceDetected, incoming.faceId,
                  incoming.enrollmentState);
  } else if (incoming.source == NODE_CAMERA &&
             incoming.type == MESSAGE_DELETE_ALL_FACES_ACK) {
    if (deleteAllFacesTransactionActive &&
        incoming.sequence == deleteAllFacesTransactionSequence) {
      deleteAllFacesTransactionActive = false;
      workflow->onDeleteAllFacesAcknowledged();
      Serial.printf("Camera confirmed delete-all transaction %lu.\n",
                    static_cast<unsigned long>(incoming.sequence));
    }
  } else if (incoming.source == NODE_CAMERA &&
             incoming.type == MESSAGE_DELETE_FACE_ACK) {
    if (deleteFaceTransactionActive &&
        incoming.sequence == deleteFaceTransactionSequence &&
        incoming.faceId == deleteFaceTransactionId) {
      deleteFaceTransactionActive = false;
      workflow->onDeleteFaceAcknowledged(incoming.faceId);
      Serial.printf("Camera confirmed face-delete transaction %lu for ID %d.\n",
                    static_cast<unsigned long>(incoming.sequence),
                    incoming.faceId);
    }
  }
  processWorkflowActions();
}

void processEspNowMessages() {
  EsdNowMessage wroomIncoming{};
  EsdNowMessage cameraIncoming{};
  bool hasWroomMessage = false;
  bool hasCameraMessage = false;

  portENTER_CRITICAL(&espNowMux);
  if (wroomPacketPending) {
    wroomIncoming = pendingWroomMessage;
    wroomPacketPending = false;
    hasWroomMessage = true;
  }
  if (cameraPacketPending) {
    cameraIncoming = pendingCameraMessage;
    cameraPacketPending = false;
    hasCameraMessage = true;
  }
  portEXIT_CRITICAL(&espNowMux);

  if (hasWroomMessage) processEspNowMessage(wroomIncoming);
  if (hasCameraMessage) processEspNowMessage(cameraIncoming);
}

// ----- Speaker and sound feedback -------------------------------------------
// Audio is generated as simple square-wave samples and sent to the I2S amplifier.

void playTone(uint16_t frequencyHz, uint16_t durationMs,
              uint8_t relativeVolumePercent = 100) {
  constexpr size_t FRAMES_PER_BUFFER = 128;
  int16_t stereoBuffer[FRAMES_PER_BUFFER * 2];
  const uint32_t totalFrames =
      (SPEAKER_SAMPLE_RATE * static_cast<uint32_t>(durationMs)) / 1000;
  const uint32_t halfPeriodFrames = SPEAKER_SAMPLE_RATE / (2 * frequencyHz);
  uint32_t framesWritten = 0;

  while (framesWritten < totalFrames) {
    const size_t framesThisPass =
        min(static_cast<uint32_t>(FRAMES_PER_BUFFER), totalFrames - framesWritten);

    for (size_t frame = 0; frame < framesThisPass; ++frame) {
      const uint32_t absoluteFrame = framesWritten + frame;
      const int16_t sample =
          ((absoluteFrame / halfPeriodFrames) % 2 == 0)
              ? (static_cast<int64_t>(SPEAKER_AMPLITUDE) *
                 workflow->volumePercent() * workflow->volumeGainPercent() *
                 relativeVolumePercent) / 1000000
              : -(static_cast<int64_t>(SPEAKER_AMPLITUDE) *
                  workflow->volumePercent() * workflow->volumeGainPercent() *
                  relativeVolumePercent) / 1000000;

      stereoBuffer[frame * 2] = sample;
      stereoBuffer[frame * 2 + 1] = sample;
    }

    speakerI2s.write(reinterpret_cast<uint8_t *>(stereoBuffer),
                     framesThisPass * 2 * sizeof(int16_t));
    framesWritten += framesThisPass;
  }
}

void playSilence(uint16_t durationMs) {
  constexpr size_t FRAMES_PER_BUFFER = 128;
  int16_t stereoBuffer[FRAMES_PER_BUFFER * 2] = {};
  uint32_t framesRemaining =
      (SPEAKER_SAMPLE_RATE * static_cast<uint32_t>(durationMs)) / 1000;

  while (framesRemaining > 0) {
    const size_t framesThisPass =
        min(static_cast<uint32_t>(FRAMES_PER_BUFFER), framesRemaining);
    speakerI2s.write(reinterpret_cast<uint8_t *>(stereoBuffer),
                     framesThisPass * 2 * sizeof(int16_t));
    framesRemaining -= framesThisPass;
  }
}

void playMelody() {
  if (!speakerReady || warningAudioPlaying) {
    Serial.println("Speaker is not available.");
    return;
  }

  const uint8_t toneVolume = workflow->passFailVolumePercent();
  playTone(523, 160, toneVolume);
  playSilence(50);
  playTone(659, 160, toneVolume);
  playSilence(50);
  playTone(784, 240, toneVolume);
  playSilence(80);
}

void playFailureSound() {
  if (!speakerReady || warningAudioPlaying) {
    Serial.println("Speaker is not available.");
    return;
  }
  const uint8_t toneVolume = workflow->passFailVolumePercent();
  playTone(392, 180, toneVolume);
  playSilence(70);
  playTone(294, 220, toneVolume);
  playSilence(70);
  playTone(196, 320, toneVolume);
}

void warningAudioTask(void *parameter);

bool startCameraWarningAudio() {
  if (!speakerReady || !sdCardReady || warningAudioPlaying || !workflow ||
      workflow->screen() != HmiWorkflow::Screen::FaceScan) return false;
  warningAudioFile = SD.open(CAMERA_WARNING_WAV, FILE_READ);
  if (!warningAudioFile) {
    Serial.println("Missing SD audio file: /camera_warning.wav");
    return false;
  }

  uint8_t riff[12];
  if (warningAudioFile.read(riff, sizeof(riff)) != sizeof(riff) ||
      memcmp(riff, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
    Serial.println("Camera warning is not a valid RIFF/WAVE file.");
    warningAudioFile.close();
    return false;
  }

  uint16_t format = 0, channels = 0, bits = 0;
  uint32_t sampleRate = 0;
  bool dataFound = false;
  uint32_t dataSize = 0;
  while (warningAudioFile.available()) {
    uint8_t chunk[8];
    if (warningAudioFile.read(chunk, sizeof(chunk)) != sizeof(chunk)) break;
    const uint32_t size = static_cast<uint32_t>(chunk[4]) |
                          (static_cast<uint32_t>(chunk[5]) << 8) |
                          (static_cast<uint32_t>(chunk[6]) << 16) |
                          (static_cast<uint32_t>(chunk[7]) << 24);
    if (memcmp(chunk, "fmt ", 4) == 0 && size >= 16) {
      uint8_t fmt[16];
      if (warningAudioFile.read(fmt, sizeof(fmt)) != sizeof(fmt)) break;
      format = fmt[0] | (fmt[1] << 8);
      channels = fmt[2] | (fmt[3] << 8);
      sampleRate = static_cast<uint32_t>(fmt[4]) |
                   (static_cast<uint32_t>(fmt[5]) << 8) |
                   (static_cast<uint32_t>(fmt[6]) << 16) |
                   (static_cast<uint32_t>(fmt[7]) << 24);
      bits = fmt[14] | (fmt[15] << 8);
      if (size > 16) warningAudioFile.seek(warningAudioFile.position() + size - 16);
    } else if (memcmp(chunk, "data", 4) == 0) {
      dataFound = true;
      dataSize = size;
      break;
    } else {
      warningAudioFile.seek(warningAudioFile.position() + size + (size & 1));
    }
  }
  if (!dataFound || dataSize == 0 || format != 1 || channels != 1 ||
      bits != 16 || sampleRate < 8000 || sampleRate > 48000) {
    Serial.println("Camera warning must be 8-48 kHz, 16-bit mono PCM WAV.");
    warningAudioFile.close();
    return false;
  }

  const uint32_t playbackRate = sampleRate;
  speakerI2s.end();
  if (!speakerI2s.begin(I2S_MODE_STD, playbackRate,
                        I2S_DATA_BIT_WIDTH_16BIT,
                        I2S_SLOT_MODE_STEREO)) {
    Serial.println("Could not set the speaker to the WAV sample rate.");
    warningAudioFile.close();
    speakerReady = false;
    return false;
  }
  warningAudioPlaying = true;
  warningAudioFading = false;
  warningAudioBytesRemaining = dataSize;
  if (xTaskCreatePinnedToCore(warningAudioTask, "warning_audio", 8192, nullptr,
                              1, &warningAudioTaskHandle, 0) != pdPASS) {
    warningAudioPlaying = false;
    warningAudioTaskHandle = nullptr;
    warningAudioFile.close();
    speakerI2s.end();
    speakerReady = speakerI2s.begin(
        I2S_MODE_STD, SPEAKER_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
        I2S_SLOT_MODE_STEREO);
    Serial.println("Could not start the camera-warning audio task.");
    return false;
  }
  Serial.printf("Playing camera-position warning at %lu Hz (source %lu Hz).\n",
                static_cast<unsigned long>(playbackRate),
                static_cast<unsigned long>(sampleRate));
  return true;
}

void serviceWarningAudio() {
  if (!warningAudioPlaying) return;
  uint8_t activeVolume = workflow ? workflow->volumePercent() : 40;
  if (workflow && workflow->screen() != HmiWorkflow::Screen::FaceScan) {
    if (!warningAudioFading) {
      warningAudioFading = true;
      warningAudioFadeStartedMs = millis();
      Serial.println("Leaving Facial Recognition; fading camera warning.");
    }
    const uint32_t fadeElapsed = millis() - warningAudioFadeStartedMs;
    if (fadeElapsed >= WARNING_AUDIO_FADE_MS) {
      warningAudioFile.close();
      warningAudioBytesRemaining = 0;
      speakerI2s.end();
      speakerReady = speakerI2s.begin(
          I2S_MODE_STD, SPEAKER_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
          I2S_SLOT_MODE_STEREO);
      warningAudioFading = false;
      warningAudioPlaying = false;
      Serial.println("Camera-position warning faded out.");
      return;
    }
    activeVolume = static_cast<uint8_t>(
        (static_cast<uint32_t>(activeVolume) *
         (WARNING_AUDIO_FADE_MS - fadeElapsed)) /
        WARNING_AUDIO_FADE_MS);
  }

  constexpr size_t MONO_SAMPLES = 2048;
  static int16_t mono[MONO_SAMPLES];
  static int16_t stereo[MONO_SAMPLES * 2];
  const size_t requestedBytes = min(static_cast<uint32_t>(sizeof(mono)),
                                    warningAudioBytesRemaining);
  const size_t bytesRead = warningAudioFile.read(
      reinterpret_cast<uint8_t *>(mono), requestedBytes);
  const size_t sampleCount = bytesRead / sizeof(int16_t);
  if (sampleCount == 0) {
    warningAudioFile.close();
    warningAudioFading = false;
    warningAudioBytesRemaining = 0;
    // Allow the final DMA buffers to reach the amplifier before stopping I2S.
    delay(100);
    speakerI2s.end();
    speakerReady = speakerI2s.begin(
        I2S_MODE_STD, SPEAKER_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
        I2S_SLOT_MODE_STEREO);
    warningAudioPlaying = false;
    Serial.println("Camera-position warning finished.");
    return;
  }
  warningAudioBytesRemaining -= bytesRead;
  for (size_t index = 0; index < sampleCount; ++index) {
    // The source voice is about -21 dBFS RMS and peaks near 64%. A 1.55x gain
    // raises it close to full scale without the clipping noise caused by 2x.
    int32_t sample =
        (static_cast<int64_t>(mono[index]) * activeVolume *
         workflow->volumeGainPercent() * 42) / 200000;
    if (sample > INT16_MAX) sample = INT16_MAX;
    if (sample < INT16_MIN) sample = INT16_MIN;
    stereo[index * 2] = static_cast<int16_t>(sample);
    stereo[index * 2 + 1] = static_cast<int16_t>(sample);
  }
  speakerI2s.write(reinterpret_cast<uint8_t *>(stereo),
                   sampleCount * 2 * sizeof(int16_t));
}

void warningAudioTask(void *parameter) {
  while (warningAudioPlaying) serviceWarningAudio();
  warningAudioTaskHandle = nullptr;
  vTaskDelete(nullptr);
}

bool initializeSpeaker() {
  speakerI2s.setPins(SPEAKER_I2S_BCLK_PIN, SPEAKER_I2S_LRCLK_PIN,
                     SPEAKER_I2S_DATA_PIN);

  if (!speakerI2s.begin(I2S_MODE_STD, SPEAKER_SAMPLE_RATE,
                        I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("Failed to initialize the I2S speaker.");
    return false;
  }

  Serial.println("I2S speaker initialized.");
  return true;
}

void requestOneBadgeRead() {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_READ_BADGE;
  command.sequence = ++commandSequence;
  command.uptimeMs = millis();
  badgeRequestPending = true;
  badgeReaderSessionActive = false;
  lastBadgeRequestMs = millis();
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  Serial.println("One-shot badge read requested from HMI.");
}

void requestBadgePreparation() {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_PREPARE_BADGE;
  command.sequence = ++commandSequence;
  command.uptimeMs = millis();
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  Serial.println("Badge-reader host-mode preparation sent.");
}

void stopBadgeRead() {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_STOP_BADGE;
  command.sequence = ++commandSequence;
  command.uptimeMs = millis();
  badgeRequestPending = false;
  badgeReaderSessionActive = false;
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  Serial.println("Badge-reader stop command sent.");
}

void requestDateTimeUpdate(uint16_t year, uint8_t month, uint8_t day,
                           uint8_t hour, uint8_t minute) {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_SET_DATETIME;
  command.sequence = ++commandSequence;
  command.uptimeMs = millis();
  command.rtcYear = year;
  command.rtcMonth = month;
  command.rtcDay = day;
  command.rtcHour = hour;
  command.rtcMinute = minute;
  command.rtcSecond = 0;
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  Serial.printf("RTC update requested: %04u-%02u-%02u %02u:%02u:00\n",
                year, month, day, hour, minute);
}

void requestFaceEnrollment() {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_ENROLL_FACE;
  command.sequence = ++commandSequence;
  command.uptimeMs = millis();
  enrollmentRequestedFromHmi = true;
  // Retry the exact same transaction ID. The camera deduplicates it, so this
  // improves radio reliability without enrolling the same person repeatedly.
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  Serial.println("Face enrollment requested from HMI.");
}

void requestCameraPowerMode(bool lowPower) {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = lowPower ? MESSAGE_CAMERA_LOW_POWER
                          : MESSAGE_CAMERA_NORMAL_POWER;
  command.sequence = ++commandSequence;
  command.uptimeMs = millis();
  // Repeat one transaction ID for radio reliability; the camera deduplicates
  // the request before changing its capture and CPU operating state.
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  Serial.println(lowPower ? "Camera low-power command sent."
                          : "Camera normal-power command sent.");
}

void sendDeleteAllFacesTransaction() {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_DELETE_ALL_FACES;
  command.sequence = deleteAllFacesTransactionSequence;
  command.uptimeMs = millis();
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  lastDeleteAllFacesSendMs = millis();
  Serial.printf("Delete-all-faces transaction %lu sent to camera.\n",
                static_cast<unsigned long>(deleteAllFacesTransactionSequence));
}

void requestDeleteAllFaces() {
  deleteAllFacesTransactionSequence = ++commandSequence;
  deleteAllFacesTransactionActive = true;
  sendDeleteAllFacesTransaction();
}

void serviceDeleteAllFacesTransaction(uint32_t now) {
  if (deleteAllFacesTransactionActive &&
      now - lastDeleteAllFacesSendMs >= 1000) {
    // Reuse one transaction number. The camera deduplicates the command and
    // echoes this number in its acknowledgement.
    sendDeleteAllFacesTransaction();
  }
}

void sendDeleteFaceTransaction() {
  EsdNowMessage command{};
  command.magic = ESD_MESSAGE_MAGIC;
  command.version = ESD_PROTOCOL_VERSION;
  command.source = 0;
  command.type = MESSAGE_DELETE_FACE;
  command.sequence = deleteFaceTransactionSequence;
  command.uptimeMs = millis();
  command.faceId = deleteFaceTransactionId;
  for (uint8_t attempt = 0; attempt < 5; ++attempt) {
    esp_now_send(BROADCAST_ADDRESS,
                 reinterpret_cast<const uint8_t *>(&command), sizeof(command));
    delay(40);
  }
  lastDeleteFaceSendMs = millis();
  Serial.printf("Delete face transaction %lu sent for ID %d.\n",
                static_cast<unsigned long>(deleteFaceTransactionSequence),
                deleteFaceTransactionId);
}

void requestDeleteFace(int16_t faceId) {
  deleteFaceTransactionSequence = ++commandSequence;
  deleteFaceTransactionId = faceId;
  deleteFaceTransactionActive = true;
  sendDeleteFaceTransaction();
}

void serviceDeleteFaceTransaction(uint32_t now) {
  if (deleteFaceTransactionActive && now - lastDeleteFaceSendMs >= 1000) {
    sendDeleteFaceTransaction();
  }
}

// ----- HMI, SD card, and touch input -----------------------------------------

void drawEnvironmentValues() {
  display.fillRect(0, 360, 800, 80, 0x0841);
  display.setTextDatum(middle_center);
  display.setTextColor(TFT_WHITE, 0x0841);
  display.setTextSize(2);

  if (isnan(lastTemperatureC) || isnan(lastRelativeHumidity)) {
    display.drawString("Waiting for SHT31 measurements...", 400, 400);
    return;
  }

  char environmentText[80];
  snprintf(environmentText, sizeof(environmentText),
           "Temperature: %.2f C     Humidity: %.2f %%RH", lastTemperatureC,
           lastRelativeHumidity);
  display.drawString(environmentText, 400, 400);
}

void initializeInterface() {
  display.init();
  display.setRotation(0);
  display.setBrightness(220);
  workflow = new HmiWorkflow(display, sdCardReady);
  workflow->begin();
}

// To initialize the SD card, defining the pins connections

bool initializeSdCard() {
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (!SD.begin(SD_CS_PIN, SPI, 1000000)) {
    Serial.println("HMI SD card mount failed.");
    return false;
  }
  if (SD.cardType() == CARD_NONE) {
    Serial.println("HMI SD card not detected.");
    return false;
  }
  Serial.printf("HMI SD card ready: %llu MB.\n",
                SD.cardSize() / (1024ULL * 1024ULL));
  return true;
}

// This function ask the GT911 touch controller for read a register value 
// that contain the X and Y position of the touched point by the user.

bool readGt911Register(uint16_t reg, uint8_t *data, size_t length) {
  Wire.beginTransmission(activeGt911Address);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = Wire.requestFrom(activeGt911Address, length);
  if (received != length) {
    return false;
  }

  for (size_t index = 0; index < length; ++index) {
    data[index] = Wire.read();
  }

  return true;
}

void clearGt911Status() {
  Wire.beginTransmission(activeGt911Address);
  Wire.write(static_cast<uint8_t>(GT911_STATUS_REGISTER >> 8));
  Wire.write(static_cast<uint8_t>(GT911_STATUS_REGISTER & 0xFF));
  Wire.write(0);
  Wire.endTransmission();
}

bool selectGt911Address() {
  const uint8_t candidates[] = {GT911_ADDRESS_PRIMARY,
                                GT911_ADDRESS_SECONDARY};
  for (uint8_t address : candidates) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      activeGt911Address = address;
      Serial.printf("GT911 touch controller detected at 0x%02X.\n",
                    activeGt911Address);
      return true;
    }
  }
  Serial.println("GT911 touch controller not detected at 0x14 or 0x5D.");
  return false;
}

bool readTouch(uint16_t &x, uint16_t &y) {
  touchReleaseEvent = false;
  uint8_t status = 0;
  if (!readGt911Register(GT911_STATUS_REGISTER, &status, 1)) {
    return false;
  }

  const bool dataReady = (status & 0x80) != 0;
  const uint8_t touchCount = status & 0x0F;

  if (!dataReady) {
    return false;
  }

  if (touchCount == 0) {
    touchReleaseEvent = true;
    clearGt911Status();
    return false;
  }
  if (touchCount > 5) {
    clearGt911Status();
    return false;
  }

  uint8_t pointData[8] = {};
  if (!readGt911Register(GT911_FIRST_POINT_REGISTER, pointData,
                         sizeof(pointData))) {
    clearGt911Status();
    return false;
  }

  const uint16_t rawX = pointData[1] | (pointData[2] << 8);
  const uint16_t rawY = pointData[3] | (pointData[4] << 8);
  clearGt911Status();

  // With display rotation 0, both GT911 axes match the displayed coordinates.
  // Live keyboard samples confirmed that inverting rawY maps the top row onto
  // the middle row (for example, visible R was interpreted as F).
  x = constrain(rawX, 0, 799);
  y = constrain(rawY, 0, 479);
  return true;
}

void printEnvironmentValues() {
  if (isnan(lastTemperatureC) || isnan(lastRelativeHumidity)) {
    Serial.println("Environment: SHT31 measurement not available.");
    return;
  }

  Serial.print("Environment on button press -> Temperature: ");
  Serial.print(lastTemperatureC, 2);
  Serial.print(" C | Humidity: ");
  Serial.print(lastRelativeHumidity, 2);
  Serial.println(" %RH");
}

void handleTouch() {
  uint16_t touchX = 0;
  uint16_t touchY = 0;
  const bool touched = readTouch(touchX, touchY);

  if (touched && !touchWasDown) {
    const bool screenWasAwake = workflow->screenAwake();
    touchWasDown = true;
    touchStartX = touchX;
    touchStartY = touchY;
    touchLastY = touchY;
    reportScrollAnchorY = touchY;
    reportSwipeCandidate = screenWasAwake &&
        workflow->screen() == HmiWorkflow::Screen::Report &&
        touchY >= 100 && touchY < 380;
    Serial.printf("Workflow touch: x=%u, y=%u\n", touchX, touchY);
    workflow->handleTouch(touchX, touchY);
    processWorkflowActions();
  } else if (touched && touchWasDown) {
    touchLastY = touchY;
    if (reportSwipeCandidate &&
        workflow->screen() == HmiWorkflow::Screen::Report) {
      const int16_t travel = static_cast<int16_t>(touchY) -
                             static_cast<int16_t>(reportScrollAnchorY);
      if (abs(travel) >= 18) {
        const int16_t rows = abs(travel) / 18;
        // Finger upward reveals later rows; finger downward reveals earlier.
        workflow->handleReportScroll(travel < 0 ? rows : -rows);
        reportScrollAnchorY = static_cast<uint16_t>(
            static_cast<int16_t>(reportScrollAnchorY) +
            (travel < 0 ? -rows * 18 : rows * 18));
      }
    }
  } else if (touchReleaseEvent && touchWasDown) {
    reportSwipeCandidate = false;
    touchWasDown = false;
  }
}

void processWorkflowActions() {

  if (workflow->consumeBadgeStopRequest()) stopBadgeRead();
  if (workflow->consumeCameraNormalPowerRequest()) {
    requestCameraPowerMode(false);
  }
  if (workflow->consumeCameraLowPowerRequest()) {
    requestCameraPowerMode(true);
  }
  if (workflow->consumeBadgePrepareRequest()) requestBadgePreparation();
  if (workflow->consumeBadgeRequest()) requestOneBadgeRead();
  if (workflow->consumeEnrollmentRequest()) requestFaceEnrollment();
  if (workflow->consumeDeleteFacesRequest()) requestDeleteAllFaces();
  int16_t faceIdToDelete;
  if (workflow->consumeDeleteFaceRequest(faceIdToDelete)) {
    requestDeleteFace(faceIdToDelete);
  }
  uint16_t year;
  uint8_t month, day, hour, minute;
  if (workflow->consumeDateTimeRequest(year, month, day, hour, minute)) {
    requestDateTimeUpdate(year, month, day, hour, minute);
  }

  const HmiWorkflow::Sound sound = workflow->consumeSound();
  if (sound == HmiWorkflow::Sound::Success) {
    playMelody();
  } else if (sound == HmiWorkflow::Sound::Failure) {
    playFailureSound();
  } else if (sound == HmiWorkflow::Sound::CameraWarning) {
    startCameraWarningAudio();
  }
}

// ----- Temperature/humidity sensor support ----------------------------------

uint8_t scanI2cBus() {
  uint8_t deviceCount = 0;

  Serial.println("Scanning I2C bus...");

  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    const uint8_t error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("I2C device found at 0x");
      if (address < 0x10) {
        Serial.print('0');
      }
      Serial.println(address, HEX);
      ++deviceCount;
    }
  }

  if (deviceCount == 0) {
    Serial.println("No I2C devices found.");
  }

  return deviceCount;
}

bool initializeSht31() {
  if (sht31.begin(SHT31_ADDRESS_PRIMARY)) {
    activeSht31Address = SHT31_ADDRESS_PRIMARY;
    sht31.heater(false);
    Serial.printf("SHT31 heater state: %s\n",
                  sht31.isHeaterEnabled() ? "ON" : "OFF");
    return true;
  }

  if (sht31.begin(SHT31_ADDRESS_SECONDARY)) {
    activeSht31Address = SHT31_ADDRESS_SECONDARY;
    sht31.heater(false);
    Serial.printf("SHT31 heater state: %s\n",
                  sht31.isHeaterEnabled() ? "ON" : "OFF");
    return true;
  }

  activeSht31Address = 0;
  return false;
}

// ----- Arduino entry points --------------------------------------------------
// setup() runs once after boot. loop() then repeats for the life of the device.

const char *resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "POWER ON";
    case ESP_RST_EXT: return "EXTERNAL RESET";
    case ESP_RST_SW: return "SOFTWARE RESET";
    case ESP_RST_PANIC: return "CPU PANIC";
    case ESP_RST_INT_WDT: return "INTERRUPT WATCHDOG";
    case ESP_RST_TASK_WDT: return "TASK WATCHDOG";
    case ESP_RST_WDT: return "OTHER WATCHDOG";
    case ESP_RST_DEEPSLEEP: return "DEEP SLEEP WAKE";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO RESET";
    default: return "UNKNOWN";
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("========================================");
  Serial.println("ESD System - Principal Microcontroller");
  Serial.println("SHT31 temperature and humidity monitor");
  Serial.println("========================================");
  const esp_reset_reason_t resetReason = esp_reset_reason();
  Serial.printf("Last reset reason: %s (%d).\n", resetReasonName(resetReason),
                static_cast<int>(resetReason));

  sdCardReady = initializeSdCard();
  initializeInterface();
  speakerReady = initializeSpeaker();
  initializeEspNow();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);

  scanI2cBus();
  selectGt911Address();
  sht31Detected = initializeSht31();

  if (sht31Detected) {
    Serial.print("SHT31 detected at I2C address 0x");
    Serial.println(activeSht31Address, HEX);
  } else {
    Serial.println("SHT31 not detected at 0x44 or 0x45.");
    Serial.println("Check power, ground, SDA GPIO19, and SCL GPIO20.");
  }
}

void loop() {
  const unsigned long now = millis();

  handleTouch();
  processEspNowMessages();
  workflow->tick(now);
  processWorkflowActions();
  serviceDeleteAllFacesTransaction(now);
  serviceDeleteFaceTransaction(now);
  if (!sht31Detected) {
    if (now - lastRetryTime >= SENSOR_RETRY_INTERVAL_MS) {
      lastRetryTime = now;
      Serial.println("Retrying SHT31 detection...");
      scanI2cBus();
      sht31Detected = initializeSht31();

      if (sht31Detected) {
        Serial.print("SHT31 detected at I2C address 0x");
        Serial.println(activeSht31Address, HEX);
      }
    }
  } else if (now - lastReadTime >= READ_INTERVAL_MS) {
    lastReadTime = now;

    if (!sht31.readBoth(&lastTemperatureC, &lastRelativeHumidity)) {
      lastTemperatureC = NAN;
      lastRelativeHumidity = NAN;
    }

    if (isnan(lastTemperatureC) || isnan(lastRelativeHumidity)) {
      Serial.println("SHT31 read failed; sensor will be reinitialized.");
      sht31Detected = false;
      lastRetryTime = now;
      lastTemperatureC = NAN;
      lastRelativeHumidity = NAN;
    } else {
      lastTemperatureC += workflow->temperatureOffsetC();
      lastRelativeHumidity += workflow->humidityOffsetRh();
      Serial.print("Temperature: ");
      Serial.print(lastTemperatureC, 2);
      Serial.print(" C | Humidity: ");
      Serial.print(lastRelativeHumidity, 2);
      Serial.println(" %RH");
    }

    workflow->setEnvironment(lastTemperatureC, lastRelativeHumidity);
  }

  delay(10);
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////
