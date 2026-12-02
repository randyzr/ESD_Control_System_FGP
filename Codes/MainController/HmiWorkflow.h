//////////////////////////////////////////////////////////////////////////////////////////////////////////
//
//  Title: Main Controller C++ header for the ESD Station
//  Description: This code defines a class that implements the touch screen logic,
//               HMI state machine logic, graphics generationg through LovyanGFX library 
//               and user data management. This code only include functions that are 
//               inside a class that are used in the MainController.ino code.
//               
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
#include <LovyanGFX.hpp>
#include <Preferences.h>
#include <SD.h>

// Think of this class as the station's rule book. "screen_" is the current
// state. Events such as a touch, camera packet, badge, or tester packet update
// stored data and may call changeScreen() to move to the next state.
//
// Learning map:
//   - tick(): handles time-based transitions.
//   - onFaceStatus(), onBadge(), onTestStatus(): receive external events.
//   - handleTouch(): translates screen touches into actions.
//   - changeScreen() and draw(): perform state transitions and rendering.
//   - initializeReport()/appendCurrentTestRecord(): manage the CSV report.

class HmiWorkflow {
 public:
  static constexpr uint32_t TEST_SAMPLE_DELAY_MS = 1500;
  static constexpr uint32_t TEST_WORKFLOW_IDLE_TIMEOUT_MS = 90000;
  static constexpr uint32_t GENERAL_IDLE_TIMEOUT_MS = 15000;
  static constexpr uint32_t CONFIG_IDLE_TIMEOUT_MS = 30000;
  static constexpr uint32_t BADGE_SCAN_TIMEOUT_MS = 45000;
  static constexpr uint32_t BADGE_POWER_SETTLE_DELAY_MS = 3000;
  static constexpr uint32_t BADGE_READER_ENABLE_DELAY_MS = 4500;
  static constexpr uint32_t FACE_ENROLLMENT_TIMEOUT_MS = 30000;
  static constexpr uint32_t FACE_ENROLLMENT_STABLE_MS = 5000;
  static constexpr uint32_t FACE_RESULT_DISPLAY_MS = 600;
  static constexpr uint32_t FACE_CACHE_MAX_AGE_MS = 5000;
  static constexpr uint32_t FACE_SCAN_TIMEOUT_MS = 20000;
  static constexpr uint32_t CAMERA_RESET_TIMEOUT_MS = 12000;
  static constexpr uint32_t CAMERA_RESET_SUCCESS_MS = 1500;

  enum class Screen : uint8_t {
    Welcome,
    Settings,
    AdminAuth,
    AdminUsers,
    AdminAdd,
    SystemConfig,
    FactoryResetSync,
    FaceScan,
    BadgeScan,
    Registration,
    FaceConsent,
    RegistrationLimit,
    FaceEnrollment,
    Test,
    Failure,
    Thanks,
    Report,
    ReportStartDate,
    ReportEndDate,
    ReportTimeRange,
    ReportResult,
    StoredUsers,
    DateTime,
    Diagnostic,
  };

  enum class Sound : uint8_t { None, Success, Failure, CameraWarning };

  explicit HmiWorkflow(Elecrow7InchHMI &display, bool sdCardReady)
      : display_(display), trackerSprite_(&display),
        testProgressSprite_(&display), reportTableSprite_(&display),
        usersTableSprite_(&display),
        sdCardReady_(sdCardReady) {}

  void begin() {
    trackerSprite_.setPsram(true);
    trackerSprite_.setColorDepth(16);
    trackerSpriteReady_ = trackerSprite_.createSprite(300, 235) != nullptr;
    testProgressSprite_.setPsram(true);
    testProgressSprite_.setColorDepth(16);
    testProgressSpriteReady_ =
        testProgressSprite_.createSprite(496, 41) != nullptr;
    reportTableSprite_.setPsram(true);
    reportTableSprite_.setColorDepth(16);
    reportTableSpriteReady_ =
        reportTableSprite_.createSprite(780, 220) != nullptr;
    usersTableSprite_.setPsram(true);
    usersTableSprite_.setColorDepth(16);
    usersTableSpriteReady_ =
        usersTableSprite_.createSprite(760, 250) != nullptr;
    initializeRegistry();
    initializeAdmins();
    initializeSystemSettings();
    initializeReport();
    changeScreen(Screen::Welcome);
  }

  void setEnvironment(float temperatureC, float humidity) {
    temperatureC_ = temperatureC;
    humidity_ = humidity;
    drawFooter();
  }

  void tick(uint32_t now) {
    // Timers are checked without delay(), allowing communication and touch to
    // continue while a screen is waiting.
    if (screen_ == Screen::FactoryResetSync) {
      if (cameraResetPending_ &&
          timerExpired(now, cameraResetStatusMs_, CAMERA_RESET_TIMEOUT_MS)) {
        cameraResetPending_ = false;
        cameraResetFailed_ = true;
        Serial.println("Factory reset camera synchronization timed out.");
        drawFactoryResetSync();
      } else if (cameraResetSucceeded_ &&
                 timerExpired(now, cameraResetStatusMs_,
                              CAMERA_RESET_SUCCESS_MS)) {
        changeScreen(Screen::Welcome);
      }
    }
    if (screenAwake_ && screenOffMinutes_ > 0 &&
        timerExpired(now, lastInteractionMs_,
                     static_cast<uint32_t>(screenOffMinutes_) * 60000UL)) {
      screenAwake_ = false;
      display_.setBrightness(0);
      Serial.println("Screen backlight turned off after inactivity.");
    }
    if (screen_ == Screen::Registration &&
        timerExpired(now, registrationCaretToggleMs_, 500)) {
      registrationCaretToggleMs_ = now;
      registrationCaretVisible_ = !registrationCaretVisible_;
      redrawRegistrationField(activeField_);
    }
    if (screen_ == Screen::FaceScan && recognizedFaceId_ >= 0 &&
        timerExpired(now, screenStartedMs_, FACE_RESULT_DISPLAY_MS)) {
      completeFacialIdentification();
    } else if (screen_ == Screen::FaceScan &&
               timerExpired(now, screenStartedMs_, FACE_SCAN_TIMEOUT_MS)) {
      changeScreen(Screen::Welcome);
    }
    if (screen_ == Screen::FaceScan && recognizedFaceId_ < 0 &&
        !cameraWarningPlayed_ && timerExpired(now, screenStartedMs_, 3000)) {
      cameraWarningPlayed_ = true;
      pendingSound_ = Sound::CameraWarning;
    }

    if (badgeReaderEnabling_ && !badgeHostPrepared_ &&
        timerExpired(now, badgeReaderEnableStartedMs_,
                     BADGE_POWER_SETTLE_DELAY_MS)) {
      badgeHostPrepared_ = true;
      badgePrepareRequest_ = true;
      Serial.println("Camera low-power voltage settled; GM67 host mode requested.");
    }
    if (badgeReaderEnabling_ &&
        timerExpired(now, badgeReaderEnableStartedMs_,
                     BADGE_READER_ENABLE_DELAY_MS)) {
      badgeReaderEnabling_ = false;
      badgeScanning_ = true;
      badgeScanStartedMs_ = now;
      badgeRequest_ = true;
      draw();
      Serial.println("GM67 enable settling complete; badge read requested.");
    }

    if (screen_ == Screen::BadgeScan && badgeScanning_ &&
        timerExpired(now, badgeScanStartedMs_, BADGE_SCAN_TIMEOUT_MS)) {
      Serial.println("Badge scan timed out; returning to Welcome.");
      changeScreen(Screen::Welcome);
    }
    if ((screen_ == Screen::AdminAuth || screen_ == Screen::AdminAdd) &&
        badgeScanning_ && timerExpired(now, badgeScanStartedMs_,
                                       BADGE_SCAN_TIMEOUT_MS)) {
      badgeScanning_ = false;
      badgeStopRequest_ = true;
      requestCameraNormalPower();
      lastInteractionMs_ = now;
      draw();
    }

    if (screen_ == Screen::FaceEnrollment && !enrollmentFailed_ &&
        timerExpired(now, screenStartedMs_, FACE_ENROLLMENT_TIMEOUT_MS)) {
      enrollmentFailed_ = true;
      lastInteractionMs_ = now;
      Serial.println("Face enrollment timed out after 30 seconds.");
      drawFaceEnrollment();
    }
    if (screen_ == Screen::FaceEnrollment && !enrollmentFailed_) {
      drawFaceEnrollmentProgress(now);
    }

    if (screen_ == Screen::Test && testHolding_) {
      const uint32_t heldMs = timerExpired(now, testHoldStartedMs_, 0)
                                  ? now - testHoldStartedMs_
                                  : 0;
      drawTestProgress(heldMs);
      if (heldMs >= TEST_SAMPLE_DELAY_MS && !testEvaluated_) {
        // Take one immutable snapshot exactly when the two-second window ends.
        // Later ESP-NOW packets cannot change the result being recorded.
        // Resolve simultaneous tester outputs with the required priority:
        // Resolve the complete station truth table.
        const bool allResultsHigh = latestPass_ && latestLow_ && latestHigh_;
        finalTestingError_ = !latestPass_ &&
                             ((latestLow_ && latestHigh_) ||
                              (!latestLow_ && !latestHigh_));
        finalPass_ = !finalTestingError_ &&
                     (allResultsHigh || (latestPass_ && !latestHigh_) ||
                      (latestPass_ && latestLow_));
        finalHigh_ = !finalTestingError_ && !finalPass_ && latestHigh_;
        finalLow_ = !finalTestingError_ && !finalPass_ &&
                    !latestHigh_ && latestLow_;
        testEvaluated_ = true;
        Serial.printf("ESD final sample: LOW=%u HIGH=%u OK=%u\n", finalLow_,
                      finalHigh_, finalPass_);
        if (finalPass_) {
          // A PASS completes the workflow immediately and is the only result
          // stored when one or more failed attempts preceded it.
          appendCurrentTestRecord();
          pendingFailedResult_ = false;
          pendingSound_ = Sound::Success;
          changeScreen(Screen::Thanks);
        } else {
          pendingFailedResult_ = true;
          pendingSound_ = Sound::Failure;
          changeScreen(Screen::Failure);
        }
      }
    }

    if (screen_ == Screen::Thanks && timerExpired(now, screenStartedMs_, 5000)) {
      changeScreen(Screen::Welcome);
    }

    if ((screen_ == Screen::Test || screen_ == Screen::Failure) &&
        timerExpired(now, testWorkflowLastActivityMs_,
                     TEST_WORKFLOW_IDLE_TIMEOUT_MS)) {
      if (pendingFailedResult_) {
        appendCurrentTestRecord();
        pendingFailedResult_ = false;
        Serial.println("Final FAIL stored after 90 seconds without test activity.");
      } else {
        appendCurrentTestRecord("NOT FINISHED");
        Serial.println("NOT FINISHED stored after 90 seconds without test activity.");
      }
      changeScreen(Screen::Welcome);
    }

    if (screen_ == Screen::Report && reportDeleteConfirmation_ &&
        timerExpired(now, reportDeleteConfirmationMs_, 5000)) {
      reportDeleteConfirmation_ = false;
      drawReport();
    }

    if (screen_ == Screen::StoredUsers && userDeleteConfirmation_ &&
        timerExpired(now, userDeleteConfirmationMs_, 5000)) {
      userDeleteConfirmation_ = false;
      drawStoredUsersContent();
    }
    if (screen_ == Screen::AdminUsers && adminDeleteConfirmation_ &&
        timerExpired(now, adminDeleteConfirmationMs_, 5000)) {
      adminDeleteConfirmation_ = false;
      drawAdminUsers();
    }

    // Keep each existing screen-specific timeout in charge of its own screen.
    // Configuration pages allow more time for reading and decisions.
    const bool hasSpecificTimeout =
        screen_ == Screen::FaceScan ||
        (screen_ == Screen::BadgeScan &&
         (badgeScanning_ || badgeReaderEnabling_)) ||
        (screen_ == Screen::FaceEnrollment && !enrollmentFailed_) ||
        screen_ == Screen::FactoryResetSync ||
        screen_ == Screen::Test || screen_ == Screen::Failure ||
        screen_ == Screen::Thanks ||
        ((screen_ == Screen::AdminAuth || screen_ == Screen::AdminAdd) &&
         (badgeScanning_ || badgeReaderEnabling_));
    const uint32_t idleTimeout = isConfigScreen() ? CONFIG_IDLE_TIMEOUT_MS
                                                   : GENERAL_IDLE_TIMEOUT_MS;
    if (screen_ != Screen::Welcome && !hasSpecificTimeout &&
        timerExpired(now, lastInteractionMs_, idleTimeout)) {
      Serial.println("General idle timeout; returning to START.");
      changeScreen(Screen::Welcome);
    }
  }

  void onFaceStatus(bool faceDetected, int16_t faceId, uint16_t faceX,
                    uint16_t faceY, uint16_t faceWidth, uint16_t faceHeight,
                    uint16_t cameraWidth, uint16_t cameraHeight) {
    const uint32_t now = millis();
    trackerFaceDetected_ = faceDetected;
    trackerFaceX_ = faceX;
    trackerFaceY_ = faceY;
    trackerFaceWidth_ = faceWidth;
    trackerFaceHeight_ = faceHeight;
    trackerCameraWidth_ = cameraWidth;
    trackerCameraHeight_ = cameraHeight;
    if (faceDetected && cameraWidth > 0 && cameraHeight > 0) {
      const float measuredX =
          (faceX + faceWidth * 0.5f) * 300.0f / cameraWidth;
      const float measuredY =
          (faceY + faceHeight * 0.5f) * 235.0f / cameraHeight;
      if (!trackerPositionValid_) {
        trackerSmoothX_ = measuredX;
        trackerSmoothY_ = measuredY;
        trackerPositionValid_ = true;
      } else {
        // Low-latency exponential smoothing removes detector jitter while
        // preserving a quick response to deliberate head movement.
        trackerSmoothX_ += (measuredX - trackerSmoothX_) * 0.85f;
        trackerSmoothY_ += (measuredY - trackerSmoothY_) * 0.85f;
      }
    } else {
      trackerPositionValid_ = false;
    }
    if (screen_ == Screen::FaceScan) drawFaceTracker();
    if (screen_ == Screen::FaceEnrollment && !enrollmentFailed_) {
      const bool aligned = isTrackerAligned();
      if (aligned && !enrollmentFaceAligned_) {
        enrollmentFaceAligned_ = true;
        enrollmentFaceAlignedMs_ = now;
        lastEnrollmentProgressWidth_ = -1;
      } else if (!aligned && enrollmentFaceAligned_) {
        enrollmentFaceAligned_ = false;
        enrollmentFaceAlignedMs_ = 0;
        lastEnrollmentProgressWidth_ = -1;
      }
      drawFaceEnrollmentTracker();
      if (!aligned) drawFaceEnrollmentProgress(now);
    }
    if (screen_ == Screen::AdminAuth && faceDetected && faceId >= 0 &&
        isTrackerAligned() &&
        timerExpired(now, screenStartedMs_, 600)) {
      const int16_t userIndex = findUserByFace(faceId);
      if (userIndex >= 0 && isAdminBadge(users_[userIndex].badge)) {
        Serial.println("Admin access granted by registered face.");
        changeScreen(Screen::Settings);
        return;
      }
    }
    if (faceDetected && faceId >= 0) {
      const bool faceIsLinked = findUserByFace(faceId) >= 0;
      // Cache and accept only IDs linked to an active Stored Users record.
      // A camera can retain an orphaned template if the two devices were
      // updated or reset separately; that ID must never authorize a test.
      if (faceIsLinked &&
          (screen_ == Screen::Welcome || screen_ == Screen::FaceScan)) {
        cachedFaceId_ = faceId;
        cachedFaceMs_ = now;
      } else if (!faceIsLinked &&
                 (screen_ == Screen::Welcome || screen_ == Screen::FaceScan)) {
        cachedFaceId_ = -1;
        cachedFaceMs_ = 0;
      }
      if (screen_ == Screen::FaceScan && isTrackerAligned())
        recognizedFaceId_ = faceIsLinked ? faceId : -1;
    } else if (screen_ == Screen::Welcome && !faceDetected) {
      // Once the previous user leaves the camera view, START must not reuse
      // that person's cached identity.
      cachedFaceId_ = -1;
      cachedFaceMs_ = 0;
    }
  }

  void onBadge(const char *badge) {
    if ((screen_ == Screen::AdminAuth || screen_ == Screen::AdminAdd) &&
        badgeScanning_ && badge != nullptr && badge[0] != '\0') {
      badgeScanning_ = false;
      requestCameraNormalPower();
      if (screen_ == Screen::AdminAuth) {
        if (isAdminBadge(badge)) {
          Serial.println("Admin access granted by badge.");
          changeScreen(Screen::Settings);
        } else {
          adminMessage_ = "Badge is not an admin. Try again.";
          drawAdminAuth();
        }
      } else {
        if (addAdminBadge(badge)) {
          changeScreen(Screen::AdminUsers);
        } else {
          drawAdminAdd();
        }
      }
      return;
    }
    if (screen_ != Screen::BadgeScan || !badgeScanning_ || badge == nullptr ||
        badge[0] == '\0') {
      return;
    }

    currentBadge_ = badge;
    const int16_t userIndex = findUserByBadge(currentBadge_.c_str());
    if (userIndex >= 0) {
      currentUser_ = userFullName(users_[userIndex]);
      changeScreen(Screen::Test);
    } else {
      if (userCount() >= MAX_USERS) {
        registrationLimit_ = RegistrationLimit::Users;
        changeScreen(Screen::RegistrationLimit);
        return;
      }
      firstName_ = "";
      lastName_ = "";
      activeField_ = 0;
      changeScreen(Screen::Registration);
    }
  }

  void onEnrollmentStatus(int16_t faceId, uint8_t enrollmentState) {
    if (screen_ != Screen::FaceEnrollment) return;
    // Ignore any enrollment state left in a heartbeat from the previous user
    // while the new ESP-NOW command is reaching the camera.
    if (!timerExpired(millis(), screenStartedMs_, 800)) return;
    if (enrollmentState == 2 && faceId >= 0) {
      if (!saveCurrentUser(faceId)) {
        // Do not leave an orphan camera template when HMI flash could not save
        // the matching user record.
        deleteFaceRequestId_ = faceId;
        enrollmentFailed_ = true;
        drawFaceEnrollment();
        return;
      }
      currentUser_ = firstName_ + " " + lastName_;
      pendingSound_ = Sound::Success;
      changeScreen(Screen::Test);
    } else if (enrollmentState == 3) {
      enrollmentFailed_ = true;
      drawFaceEnrollment();
    }
  }

  void onDeleteAllFacesAcknowledged() {
    if (screen_ != Screen::FactoryResetSync || !cameraResetPending_) return;
    cameraResetPending_ = false;
    cameraResetSucceeded_ = true;
    cameraResetStatusMs_ = millis();
    Serial.println("Factory reset camera synchronization confirmed.");
    drawFactoryResetSync();
  }

  void onDeleteFaceAcknowledged(int16_t faceId) {
    if (pendingUserDeleteIndex_ < 0 || faceId != pendingUserDeleteFaceId_) return;
    const uint8_t index = static_cast<uint8_t>(pendingUserDeleteIndex_);
    pendingUserDeleteIndex_ = -1;
    pendingUserDeleteFaceId_ = -1;
    finalizeStoredUserDeletion(index);
    Serial.printf("Camera confirmed deletion of face ID %d.\n", faceId);
  }

  void onTestStatus(bool testStarted, bool low, bool high, bool pass,
                    uint32_t now) {
    const bool diagnosticChanged = latestLow_ != low || latestHigh_ != high ||
                                   latestPass_ != pass ||
                                   latestButtonPressed_ != testStarted;
    latestLow_ = low;
    latestHigh_ = high;
    latestPass_ = pass;
    latestButtonPressed_ = testStarted;
    if (testStarted || pass) lastInteractionMs_ = now;
    if ((screen_ == Screen::Test || screen_ == Screen::Failure) &&
        (testStarted || pass)) {
      testWorkflowLastActivityMs_ = now;
    }
    if (screen_ == Screen::Diagnostic) {
      if (diagnosticChanged) drawDiagnosticSignals();
      return;
    }
    if (screen_ != Screen::Test) return;

    // The tester releases BP when it asserts OK. Treat either signal as an
    // active test so the progress bar continues through a successful result.
    const bool testActive = testStarted || pass;
    if (testActive && !testHolding_) {
      testHolding_ = true;
      testEvaluated_ = false;
      testHoldStartedMs_ = now;
      lastTestProgressWidth_ = -1;
      drawTestProgress(0);
      Serial.println("ESD 1.5-second evaluation window started.");
    } else if (!testActive && testHolding_ && !testEvaluated_) {
      testHolding_ = false;
      testHoldStartedMs_ = 0;
      lastTestProgressWidth_ = -1;
      drawTestProgressBar(false, 0);
      Serial.println("ESD evaluation cancelled: button released early.");
    }
  }

  void onDateTime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour,
                  uint8_t minute, uint8_t second) {
    if (year < 2000 || year > 2099 || month < 1 || month > 12 ||
        day < 1 || day > 31 || hour > 23 || minute > 59 || second > 59) return;
    // The WROOM reports seconds continuously. Redrawing the clock for every
    // packet clears the same area repeatedly and looks like a visible flicker.
    // The START screen shows minutes, so repaint only when visible data changes.
    const bool visibleTimeChanged =
        !rtcValid_ || rtcYear_ != year || rtcMonth_ != month ||
        rtcDay_ != day || rtcHour_ != hour || rtcMinute_ != minute;
    rtcYear_ = year;
    rtcMonth_ = month;
    rtcDay_ = day;
    rtcHour_ = hour;
    rtcMinute_ = minute;
    rtcSecond_ = second;
    rtcValid_ = true;
    if (screen_ == Screen::Welcome && visibleTimeChanged) drawWelcomeDateTime();
    if (screen_ != Screen::DateTime) {
      editYear_ = year;
      editMonth_ = month;
      editDay_ = day;
      editHour_ = hour;
      editMinute_ = minute;
    }
  }

  void handleTouch(uint16_t x, uint16_t y) {
    if (!screenAwake_) {
      screenAwake_ = true;
      lastInteractionMs_ = millis();
      display_.setBrightness(220);
      Serial.println("Screen backlight restored by touch.");
      return;
    }
    if (static_cast<int32_t>(millis() - touchesEnabledAfterMs_) < 0) return;
    lastInteractionMs_ = millis();
    if (screen_ == Screen::Test || screen_ == Screen::Failure) {
      testWorkflowLastActivityMs_ = lastInteractionMs_;
    }

    switch (screen_) {
      case Screen::Welcome:
        if (inside(x, y, 25, 25, 64, 64)) {
          changeScreen(adminCount() == 0 ? Screen::Settings : Screen::AdminAuth);
        } else if (inside(x, y, 285, 280, 230, 55)) {
          if (cachedFaceId_ >= 0 &&
              !timerExpired(millis(), cachedFaceMs_, FACE_CACHE_MAX_AGE_MS)) {
            recognizedFaceId_ = cachedFaceId_;
            Serial.printf("Using warm camera recognition: face ID %d.\n",
                          recognizedFaceId_);
            completeFacialIdentification();
          } else {
            changeScreen(Screen::FaceScan);
          }
        }
        break;

      case Screen::Settings:
        if (inside(x, y, 70, 125, 200, 85)) {
          beginReportFilterWizard();
          changeScreen(Screen::ReportStartDate);
        } else if (inside(x, y, 300, 125, 200, 85)) {
          changeScreen(Screen::Diagnostic);
        } else if (inside(x, y, 530, 125, 200, 85)) {
          userDeleteConfirmation_ = false;
          storedUserPage_ = 0;
          changeScreen(Screen::StoredUsers);
        } else if (inside(x, y, 70, 235, 200, 85)) {
          changeScreen(Screen::DateTime);
        } else if (inside(x, y, 300, 235, 200, 85)) {
          changeScreen(Screen::AdminUsers);
        } else if (inside(x, y, 530, 235, 200, 85)) {
          changeScreen(Screen::SystemConfig);
        } else if (inside(x, y, 300, 375, 200, 55)) {
          changeScreen(Screen::Welcome);
        }
        break;

      case Screen::SystemConfig:
        if (inside(x, y, 470, 77, 70, 38)) {
          volumePercent_ = volumePercent_ >= 5 ? volumePercent_ - 5 : 0;
          persistSystemSettings();
          drawSystemControlValue(0);
        } else if (inside(x, y, 610, 77, 70, 38)) {
          volumePercent_ = min<uint8_t>(100, volumePercent_ + 5);
          persistSystemSettings();
          drawSystemControlValue(0);
        } else if (inside(x, y, 470, 123, 70, 38)) {
          volumeGainPercent_ = max<uint8_t>(50, volumeGainPercent_ - 5);
          persistSystemSettings();
          drawSystemControlValue(1);
        } else if (inside(x, y, 610, 123, 70, 38)) {
          volumeGainPercent_ = min<uint8_t>(150, volumeGainPercent_ + 5);
          persistSystemSettings();
          drawSystemControlValue(1);
        } else if (inside(x, y, 470, 169, 70, 38)) {
          passFailVolumePercent_ = passFailVolumePercent_ >= 5
                                       ? passFailVolumePercent_ - 5
                                       : 0;
          persistSystemSettings();
          drawSystemControlValue(2);
        } else if (inside(x, y, 610, 169, 70, 38)) {
          passFailVolumePercent_ = min<uint8_t>(100, passFailVolumePercent_ + 5);
          persistSystemSettings();
          drawSystemControlValue(2);
        } else if (inside(x, y, 470, 215, 70, 38)) {
          cycleScreenOffSetting(false);
        } else if (inside(x, y, 610, 215, 70, 38)) {
          cycleScreenOffSetting(true);
        } else if (inside(x, y, 470, 261, 70, 38)) {
          adjustEnvironmentOffset(true, -1);
        } else if (inside(x, y, 610, 261, 70, 38)) {
          adjustEnvironmentOffset(true, 1);
        } else if (inside(x, y, 470, 307, 70, 38)) {
          adjustEnvironmentOffset(false, -1);
        } else if (inside(x, y, 610, 307, 70, 38)) {
          adjustEnvironmentOffset(false, 1);
        } else if (inside(x, y, 25, 375, 170, 55)) {
          factoryResetConfirmation_ = false;
          changeScreen(Screen::Settings);
        } else if (inside(x, y, 220, 375, 250, 55)) {
          sensorDisplayEnabled_ = !sensorDisplayEnabled_;
          persistSystemSettings();
          drawSensorDisplayButton();
          drawFooter();
        } else if (inside(x, y, 500, 365, 275, 65)) {
          if (factoryResetConfirmation_) performFactoryReset();
          else {
            factoryResetConfirmation_ = true;
            drawSystemConfig();
          }
        }
        break;

      case Screen::FactoryResetSync:
        if (cameraResetFailed_ && inside(x, y, 180, 350, 200, 65)) {
          cameraResetPending_ = true;
          cameraResetFailed_ = false;
          cameraResetSucceeded_ = false;
          cameraResetStatusMs_ = millis();
          deleteFacesRequest_ = true;
          drawFactoryResetSync();
        } else if (cameraResetFailed_ && inside(x, y, 420, 350, 200, 65)) {
          changeScreen(Screen::Welcome);
        }
        break;

      case Screen::AdminAuth:
        if (inside(x, y, 280, 225, 240, 90) && !badgeScanning_ &&
            !badgeReaderEnabling_) {
          startAdminBadgeScan();
        } else if (inside(x, y, 25, 375, 170, 55)) {
          changeScreen(Screen::Welcome);
        }
        break;

      case Screen::AdminUsers:
        handleAdminUsersTouch(x, y);
        break;

      case Screen::AdminAdd:
        if (inside(x, y, 280, 185, 240, 105) && !badgeScanning_ &&
            !badgeReaderEnabling_) {
          startAdminBadgeScan();
        } else if (inside(x, y, 25, 375, 170, 55)) {
          changeScreen(Screen::AdminUsers);
        }
        break;

      case Screen::FaceScan:
        if (inside(x, y, 25, 375, 225, 55)) {
          badgeRegistrationRequested_ = true;
          changeScreen(Screen::BadgeScan);
        } else if (inside(x, y, 600, 375, 175, 55)) {
          badgeRegistrationRequested_ = false;
          changeScreen(Screen::BadgeScan);
        }
        break;

      case Screen::BadgeScan:
        if (inside(x, y, 280, 185, 240, 105) && !badgeScanning_ &&
            !badgeReaderEnabling_) {
          beginBadgeReaderEnable();
        }
        break;

      case Screen::Registration:
        handleRegistrationTouch(x, y);
        break;

      case Screen::FaceConsent:
        if (inside(x, y, 150, 245, 220, 90)) {
          if (faceCount() >= MAX_FACE_IDS) {
            registrationLimit_ = RegistrationLimit::Faces;
            changeScreen(Screen::RegistrationLimit);
          } else {
            enrollmentFailed_ = false;
            enrollmentRequest_ = true;
            changeScreen(Screen::FaceEnrollment);
          }
        } else if (inside(x, y, 430, 245, 220, 90)) {
          if (saveCurrentUser(-1)) {
            currentUser_ = firstName_ + " " + lastName_;
            changeScreen(Screen::Test);
          }
        }
        break;

      case Screen::RegistrationLimit:
        if (registrationLimit_ == RegistrationLimit::Faces &&
            inside(x, y, 275, 330, 250, 65)) {
          if (saveCurrentUser(-1)) {
            currentUser_ = firstName_ + " " + lastName_;
            changeScreen(Screen::Test);
          }
        } else if (registrationLimit_ == RegistrationLimit::Users &&
                   inside(x, y, 275, 330, 250, 65)) {
          changeScreen(Screen::FaceScan);
        }
        break;

      case Screen::FaceEnrollment:
        if (enrollmentFailed_ && inside(x, y, 150, 360, 220, 60)) {
          enrollmentFailed_ = false;
          enrollmentRequest_ = true;
          screenStartedMs_ = millis();
          enrollmentFaceAligned_ = false;
          enrollmentFaceAlignedMs_ = 0;
          lastEnrollmentProgressWidth_ = -1;
          drawFaceEnrollment();
        } else if (enrollmentFailed_ && inside(x, y, 430, 360, 220, 60)) {
          if (saveCurrentUser(-1)) {
            currentUser_ = firstName_ + " " + lastName_;
            changeScreen(Screen::Test);
          }
        }
        break;

      case Screen::Test:
        break;

      case Screen::Failure:
        if (inside(x, y, 265, 375, 270, 60)) changeScreen(Screen::Test);
        break;

      case Screen::Thanks:
        if (inside(x, y, 275, 365, 250, 55)) changeScreen(Screen::Welcome);
        break;

      case Screen::ReportStartDate:
      case Screen::ReportEndDate: {
        const bool start = screen_ == Screen::ReportStartDate;
        if (inside(x, y, 25, 375, 170, 55)) changeScreen(start ? Screen::Settings : Screen::ReportStartDate);
        else if (inside(x, y, 605, 375, 170, 55)) changeScreen(start ? Screen::ReportEndDate : Screen::ReportTimeRange);
        else {
          const int16_t centers[] = {200, 400, 600};
          for (uint8_t field = 0; field < 3; ++field) {
            if (inside(x, y, centers[field] - 55, 145, 110, 55)) adjustReportDate(start, field, 1);
            else if (inside(x, y, centers[field] - 55, 285, 110, 55)) adjustReportDate(start, field, -1);
          }
        }
        break;
      }

      case Screen::ReportTimeRange: {
        if (inside(x, y, 25, 375, 170, 55)) changeScreen(Screen::ReportEndDate);
        else if (inside(x, y, 605, 375, 170, 55)) changeScreen(Screen::ReportResult);
        else {
          uint8_t *values[] = {&reportStartHour_, &reportStartMinute_, &reportEndHour_, &reportEndMinute_};
          const uint8_t limits[] = {24, 60, 24, 60};
          const int16_t centers[] = {125, 305, 495, 675};
          for (uint8_t field = 0; field < 4; ++field) {
            if (inside(x, y, centers[field] - 50, 145, 100, 55)) *values[field] = (*values[field] + 1) % limits[field];
            else if (inside(x, y, centers[field] - 50, 285, 100, 55)) *values[field] = *values[field] == 0 ? limits[field] - 1 : *values[field] - 1;
          }
          drawReportTimeValues();
        }
        break;
      }

      case Screen::ReportResult:
        if (inside(x, y, 25, 375, 170, 55)) changeScreen(Screen::ReportTimeRange);
        else {
          const int16_t xs[] = {25, 180, 335, 490, 645};
          for (uint8_t result = 0; result < 5; ++result) {
            if (inside(x, y, xs[result], 185, 130, 80)) {
              reportResultFilter_ = result;
              reportRangeActive_ = true;
              reportOffset_ = 0;
              refreshReportCount();
              changeScreen(Screen::Report);
            }
          }
        }
        break;

      case Screen::Report:
        if (inside(x, y, 35, 390, 170, 45)) {
          reportDeleteConfirmation_ = false;
          changeScreen(Screen::Settings);
        } else if (inside(x, y, 220, 390, 110, 45)) {
          handleReportScroll(-REPORT_ROWS);
        } else if (inside(x, y, 350, 390, 110, 45)) {
          handleReportScroll(REPORT_ROWS);
        } else if (inside(x, y, 590, 390, 180, 45) &&
                   reportRecordCount_ > 0) {
          if (reportDeleteConfirmation_) {
            deleteAllReportRecords();
          } else {
            reportDeleteConfirmation_ = true;
            reportDeleteConfirmationMs_ = millis();
            drawReport();
          }
        }
        break;

      case Screen::StoredUsers:
        if (inside(x, y, 20, 390, 140, 45)) {
          userDeleteConfirmation_ = false;
          changeScreen(Screen::Settings);
        } else if (inside(x, y, 180, 390, 120, 45) && storedUserPage_ > 0) {
          userDeleteConfirmation_ = false;
          storedUserSelected_ = NO_USER_SELECTION;
          --storedUserPage_;
          drawStoredUsersContent();
        } else if (inside(x, y, 320, 390, 120, 45) &&
                   (storedUserPage_ + 1) * STORED_USER_ROWS < userCount()) {
          userDeleteConfirmation_ = false;
          storedUserSelected_ = NO_USER_SELECTION;
          ++storedUserPage_;
          drawStoredUsersContent();
        } else if (inside(x, y, 470, 390, 300, 45) &&
                   storedUserSelected_ != NO_USER_SELECTION) {
          if (userDeleteConfirmation_) {
            deleteSelectedUser();
          } else {
            userDeleteConfirmation_ = true;
            userDeleteConfirmationMs_ = millis();
            drawStoredUsersContent();
          }
        } else if (inside(x, y, 20, 128, 760, 238)) {
          const uint8_t row = (y - 128) / 34;
          const uint8_t selected = storedUserPage_ * STORED_USER_ROWS + row;
          if (selected < userCount()) {
            storedUserSelected_ = selected;
            userDeleteConfirmation_ = false;
            drawStoredUsersContent();
          }
        }
        break;

      case Screen::DateTime: {
        if (inside(x, y, 25, 370, 170, 55)) {
          changeScreen(Screen::Settings);
          break;
        }
        if (inside(x, y, 605, 370, 170, 55)) {
          dateTimeRequest_ = true;
          changeScreen(Screen::Settings);
          break;
        }
        const int16_t centers[] = {100, 250, 400, 550, 700};
        for (uint8_t field = 0; field < 5; ++field) {
          if (inside(x, y, centers[field] - 45, 135, 90, 50)) {
            adjustDateTime(field, 1);
            break;
          }
          if (inside(x, y, centers[field] - 45, 265, 90, 50)) {
            adjustDateTime(field, -1);
            break;
          }
        }
        break;
      }

      case Screen::Diagnostic:
        if (inside(x, y, 300, 375, 200, 55)) {
          changeScreen(Screen::Settings);
        }
        break;
      default:
        break;
    }
  }

  void handleReportScroll(int16_t rows) {
    if (screen_ != Screen::Report || rows == 0 ||
        reportRecordCount_ <= REPORT_ROWS) return;
    const uint16_t maximumOffset = reportRecordCount_ - REPORT_ROWS;
    const uint16_t previousOffset = reportOffset_;
    if (rows > 0) {
      reportOffset_ = min<uint16_t>(reportOffset_ + rows, maximumOffset);
    } else {
      const uint16_t rowsBack = static_cast<uint16_t>(-rows);
      reportOffset_ = rowsBack > reportOffset_ ? 0 : reportOffset_ - rowsBack;
    }
    if (reportOffset_ != previousOffset) {
      reportDeleteConfirmation_ = false;
      drawReportTable();
      button(220, 390, 110, 45, "PREV", reportOffset_ > 0 ? BLUE : CARD, 1);
      button(350, 390, 110, 45, "NEXT",
             reportOffset_ + REPORT_ROWS < reportRecordCount_ ? BLUE : CARD, 1);
      if (reportRecordCount_ > 0) {
        button(590, 390, 180, 45, "DELETE ALL", CARD, 1);
      }
    }
  }

  bool consumeBadgeRequest() {
    const bool result = badgeRequest_;
    badgeRequest_ = false;
    return result;
  }

  bool consumeBadgePrepareRequest() {
    const bool result = badgePrepareRequest_;
    badgePrepareRequest_ = false;
    return result;
  }

  bool consumeBadgeStopRequest() {
    const bool result = badgeStopRequest_;
    badgeStopRequest_ = false;
    return result;
  }

  bool consumeCameraLowPowerRequest() {
    const bool result = cameraLowPowerRequest_;
    cameraLowPowerRequest_ = false;
    return result;
  }

  bool consumeCameraNormalPowerRequest() {
    const bool result = cameraNormalPowerRequest_;
    cameraNormalPowerRequest_ = false;
    return result;
  }

  bool consumeEnrollmentRequest() {
    const bool result = enrollmentRequest_;
    enrollmentRequest_ = false;
    return result;
  }

  bool consumeDateTimeRequest(uint16_t &year, uint8_t &month, uint8_t &day,
                              uint8_t &hour, uint8_t &minute) {
    if (!dateTimeRequest_) return false;
    dateTimeRequest_ = false;
    year = editYear_;
    month = editMonth_;
    day = editDay_;
    hour = editHour_;
    minute = editMinute_;
    return true;
  }

  bool consumeDeleteFacesRequest() {
    const bool result = deleteFacesRequest_;
    deleteFacesRequest_ = false;
    return result;
  }

  bool consumeDeleteFaceRequest(int16_t &faceId) {
    if (deleteFaceRequestId_ < 0) return false;
    faceId = deleteFaceRequestId_;
    deleteFaceRequestId_ = -1;
    return true;
  }

  Sound consumeSound() {
    const Sound result = pendingSound_;
    pendingSound_ = Sound::None;
    return result;
  }

  uint8_t volumePercent() const { return volumePercent_; }
  uint8_t volumeGainPercent() const { return volumeGainPercent_; }
  uint8_t passFailVolumePercent() const { return passFailVolumePercent_; }
  float temperatureOffsetC() const { return temperatureOffsetTenths_ / 10.0f; }
  float humidityOffsetRh() const { return humidityOffsetTenths_ / 10.0f; }
  bool screenAwake() const { return screenAwake_; }

  Screen screen() const { return screen_; }
  bool badgeSessionRequested() const {
    return badgeScanning_ &&
           (screen_ == Screen::BadgeScan || screen_ == Screen::AdminAuth ||
            screen_ == Screen::AdminAdd);
  }

 private:
  static constexpr uint8_t MAX_USERS = 50;
  static constexpr uint8_t MAX_FACE_IDS = 50;
  static constexpr uint8_t MAX_ADMINS = 20;
  static constexpr uint8_t PREVIOUS_MAX_USERS = 100;
  static constexpr uint8_t LEGACY_MAX_USERS = 7;
  static constexpr uint8_t STORED_USER_ROWS = 7;
  static constexpr uint8_t REPORT_ROWS = 6;
  static constexpr uint8_t NO_ADMIN_SELECTION = 0xFF;
  static constexpr uint8_t NO_USER_SELECTION = 0xFF;
  static constexpr char REPORT_PATH[] = "/reports/esd_report.csv";
  struct UserRecord {
    uint8_t used;
    int16_t faceId;
    char badge[48];
    char firstName[21];
    char lastName[21];
  };
  struct AdminRecord {
    char badge[48];
  };
  enum class RegistrationLimit : uint8_t { None, Faces, Users };

  static constexpr uint16_t BACKGROUND = 0x0841;
  static constexpr uint16_t CARD = 0x10A2;
  static constexpr uint16_t BLUE = 0x057F;
  static constexpr uint16_t GREEN = 0x2E66;
  static constexpr uint16_t RED = 0xC986;
  static constexpr uint16_t MUTED = 0xBDF7;

  Elecrow7InchHMI &display_;
  LGFX_Sprite trackerSprite_;
  LGFX_Sprite testProgressSprite_;
  LGFX_Sprite reportTableSprite_;
  LGFX_Sprite usersTableSprite_;
  // ----- Current state and data owned by the workflow ------------------------
  Screen screen_ = Screen::Welcome;
  uint32_t screenStartedMs_ = 0;
  uint32_t lastInteractionMs_ = 0;
  uint32_t touchesEnabledAfterMs_ = 0;
  bool screenAwake_ = true;
  uint8_t screenOffMinutes_ = 30;
  int16_t temperatureOffsetTenths_ = -47;
  int16_t humidityOffsetTenths_ = 0;
  bool badgeRegistrationRequested_ = false;
  float temperatureC_ = NAN;
  float humidity_ = NAN;
  String currentBadge_;
  String currentUser_;
  String firstName_;
  String lastName_;
  RegistrationLimit registrationLimit_ = RegistrationLimit::None;
  UserRecord users_[MAX_USERS]{};
  AdminRecord admins_[MAX_ADMINS]{};
  String adminMessage_;
  bool adminDeleteConfirmation_ = false;
  uint8_t adminSelected_ = NO_ADMIN_SELECTION;
  uint8_t adminPage_ = 0;
  uint32_t adminDeleteConfirmationMs_ = 0;
  uint32_t badgeScanStartedMs_ = 0;
  int16_t recognizedFaceId_ = -1;
  int16_t cachedFaceId_ = -1;
  uint32_t cachedFaceMs_ = 0;
  bool trackerFaceDetected_ = false;
  uint16_t trackerFaceX_ = 0;
  uint16_t trackerFaceY_ = 0;
  uint16_t trackerFaceWidth_ = 0;
  uint16_t trackerFaceHeight_ = 0;
  uint16_t trackerCameraWidth_ = 0;
  uint16_t trackerCameraHeight_ = 0;
  float trackerSmoothX_ = 150.0f;
  float trackerSmoothY_ = 117.0f;
  bool trackerPositionValid_ = false;
  bool trackerSpriteReady_ = false;
  bool testProgressSpriteReady_ = false;
  bool reportTableSpriteReady_ = false;
  bool usersTableSpriteReady_ = false;
  bool cameraWarningPlayed_ = false;
  uint8_t activeField_ = 0;
  bool registrationCaretVisible_ = true;
  uint32_t registrationCaretToggleMs_ = 0;
  bool badgeRequest_ = false;
  bool badgePrepareRequest_ = false;
  bool badgeScanning_ = false;
  bool badgeReaderEnabling_ = false;
  bool badgeHostPrepared_ = false;
  uint32_t badgeReaderEnableStartedMs_ = 0;
  bool badgeStopRequest_ = false;
  bool cameraLowPowerRequest_ = false;
  bool cameraNormalPowerRequest_ = false;
  bool cameraLowPowerActive_ = false;
  bool enrollmentRequest_ = false;
  bool enrollmentFailed_ = false;
  bool enrollmentFaceAligned_ = false;
  uint32_t enrollmentFaceAlignedMs_ = 0;
  int16_t lastEnrollmentProgressWidth_ = -1;
  bool deleteFacesRequest_ = false;
  bool cameraResetPending_ = false;
  bool cameraResetSucceeded_ = false;
  bool cameraResetFailed_ = false;
  uint32_t cameraResetStatusMs_ = 0;
  bool dateTimeRequest_ = false;
  bool rtcValid_ = false;
  uint16_t rtcYear_ = 2026, editYear_ = 2026;
  uint8_t rtcMonth_ = 1, rtcDay_ = 1, rtcHour_ = 0, rtcMinute_ = 0,
          rtcSecond_ = 0;
  uint8_t editMonth_ = 1, editDay_ = 1, editHour_ = 0, editMinute_ = 0;
  Sound pendingSound_ = Sound::None;
  bool testHolding_ = false;
  bool testEvaluated_ = false;
  uint32_t testHoldStartedMs_ = 0;
  uint32_t testWorkflowLastActivityMs_ = 0;
  bool pendingFailedResult_ = false;
  int16_t lastTestProgressWidth_ = -1;
  bool latestLow_ = false;
  bool latestHigh_ = false;
  bool latestPass_ = false;
  bool latestButtonPressed_ = false;
  bool finalLow_ = false;
  bool finalHigh_ = false;
  bool finalPass_ = false;
  bool finalTestingError_ = false;
  bool sdCardReady_ = false;
  uint16_t reportRecordCount_ = 0;
  uint16_t reportOffset_ = 0;
  bool reportDeleteConfirmation_ = false;
  uint32_t reportDeleteConfirmationMs_ = 0;
  bool reportDateToday_ = false;
  bool reportHourCurrent_ = false;
  uint8_t reportResultFilter_ = 0;
  bool reportRangeActive_ = false;
  uint16_t reportStartYear_ = 2026, reportEndYear_ = 2026;
  uint8_t reportStartMonth_ = 1, reportStartDay_ = 1;
  uint8_t reportEndMonth_ = 1, reportEndDay_ = 1;
  uint8_t reportStartHour_ = 0, reportStartMinute_ = 0;
  uint8_t reportEndHour_ = 23, reportEndMinute_ = 59;
  uint8_t volumePercent_ = 100;
  uint8_t volumeGainPercent_ = 100;
  uint8_t passFailVolumePercent_ = 70;
  bool sensorDisplayEnabled_ = true;
  bool factoryResetConfirmation_ = false;
  bool userDeleteConfirmation_ = false;
  uint32_t userDeleteConfirmationMs_ = 0;
  uint8_t storedUserPage_ = 0;
  uint8_t storedUserSelected_ = NO_USER_SELECTION;
  int16_t deleteFaceRequestId_ = -1;
  int16_t pendingUserDeleteIndex_ = -1;
  int16_t pendingUserDeleteFaceId_ = -1;

  // ----- Common value, date, and timer helpers ------------------------------

  bool inside(uint16_t x, uint16_t y, int16_t left, int16_t top,
              int16_t width, int16_t height) const {
    return x >= left && x < left + width && y >= top && y < top + height;
  }

  bool isConfigScreen() const {
    return screen_ == Screen::Settings || screen_ == Screen::AdminAuth ||
           screen_ == Screen::AdminUsers || screen_ == Screen::AdminAdd ||
           screen_ == Screen::SystemConfig || screen_ == Screen::Report ||
           screen_ == Screen::ReportStartDate ||
           screen_ == Screen::ReportEndDate ||
           screen_ == Screen::ReportTimeRange ||
           screen_ == Screen::ReportResult ||
           screen_ == Screen::StoredUsers || screen_ == Screen::DateTime ||
           screen_ == Screen::Diagnostic;
  }

  uint8_t daysInMonth(uint16_t year, uint8_t month) const {
    static const uint8_t days[] = {31, 28, 31, 30, 31, 30,
                                   31, 31, 30, 31, 30, 31};
    if (month == 2 && (year % 4 == 0) &&
        ((year % 100 != 0) || (year % 400 == 0))) return 29;
    return days[month - 1];
  }

  void adjustDateTime(uint8_t field, int8_t direction) {
    const uint8_t previousDay = editDay_;
    if (field == 0) editYear_ = constrain(editYear_ + direction, 2000, 2099);
    if (field == 1) editMonth_ = direction > 0 ? (editMonth_ % 12) + 1
                                               : (editMonth_ == 1 ? 12 : editMonth_ - 1);
    if (field == 2) {
      const uint8_t maximum = daysInMonth(editYear_, editMonth_);
      editDay_ = direction > 0 ? (editDay_ % maximum) + 1
                               : (editDay_ == 1 ? maximum : editDay_ - 1);
    }
    if (field == 3) editHour_ = direction > 0 ? (editHour_ + 1) % 24
                                              : (editHour_ == 0 ? 23 : editHour_ - 1);
    if (field == 4) editMinute_ = direction > 0 ? (editMinute_ + 1) % 60
                                                : (editMinute_ == 0 ? 59 : editMinute_ - 1);
    editDay_ = min<uint8_t>(editDay_, daysInMonth(editYear_, editMonth_));
    drawDateTimeValue(field);
    if (field != 2 && editDay_ != previousDay) drawDateTimeValue(2);
  }

  void beginReportFilterWizard() {
    reportStartYear_ = reportEndYear_ = rtcValid_ ? rtcYear_ : 2026;
    reportStartMonth_ = reportEndMonth_ = rtcValid_ ? rtcMonth_ : 1;
    reportStartDay_ = 1;
    reportEndDay_ = daysInMonth(reportEndYear_, reportEndMonth_);
    reportStartHour_ = reportStartMinute_ = 0;
    reportEndHour_ = 23;
    reportEndMinute_ = 59;
    reportResultFilter_ = 0;
    reportRangeActive_ = false;
  }

  void adjustReportDate(bool start, uint8_t field, int8_t direction) {
    uint16_t &year = start ? reportStartYear_ : reportEndYear_;
    uint8_t &month = start ? reportStartMonth_ : reportEndMonth_;
    uint8_t &day = start ? reportStartDay_ : reportEndDay_;
    if (field == 0) year = constrain(year + direction, 2000, 2099);
    if (field == 1) month = direction > 0 ? (month % 12) + 1 : (month == 1 ? 12 : month - 1);
    if (field == 2) {
      const uint8_t maximum = daysInMonth(year, month);
      day = direction > 0 ? (day % maximum) + 1 : (day == 1 ? maximum : day - 1);
    }
    day = min<uint8_t>(day, daysInMonth(year, month));
    drawReportDateValues(start);
  }

  bool timerExpired(uint32_t now, uint32_t started,
                    uint32_t duration) const {
    return static_cast<int32_t>(now - started) >=
           static_cast<int32_t>(duration);
  }

  void completeFacialIdentification() {
    const int16_t userIndex = findUserByFace(recognizedFaceId_);
    if (userIndex < 0) {
      // Never authorize a camera template without a matching HMI user.
      // Keep scanning normally; do not expose an unsolicited error message.
      Serial.printf("Rejected unlinked camera face ID %d.\n",
                    recognizedFaceId_);
      recognizedFaceId_ = -1;
      cachedFaceId_ = -1;
      cachedFaceMs_ = 0;
      if (screen_ == Screen::FaceScan) drawFaceTracker();
      return;
    }
    currentUser_ = userFullName(users_[userIndex]);
    currentBadge_ = users_[userIndex].badge;
    Serial.printf("Facial identification accepted: face ID %d.\n",
                  recognizedFaceId_);
    changeScreen(Screen::Test);
  }

  // ----- Persistent settings and administrator access -----------------------

  void initializeRegistry() {
    Preferences preferences;
    if (!preferences.begin("esd-users", false)) {
      Serial.println("ERROR: Could not open Stored Users flash namespace.");
      return;
    }
    const size_t storedBytes = preferences.getBytesLength("records");
    if (storedBytes == sizeof(users_)) {
      const size_t read = preferences.getBytes("records", users_, sizeof(users_));
      if (read != sizeof(users_)) {
        memset(users_, 0, sizeof(users_));
        Serial.println("ERROR: Stored Users flash read was incomplete.");
      }
    } else if (preferences.getBool("split-v1", false) &&
               preferences.getBytesLength("records-a") == sizeof(users_)) {
      // The former 100-user format used two 50-record blocks. Keep its first
      // block when migrating to the unified 50-user system limit.
      const size_t read =
          preferences.getBytes("records-a", users_, sizeof(users_));
      if (read == sizeof(users_)) {
        preferences.remove("records");
        const size_t written =
            preferences.putBytes("records", users_, sizeof(users_));
        if (written == sizeof(users_)) {
          preferences.remove("records-a");
          preferences.remove("records-b");
          preferences.remove("split-v1");
          Serial.println("Migrated split 100-user registry to 50-user capacity.");
        } else {
          Serial.println("ERROR: Could not migrate split Stored Users registry.");
        }
      }
    } else if (storedBytes == sizeof(UserRecord) * PREVIOUS_MAX_USERS) {
      UserRecord *previousUsers = static_cast<UserRecord *>(
          malloc(sizeof(UserRecord) * PREVIOUS_MAX_USERS));
      if (previousUsers != nullptr &&
          preferences.getBytes("records", previousUsers,
                               sizeof(UserRecord) * PREVIOUS_MAX_USERS) ==
              sizeof(UserRecord) * PREVIOUS_MAX_USERS) {
        memcpy(users_, previousUsers, sizeof(users_));
        preferences.remove("records");
        const size_t written =
            preferences.putBytes("records", users_, sizeof(users_));
        Serial.println(written == sizeof(users_)
                           ? "Migrated 100-user registry to 50-user capacity."
                           : "ERROR: Could not save the 50-user registry migration.");
      } else {
        Serial.println("ERROR: Could not read the previous 100-user registry.");
      }
      free(previousUsers);
    } else if (storedBytes == sizeof(UserRecord) * LEGACY_MAX_USERS) {
      UserRecord legacyUsers[LEGACY_MAX_USERS]{};
      preferences.getBytes("records", legacyUsers, sizeof(legacyUsers));
      memcpy(users_, legacyUsers, sizeof(legacyUsers));
      preferences.remove("records");
      const size_t written =
          preferences.putBytes("records", users_, sizeof(users_));
      Serial.println(written == sizeof(users_)
                         ? "Migrated the 7-user HMI registry to 50-user capacity."
                         : "ERROR: Could not save the legacy registry migration.");
    } else if (storedBytes == 0) {
      memset(users_, 0, sizeof(users_));
      const size_t written =
          preferences.putBytes("records", users_, sizeof(users_));
      Serial.println(written == sizeof(users_)
                         ? "Initialized an empty 50-user HMI registry."
                         : "ERROR: Could not initialize Stored Users flash.");
    } else {
      // Preserve an unknown registry instead of silently erasing user data.
      Serial.printf("WARNING: Unsupported Stored Users registry size: %u bytes.\n",
                    static_cast<unsigned>(storedBytes));
    }
    preferences.putBool("clean-v5", true);
    Serial.printf("Stored Users loaded: %u of %u.\n", userCount(), MAX_USERS);
    preferences.end();
  }

  void clearStoredUsersNamespace() {
    Preferences preferences;
    preferences.begin("esd-users", false);
    preferences.clear();
    const size_t written =
        preferences.putBytes("records", users_, sizeof(users_));
    preferences.putBool("clean-v5", true);
    preferences.end();
    if (written != sizeof(users_)) {
      Serial.println("WARNING: Factory reset did not fully rewrite Stored Users.");
    }
  }

  void initializeSystemSettings() {
    Preferences preferences;
    preferences.begin("esd-system", true);
    volumePercent_ = min<uint8_t>(preferences.getUChar("volume", 100), 100);
    volumeGainPercent_ = constrain(preferences.getUChar("gain", 100), 50, 150);
    passFailVolumePercent_ =
        min<uint8_t>(preferences.getUChar("tones", 70), 100);
    screenOffMinutes_ = preferences.getUChar("sleep", 30);
    const uint8_t validScreenOffValues[] = {0, 1, 2, 5, 10, 15, 30};
    bool validScreenOffValue = false;
    for (uint8_t value : validScreenOffValues) {
      if (screenOffMinutes_ == value) validScreenOffValue = true;
    }
    if (!validScreenOffValue) screenOffMinutes_ = 30;
    temperatureOffsetTenths_ =
        constrain(preferences.getShort("temp-off", -47), -100, 100);
    humidityOffsetTenths_ =
        constrain(preferences.getShort("hum-off", 0), -100, 100);
    sensorDisplayEnabled_ = preferences.getBool("sensor-ui", true);
    preferences.end();
  }

  void persistSystemSettings() {
    Preferences preferences;
    preferences.begin("esd-system", false);
    preferences.putUChar("volume", volumePercent_);
    preferences.putUChar("gain", volumeGainPercent_);
    preferences.putUChar("tones", passFailVolumePercent_);
    preferences.putUChar("sleep", screenOffMinutes_);
    preferences.putShort("temp-off", temperatureOffsetTenths_);
    preferences.putShort("hum-off", humidityOffsetTenths_);
    preferences.putBool("sensor-ui", sensorDisplayEnabled_);
    preferences.end();
  }

  void cycleScreenOffSetting(bool increase) {
    static constexpr uint8_t values[] = {0, 1, 2, 5, 10, 15, 30};
    uint8_t index = 0;
    while (index < sizeof(values) && values[index] != screenOffMinutes_) ++index;
    if (index >= sizeof(values)) index = 3;
    if (increase) {
      index = min<uint8_t>(sizeof(values) - 1, index + 1);
    } else if (index > 0) {
      --index;
    }
    screenOffMinutes_ = values[index];
    persistSystemSettings();
    drawSystemControlValue(3);
  }

  void adjustEnvironmentOffset(bool temperature, int8_t step) {
    int16_t &offset = temperature ? temperatureOffsetTenths_
                                  : humidityOffsetTenths_;
    offset = constrain(static_cast<int16_t>(offset + step), -100, 100);
    persistSystemSettings();
    drawSystemControlValue(temperature ? 4 : 5);
  }

  void performFactoryReset() {
    memset(users_, 0, sizeof(users_));
    clearStoredUsersNamespace();
    memset(admins_, 0, sizeof(admins_));
    persistAdmins();
    deleteFacesRequest_ = true;
    if (sdCardReady_ && SD.exists(REPORT_PATH)) SD.remove(REPORT_PATH);
    initializeReport();
    volumePercent_ = 100;
    volumeGainPercent_ = 100;
    passFailVolumePercent_ = 70;
    screenOffMinutes_ = 30;
    temperatureOffsetTenths_ = -47;
    humidityOffsetTenths_ = 0;
    sensorDisplayEnabled_ = true;
    persistSystemSettings();
    factoryResetConfirmation_ = false;
    cameraResetPending_ = true;
    cameraResetSucceeded_ = false;
    cameraResetFailed_ = false;
    cameraResetStatusMs_ = millis();
    Serial.println("Factory reset cleared HMI data; waiting for camera acknowledgement.");
    changeScreen(Screen::FactoryResetSync);
  }

  void initializeAdmins() {
    Preferences preferences;
    if (!preferences.begin("esd-admins", false)) {
      Serial.println("ERROR: Could not open Admin List flash namespace.");
      return;
    }
    const size_t storedBytes = preferences.getBytesLength("records");
    if (storedBytes == sizeof(admins_)) {
      const size_t read = preferences.getBytes("records", admins_, sizeof(admins_));
      if (read != sizeof(admins_)) {
        memset(admins_, 0, sizeof(admins_));
        Serial.println("ERROR: Admin List flash read was incomplete.");
      }
      for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
        admins_[i].badge[sizeof(admins_[i].badge) - 1] = '\0';
      }
    } else if (storedBytes == 0) {
      memset(admins_, 0, sizeof(admins_));
      const size_t written =
          preferences.putBytes("records", admins_, sizeof(admins_));
      Serial.println(written == sizeof(admins_)
                         ? "Initialized an empty HMI Admin List."
                         : "ERROR: Could not initialize Admin List flash.");
    } else {
      // Do not overwrite an unknown registry merely because a marker changed.
      Serial.printf("WARNING: Unsupported Admin List size: %u bytes.\n",
                    static_cast<unsigned>(storedBytes));
    }
    preferences.putBool("clean-v2", true);
    Serial.printf("Administrators loaded: %u of %u.\n", adminCount(), MAX_ADMINS);
    preferences.end();
  }

  bool persistAdmins() {
    Preferences preferences;
    if (!preferences.begin("esd-admins", false)) {
      Serial.println("ERROR: Could not open Admin List flash for writing.");
      return false;
    }
    const size_t written =
        preferences.putBytes("records", admins_, sizeof(admins_));
    preferences.end();
    if (written != sizeof(admins_)) {
      Serial.printf("ERROR: Admin List flash write incomplete: %u/%u bytes.\n",
                    static_cast<unsigned>(written),
                    static_cast<unsigned>(sizeof(admins_)));
      return false;
    }
    return true;
  }

  uint8_t adminCount() const {
    uint8_t count = 0;
    for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
      if (admins_[i].badge[0]) ++count;
    }
    return count;
  }

  bool isAdminBadge(const char *badge) const {
    if (badge == nullptr || badge[0] == '\0') return false;
    for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
      if (strcmp(admins_[i].badge, badge) == 0) return true;
    }
    return false;
  }

  bool addAdminBadge(const char *badge) {
    if (badge == nullptr || badge[0] == '\0' || strlen(badge) >= 48) {
      adminMessage_ = "Invalid badge.";
      return false;
    }
    if (isAdminBadge(badge)) {
      adminMessage_ = "Badge already has admin access.";
      return false;
    }
    for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
      if (!admins_[i].badge[0]) {
        strncpy(admins_[i].badge, badge, sizeof(admins_[i].badge) - 1);
        if (persistAdmins()) {
          Serial.println("Admin badge saved and verified in flash.");
          return true;
        }
        memset(&admins_[i], 0, sizeof(admins_[i]));
        adminMessage_ = "Flash save failed. Try again.";
        return false;
      }
    }
    adminMessage_ = "Admin list is full.";
    return false;
  }

  void beginBadgeReaderEnable() {
    badgeReaderEnabling_ = true;
    badgeHostPrepared_ = false;
    badgeReaderEnableStartedMs_ = millis();
    cameraLowPowerActive_ = true;
    cameraLowPowerRequest_ = true;
    cameraNormalPowerRequest_ = false;
    Serial.println("Camera low-power requested; enabling badge reader in 3 seconds.");
    draw();
  }

  void requestCameraNormalPower() {
    if (!cameraLowPowerActive_) return;
    cameraLowPowerActive_ = false;
    cameraNormalPowerRequest_ = true;
    cameraLowPowerRequest_ = false;
    Serial.println("Camera normal-power mode requested.");
  }

  void startAdminBadgeScan() {
    adminMessage_ = "";
    beginBadgeReaderEnable();
  }

  void handleAdminUsersTouch(uint16_t x, uint16_t y) {
    if (inside(x, y, 20, 390, 130, 45)) {
      changeScreen(Screen::Settings);
    } else if (inside(x, y, 165, 390, 120, 45)) {
      changeScreen(Screen::AdminAdd);
    } else if (inside(x, y, 300, 390, 100, 45) && adminPage_ > 0) {
      --adminPage_;
      adminSelected_ = NO_ADMIN_SELECTION;
      adminDeleteConfirmation_ = false;
      drawAdminUsers();
    } else if (inside(x, y, 415, 390, 100, 45) &&
               (adminPage_ + 1) * 6 < adminCount()) {
      ++adminPage_;
      adminSelected_ = NO_ADMIN_SELECTION;
      adminDeleteConfirmation_ = false;
      drawAdminUsers();
    } else if (inside(x, y, 540, 390, 230, 45) && adminCount() > 1 &&
               adminSelected_ != NO_ADMIN_SELECTION) {
      if (adminDeleteConfirmation_) {
        uint8_t position = 0;
        for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
          if (!admins_[i].badge[0]) continue;
          if (position++ == adminSelected_) {
            memset(&admins_[i], 0, sizeof(admins_[i]));
            persistAdmins();
            Serial.println("Admin badge access removed.");
            break;
          }
        }
        adminSelected_ = NO_ADMIN_SELECTION;
        adminDeleteConfirmation_ = false;
        if (adminPage_ * 6 >= adminCount()) adminPage_ = 0;
      } else {
        adminDeleteConfirmation_ = true;
        adminDeleteConfirmationMs_ = millis();
      }
      drawAdminUsers();
    } else if (inside(x, y, 30, 140, 740, 222)) {
      const uint8_t row = (y - 140) / 37;
      const uint8_t selected = adminPage_ * 6 + row;
      if (selected < adminCount()) {
        const uint8_t previous = adminSelected_;
        adminSelected_ = selected;
        adminDeleteConfirmation_ = false;
        if (previous != NO_ADMIN_SELECTION) drawAdminUserRow(previous);
        drawAdminUserRow(adminSelected_);
        drawAdminRemoveButton();
      }
    }
  }

  // ----- Stored-user registry ------------------------------------------------

  bool persistRegistry() {
    Preferences preferences;
    if (!preferences.begin("esd-users", false)) {
      Serial.println("ERROR: Could not open Stored Users flash for writing.");
      return false;
    }
    const size_t written =
        preferences.putBytes("records", users_, sizeof(users_));
    preferences.end();
    if (written != sizeof(users_)) {
      Serial.printf("ERROR: Stored Users flash write incomplete: %u/%u bytes.\n",
                    static_cast<unsigned>(written),
                    static_cast<unsigned>(sizeof(users_)));
      return false;
    }
    Serial.printf("Stored Users saved and verified: %u of %u.\n",
                  userCount(), MAX_USERS);
    return true;
  }

  int16_t findUserByBadge(const char *badge) const {
    for (uint8_t index = 0; index < MAX_USERS; ++index) {
      if (users_[index].used && strcmp(users_[index].badge, badge) == 0) {
        return index;
      }
    }
    return -1;
  }

  int16_t findUserByFace(int16_t faceId) const {
    for (uint8_t index = 0; index < MAX_USERS; ++index) {
      if (users_[index].used && users_[index].faceId == faceId) return index;
    }
    return -1;
  }

  String userFullName(const UserRecord &user) const {
    return String(user.firstName) + " " + String(user.lastName);
  }

  uint8_t userCount() const {
    uint8_t count = 0;
    for (uint8_t index = 0; index < MAX_USERS; ++index) {
      if (users_[index].used) ++count;
    }
    return count;
  }

  uint8_t faceCount() const {
    uint8_t count = 0;
    for (uint8_t index = 0; index < MAX_USERS; ++index) {
      if (users_[index].used && users_[index].faceId >= 0) ++count;
    }
    return count;
  }

  void deleteSelectedUser() {
    if (pendingUserDeleteIndex_ >= 0 ||
        storedUserSelected_ == NO_USER_SELECTION) return;
    uint8_t position = 0;
    for (uint8_t index = 0; index < MAX_USERS; ++index) {
      if (!users_[index].used) continue;
      if (position++ != storedUserSelected_) continue;
      if (users_[index].faceId >= 0) {
        pendingUserDeleteIndex_ = index;
        pendingUserDeleteFaceId_ = users_[index].faceId;
        deleteFaceRequestId_ = users_[index].faceId;
        userDeleteConfirmation_ = false;
        Serial.printf("Waiting for camera confirmation before deleting user with face ID %d.\n",
                      users_[index].faceId);
        drawStoredUsersContent();
      } else {
        finalizeStoredUserDeletion(index);
      }
      return;
    }
  }

  void finalizeStoredUserDeletion(uint8_t index) {
    if (index >= MAX_USERS || !users_[index].used) return;
    if (storedUserSelected_ == NO_USER_SELECTION) return;
      char deletedBadge[sizeof(users_[index].badge)];
      strncpy(deletedBadge, users_[index].badge, sizeof(deletedBadge) - 1);
      deletedBadge[sizeof(deletedBadge) - 1] = '\0';
      const int16_t deletedFaceId = users_[index].faceId;
      if (deletedFaceId >= 0) {
        // The recognition library identifies faces by their vector index;
        // deleting one entry shifts every later index down by one.
        for (uint8_t other = 0; other < MAX_USERS; ++other) {
          if (other != index && users_[other].used &&
              users_[other].faceId > deletedFaceId) {
            --users_[other].faceId;
          }
        }
      }
      Serial.printf("Deleting stored user: %s %s (face ID %d).\n",
                    users_[index].firstName, users_[index].lastName,
                    users_[index].faceId);
      memset(&users_[index], 0, sizeof(users_[index]));
      bool adminRemoved = false;
      for (uint8_t admin = 0; admin < MAX_ADMINS; ++admin) {
        if (admins_[admin].badge[0] &&
            strcmp(admins_[admin].badge, deletedBadge) == 0) {
          memset(&admins_[admin], 0, sizeof(admins_[admin]));
          adminRemoved = true;
        }
      }
      if (adminRemoved) {
        persistAdmins();
        Serial.println("Deleted user's administrator access was also removed.");
      }
      Serial.println("Historical SD-card report rows were preserved.");
    persistRegistry();
    cachedFaceId_ = -1;
    cachedFaceMs_ = 0;
    recognizedFaceId_ = -1;
    storedUserSelected_ = NO_USER_SELECTION;
    userDeleteConfirmation_ = false;
    if (storedUserPage_ * STORED_USER_ROWS >= userCount() && storedUserPage_ > 0) {
      --storedUserPage_;
    }
    drawStoredUsersContent();
  }

  // ----- SD-card reports and filters ----------------------------------------

  void initializeReport() {
    if (!sdCardReady_) return;
    SD.mkdir("/audio");
    SD.mkdir("/reports");
    SD.mkdir("/warehouse");
    if (!SD.exists(REPORT_PATH)) {
      File file = SD.open(REPORT_PATH, FILE_WRITE);
      if (!file) {
        sdCardReady_ = false;
        Serial.println("Could not create the ESD report file.");
        return;
      }
      file.println("date,time,identifier,name,result,temperature_c,humidity_rh");
      file.close();
    }
    refreshReportCount();
  }

  void refreshReportCount() {
    reportRecordCount_ = 0;
    if (!sdCardReady_) return;
    File file = SD.open(REPORT_PATH, FILE_READ);
    if (!file) return;
    bool header = true;
    while (file.available()) {
      String line = file.readStringUntil('\n');
      line.trim();
      if (header) {
        header = false;
      } else if (line.length() && reportLineMatchesFilters(line)) {
        ++reportRecordCount_;
      }
    }
    file.close();
  }

  bool reportLineMatchesFilters(const String &line) const {
    if (reportRangeActive_) {
      char startDate[11], endDate[11], startTime[6], endTime[6];
      snprintf(startDate, sizeof(startDate), "%04u-%02u-%02u", reportStartYear_, reportStartMonth_, reportStartDay_);
      snprintf(endDate, sizeof(endDate), "%04u-%02u-%02u", reportEndYear_, reportEndMonth_, reportEndDay_);
      snprintf(startTime, sizeof(startTime), "%02u:%02u", reportStartHour_, reportStartMinute_);
      snprintf(endTime, sizeof(endTime), "%02u:%02u", reportEndHour_, reportEndMinute_);
      const String date = reportField(line, 0);
      const String time = reportField(line, 1).substring(0, 5);
      if (date < startDate || date > endDate) return false;
      if (date == startDate && time < startTime) return false;
      if (date == endDate && time > endTime) return false;
    }
    if (reportResultFilter_ > 0) {
      static const char *results[] = {"", "OK", "HI", "LO", "NOT FINISHED"};
      if (reportField(line, 4) != results[reportResultFilter_]) return false;
    }
    return true;
  }

  void deleteAllReportRecords() {
    reportDeleteConfirmation_ = false;
    reportOffset_ = 0;
    if (!sdCardReady_) {
      Serial.println("Report deletion failed: SD card is unavailable.");
      drawReport();
      return;
    }

    if (SD.exists(REPORT_PATH) && !SD.remove(REPORT_PATH)) {
      Serial.println("Report deletion failed: CSV file could not be removed.");
      drawReport();
      return;
    }

    initializeReport();
    Serial.println("All ESD report records deleted; CSV header recreated.");
    drawReport();
  }

  void appendCurrentTestRecord(const char *resultOverride = nullptr) {
    if (!sdCardReady_) {
      Serial.println("ESD record not saved: SD card is unavailable.");
      return;
    }

    char date[11];
    char time[9];
    if (!rtcValid_) {
      Serial.println("ESD record not saved: RTC date/time is unavailable.");
      return;
    }
    snprintf(date, sizeof(date), "%04u-%02u-%02u", rtcYear_, rtcMonth_,
             rtcDay_);
    snprintf(time, sizeof(time), "%02u:%02u:%02u", rtcHour_, rtcMinute_,
             rtcSecond_);
    const char *result = resultOverride ? resultOverride :
                         (finalHigh_ ? "HI" :
                          (finalPass_ ? "OK" :
                           (finalLow_ ? "LO" : "NOT_OK")));

    File file = SD.open(REPORT_PATH, FILE_APPEND);
    if (!file) {
      Serial.println("ESD record not saved: report file could not be opened.");
      return;
    }
    file.printf("%s,%s,%s,%s,%s,%.2f,%.2f\n", date, time,
                currentBadge_.length() ? currentBadge_.c_str() : "---",
                currentUser_.length() ? currentUser_.c_str() : "Unknown user",
                result, temperatureC_, humidity_);
    file.close();
    ++reportRecordCount_;
    Serial.printf("ESD record saved to %s: %s %s %s\n", REPORT_PATH, date,
                  time, result);
  }

  String reportField(const String &line, uint8_t wantedField) const {
    int start = 0;
    for (uint8_t field = 0; field < wantedField; ++field) {
      start = line.indexOf(',', start);
      if (start < 0) return "";
      ++start;
    }
    int end = line.indexOf(',', start);
    if (end < 0) end = line.length();
    return line.substring(start, end);
  }

  bool saveCurrentUser(int16_t faceId) {
    int16_t index = findUserByBadge(currentBadge_.c_str());
    if (index < 0) {
      for (uint8_t candidate = 0; candidate < MAX_USERS; ++candidate) {
        if (!users_[candidate].used) {
          index = candidate;
          break;
        }
      }
    }
    if (index < 0) {
      Serial.println("User registry is full; record was not saved.");
      return false;
    }

    UserRecord &user = users_[index];
    memset(&user, 0, sizeof(user));
    user.used = 1;
    user.faceId = faceId;
    currentBadge_.toCharArray(user.badge, sizeof(user.badge));
    firstName_.toCharArray(user.firstName, sizeof(user.firstName));
    lastName_.toCharArray(user.lastName, sizeof(user.lastName));
    if (!persistRegistry()) {
      memset(&user, 0, sizeof(user));
      Serial.println("User registration rolled back because flash save failed.");
      return false;
    }
    Serial.printf("Saved user %s %s with face ID %d.\n", user.firstName,
                  user.lastName, user.faceId);
    return true;
  }

  // ----- Screen transitions and common drawing helpers ----------------------

  void changeScreen(Screen next) {
    // Centralizing transitions here ensures every screen resets its timers and
    // test state in the same predictable way.
    const Screen previous = screen_;
    // Leaving any badge workflow restores camera capture before the next
    // screen begins. The request is harmless when low-power mode was unused.
    requestCameraNormalPower();
    // Begin every screen with the GM67 explicitly stopped. This one-shot
    // command prevents a previous decode session from leaving the reader or
    // its illumination active after navigation. A later Scan Badge press can
    // then start a fresh, deliberate session.
    badgeScanning_ = false;
    badgeReaderEnabling_ = false;
    badgeHostPrepared_ = false;
    badgeStopRequest_ = true;
    screen_ = next;
    screenStartedMs_ = millis();
    lastInteractionMs_ = screenStartedMs_;
    if (next == Screen::FaceScan) {
      recognizedFaceId_ = -1;
      cameraWarningPlayed_ = false;
    }
    if (next == Screen::Registration) {
      registrationCaretVisible_ = true;
      registrationCaretToggleMs_ = screenStartedMs_;
    }
    if (next == Screen::FaceEnrollment) {
      enrollmentFaceAligned_ = false;
      enrollmentFaceAlignedMs_ = 0;
      lastEnrollmentProgressWidth_ = -1;
    }
    if (next == Screen::StoredUsers) {
      storedUserPage_ = 0;
      storedUserSelected_ = NO_USER_SELECTION;
      userDeleteConfirmation_ = false;
    }
    if (next == Screen::Welcome) {
      // Every completed workflow begins with a clean identity cache. The
      // camera may populate it again only by seeing a face on this new screen.
      cachedFaceId_ = -1;
      cachedFaceMs_ = 0;
      recognizedFaceId_ = -1;
      pendingFailedResult_ = false;
      badgeRegistrationRequested_ = false;
      registrationLimit_ = RegistrationLimit::None;
    }
    if (next == Screen::BadgeScan || next == Screen::AdminAuth ||
        next == Screen::AdminAdd) {
      badgeScanning_ = false;
      Serial.println("Badge-capable screen opened; waiting for Scan Badge button.");
    }
    if (next == Screen::BadgeScan) {
      Serial.println("Badge Identification opened; waiting for Scan Badge button.");
    }
    Serial.println("Badge scanner stop requested for the new screen.");
    if (next == Screen::AdminAuth) adminMessage_ = "";
    if (next == Screen::AdminUsers) {
      adminDeleteConfirmation_ = false;
      adminPage_ = 0;
      adminSelected_ = NO_ADMIN_SELECTION;
    }
    if (next == Screen::AdminAdd) adminMessage_ = "";
    touchesEnabledAfterMs_ = screenStartedMs_ + 600;
    testHolding_ = false;
    testEvaluated_ = false;
    lastTestProgressWidth_ = -1;
    if (next == Screen::Test) {
      if (!pendingFailedResult_) {
        finalLow_ = false;
        finalHigh_ = false;
        finalPass_ = false;
        finalTestingError_ = false;
        testWorkflowLastActivityMs_ = screenStartedMs_;
      }
    }
    Serial.printf("HMI screen changed to state %u.\n", static_cast<uint8_t>(next));
    draw();
  }

  void clear(const char *title, uint16_t accent = BLUE) {
    display_.fillScreen(BACKGROUND);
    display_.setTextDatum(middle_center);
    display_.setTextColor(TFT_WHITE, BACKGROUND);
    display_.setTextSize(3);
    display_.drawString(title, 400, 48);
  }

  void drawStationBanner() {
    display_.setTextSize(2);
    display_.setTextColor(MUTED, BACKGROUND);
    const char *stationLabel = "ESD CONTROL STATION";
    const char *labLabel = "TEM LAB";
    const int16_t stationWidth = display_.textWidth(stationLabel);
    const int16_t labWidth = display_.textWidth(labLabel);
    constexpr int16_t HEADER_GAP = 36;
    const int16_t headerLeft = (800 - stationWidth - HEADER_GAP - labWidth) / 2;
    display_.setTextDatum(middle_left);
    display_.drawString(stationLabel, headerLeft, 82);
    const int16_t separatorX = headerLeft + stationWidth + HEADER_GAP / 2;
    display_.drawFastVLine(separatorX, 71, 22, MUTED);
    display_.drawString(labLabel, headerLeft + stationWidth + HEADER_GAP, 82);
  }

  void button(int16_t x, int16_t y, int16_t width, int16_t height,
              const char *label, uint16_t color = BLUE, float textSize = 2.0f) {
    display_.fillRoundRect(x, y, width, height, 14, color);
    display_.drawRoundRect(x, y, width, height, 14, TFT_WHITE);
    display_.setTextDatum(middle_center);
    display_.setTextColor(TFT_WHITE, color);
    display_.setTextSize(textSize);
    display_.drawString(label, x + width / 2, y + height / 2);
  }

  void text(const char *value, int16_t x, int16_t y, uint8_t size = 2,
            uint16_t color = TFT_WHITE) {
    display_.setTextDatum(middle_center);
    display_.setTextColor(color, BACKGROUND);
    display_.setTextSize(size);
    display_.drawString(value, x, y);
  }

  void textOnBackground(const char *value, int16_t x, int16_t y,
                        uint8_t size, uint16_t color,
                        uint16_t background) {
    display_.setTextDatum(middle_center);
    display_.setTextColor(color, background);
    display_.setTextSize(size);
    display_.drawString(value, x, y);
  }

  void draw() {
    // Only the function for the current screen is allowed to redraw the page.
    switch (screen_) {
      case Screen::Welcome: drawWelcome(); break;
      case Screen::Settings: drawSettings(); break;
      case Screen::AdminAuth: drawAdminAuth(); break;
      case Screen::AdminUsers: drawAdminUsers(); break;
      case Screen::AdminAdd: drawAdminAdd(); break;
      case Screen::SystemConfig: drawSystemConfig(); break;
      case Screen::FactoryResetSync: drawFactoryResetSync(); break;
      case Screen::FaceScan: drawFaceScan(); break;
      case Screen::BadgeScan: drawBadgeScan(); break;
      case Screen::Registration: drawRegistration(); break;
      case Screen::FaceConsent: drawFaceConsent(); break;
      case Screen::RegistrationLimit: drawRegistrationLimit(); break;
      case Screen::FaceEnrollment: drawFaceEnrollment(); break;
      case Screen::Test: drawTest(); break;
      case Screen::Failure: drawFailure(); break;
      case Screen::Thanks: drawThanks(); break;
      case Screen::Report: drawReport(); break;
      case Screen::ReportStartDate: drawReportDateFilter(true); break;
      case Screen::ReportEndDate: drawReportDateFilter(false); break;
      case Screen::ReportTimeRange: drawReportTimeRange(); break;
      case Screen::ReportResult: drawReportResultFilter(); break;
      case Screen::StoredUsers: drawStoredUsers(); break;
      case Screen::DateTime: drawDateTime(); break;
      case Screen::Diagnostic: drawDiagnostic(); break;
    }
  }

  // ----- Individual screen rendering ---------------------------------------

  void drawWelcomeDateTime() {
    display_.fillRect(120, 105, 560, 95, BACKGROUND);
    if (!rtcValid_) {
      text("Date and time unavailable", 400, 150, 2, MUTED);
      return;
    }

    static const char *weekdays[] = {"Sunday", "Monday", "Tuesday", "Wednesday",
                                      "Thursday", "Friday", "Saturday"};
    static const char *months[] = {"January", "February", "March", "April",
                                    "May", "June", "July", "August",
                                    "September", "October", "November", "December"};
    static const uint8_t monthOffsets[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    uint16_t weekdayYear = rtcYear_;
    if (rtcMonth_ < 3) --weekdayYear;
    const uint8_t weekday =
        (weekdayYear + weekdayYear / 4 - weekdayYear / 100 + weekdayYear / 400 +
         monthOffsets[rtcMonth_ - 1] + rtcDay_) % 7;

    char dateText[48];
    snprintf(dateText, sizeof(dateText), "%s, %s %u", weekdays[weekday],
             months[rtcMonth_ - 1], rtcDay_);
    uint8_t displayHour = rtcHour_ % 12;
    if (displayHour == 0) displayHour = 12;
    char timeText[20];
    snprintf(timeText, sizeof(timeText), "%u:%02u %s", displayHour, rtcMinute_,
             rtcHour_ < 12 ? "AM" : "PM");
    text(dateText, 400, 130, 2, TFT_WHITE);
    text(timeText, 400, 170, 3, TFT_CYAN);
  }

  void drawWelcome() {
    clear("WELCOME");
    drawStationBanner();
    // Compact top-left settings control.
    display_.fillRoundRect(25, 25, 64, 64, 14, CARD);
    display_.drawRoundRect(25, 25, 64, 64, 14, MUTED);
    display_.drawCircle(57, 57, 15, TFT_CYAN);
    display_.drawCircle(57, 57, 6, TFT_CYAN);
    for (uint8_t spoke = 0; spoke < 8; ++spoke) {
      const float angle = spoke * 0.785398f;
      display_.drawWideLine(57 + cosf(angle) * 17, 57 + sinf(angle) * 17,
                            57 + cosf(angle) * 23, 57 + sinf(angle) * 23,
                            5, TFT_CYAN);
    }
    drawWelcomeDateTime();
    text("Touch START to begin", 400, 240, 2);
    button(285, 280, 230, 55, "START", BLUE, 2);
    drawFooter();
  }

  void drawSettings() {
    clear("SETTINGS", TFT_CYAN);
    //text("Station tools and stored information", 400, 108, 1, MUTED);
    button(70, 125, 200, 85, "REPORTS", CARD, 2);
    button(300, 125, 200, 85, "DIAGNOSTIC", CARD, 2);
    button(530, 125, 200, 85, "STORED USERS", CARD, 2);
    button(70, 235, 200, 85, "DATE & TIME", CARD, 2);
    button(300, 235, 200, 85, "ADMIN LIST", CARD, 2);
    button(530, 235, 200, 85, "SYSTEM", CARD, 2);
    button(300, 375, 200, 55, "BACK", CARD, 2);
    drawFooter();
  }

  void drawSystemConfig() {
    clear("SYSTEM CONFIG", TFT_CYAN);
    drawSystemControls();
    button(25, 375, 170, 55, "BACK", CARD, 1);
    drawSensorDisplayButton();
    button(500, 365, 275, 65,
           factoryResetConfirmation_ ? "CONFIRM FACTORY RESET" : "FACTORY RESET",
           factoryResetConfirmation_ ? RED : CARD, 1);
    drawFooter();
  }

  void drawSensorDisplayButton() {
    button(220, 375, 250, 55,
           sensorDisplayEnabled_ ? "SENSOR ON" : "SENSOR OFF",
           sensorDisplayEnabled_ ? TFT_DARKGREEN : CARD, 1);
  }

  void drawFactoryResetSync() {
    clear("FACTORY RESET", TFT_CYAN);
    if (cameraResetPending_) {
      text("HMI data cleared", 400, 145, 2, TFT_GREEN);
      text("Synchronizing camera face storage...", 400, 210, 2);
      text("Please keep both controllers powered", 400, 260, 1, MUTED);
    } else if (cameraResetSucceeded_) {
      text("FACTORY RESET COMPLETE", 400, 180, 2, TFT_GREEN);
      text("HMI and camera storage are synchronized", 400, 235, 1);
    } else {
      text("CAMERA SYNCHRONIZATION FAILED", 400, 150, 2, TFT_RED);
      text("HMI data was cleared, but camera confirmation was not received",
           400, 215, 1);
      button(180, 350, 200, 65, "RETRY", BLUE, 2);
      button(420, 350, 200, 65, "CONTINUE", CARD, 1);
    }
    drawFooter();
  }

  void drawSystemControls() {
    display_.fillRect(60, 72, 680, 278, BACKGROUND);
    const char *labels[] = {"GENERAL VOLUME", "GENERAL VOLUME GAIN",
                            "PASS/FAIL TONES", "SCREEN OFF TIMER",
                            "TEMPERATURE OFFSET", "HUMIDITY OFFSET"};
    const int16_t centers[] = {96, 142, 188, 234, 280, 326};
    for (uint8_t row = 0; row < 6; ++row) {
      display_.setTextDatum(middle_left);
      display_.setTextSize(1);
      display_.setTextColor(TFT_WHITE, BACKGROUND);
      display_.drawString(labels[row], 90, centers[row]);
      button(470, centers[row] - 19, 70, 38, "-", CARD, 2);
      button(610, centers[row] - 19, 70, 38, "+", BLUE, 2);
      drawSystemControlValue(row);
    }
  }

  void drawSystemControlValue(uint8_t row) {
    if (row > 5) return;
    const int16_t centers[] = {96, 142, 188, 234, 280, 326};
    display_.fillRect(542, centers[row] - 17, 66, 34, BACKGROUND);
    char value[12];
    if (row == 0) snprintf(value, sizeof(value), "%u%%", volumePercent_);
    else if (row == 1) snprintf(value, sizeof(value), "%u%%", volumeGainPercent_);
    else if (row == 2) snprintf(value, sizeof(value), "%u%%", passFailVolumePercent_);
    else if (row == 3 && screenOffMinutes_ == 0) snprintf(value, sizeof(value), "OFF");
    else if (row == 3) snprintf(value, sizeof(value), "%um", screenOffMinutes_);
    else {
      const int16_t tenths = row == 4 ? temperatureOffsetTenths_
                                      : humidityOffsetTenths_;
      snprintf(value, sizeof(value), "%+.1f", tenths / 10.0f);
    }
    text(value, 575, centers[row], 1, TFT_CYAN);
  }

  void drawAdminAuth() {
    clear("ADMIN ACCESS", TFT_CYAN);
    text("Look at the camera, or scan an admin badge", 400, 150, 2);
    button(280, 225, 240, 90,
           badgeReaderEnabling_ ? "ENABLING READER..."
                                : (badgeScanning_ ? "SCANNING..." : "Scan Badge"),
           TFT_DARKGREEN, 2);
    if (adminMessage_.length())
      text(adminMessage_.c_str(), 400, 340, 1, TFT_ORANGE);
    button(25, 375, 170, 55, "BACK", CARD, 1);
    drawFooter();
  }

  void drawAdminAdd() {
    clear("ADD ADMIN", TFT_CYAN);
    text("Scan the badge to grant admin access", 400, 145, 2);
    button(280, 185, 240, 105,
           badgeReaderEnabling_ ? "ENABLING READER..."
                                : (badgeScanning_ ? "SCANNING..." : "Scan Badge"),
           TFT_DARKGREEN, 2);
    if (adminMessage_.length())
      text(adminMessage_.c_str(), 400, 330, 1, TFT_ORANGE);
    button(25, 375, 170, 55, "BACK", CARD, 1);
    drawFooter();
  }

  void drawAdminUsers() {
    clear("ADMIN LIST", TFT_CYAN);
    text("Select an admin badge to remove its access", 400, 110, 1, MUTED);
    display_.fillRect(20, 135, 760, 240, BACKGROUND);
    uint8_t position = 0;
    for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
      if (!admins_[i].badge[0]) continue;
      if (position >= adminPage_ * 6 && position < adminPage_ * 6 + 6) {
        drawAdminUserRow(position);
      }
      ++position;
    }
    if (position == 0) text("No admin badges", 400, 230, 2, MUTED);
    button(20, 390, 130, 45, "BACK", CARD, 1);
    button(165, 390, 120, 45, "ADD", GREEN, 1);
    button(300, 390, 100, 45, "PREV", adminPage_ > 0 ? BLUE : CARD, 1);
    button(415, 390, 100, 45, "NEXT",
           (adminPage_ + 1) * 6 < position ? BLUE : CARD, 1);
    drawAdminRemoveButton();
    drawFooter();
  }

  void drawAdminUserRow(uint8_t targetPosition) {
    if (targetPosition < adminPage_ * 6 ||
        targetPosition >= adminPage_ * 6 + 6) return;
    uint8_t position = 0;
    for (uint8_t i = 0; i < MAX_ADMINS; ++i) {
      if (!admins_[i].badge[0]) continue;
      if (position == targetPosition) {
        const uint8_t row = position - adminPage_ * 6;
        const int16_t y = 140 + row * 37;
        const uint16_t color = position == adminSelected_ ? BLUE : CARD;
        display_.fillRoundRect(30, y, 740, 32, 6, color);
        const int16_t userIndex = findUserByBadge(admins_[i].badge);
        String label = userIndex >= 0 ? userFullName(users_[userIndex])
                                      : String("Unregistered user: ") + admins_[i].badge;
        if (label.length() > 44) label = label.substring(0, 44);
        textOnBackground(label.c_str(), 400, y + 16, 1, TFT_WHITE, color);
        return;
      }
      ++position;
    }
  }

  void drawAdminRemoveButton() {
    const bool enabled = adminCount() > 1 &&
                         adminSelected_ != NO_ADMIN_SELECTION;
    button(540, 390, 230, 45,
           adminDeleteConfirmation_ ? "CONFIRM REMOVE" : "REMOVE ACCESS",
           enabled ? (adminDeleteConfirmation_ ? RED : CARD) : TFT_DARKGREY,
           1);
  }

  void drawDateTime() {
    clear("SET DATE & TIME", TFT_CYAN);
    const int16_t centers[] = {100, 250, 400, 550, 700};
    const char *labels[] = {"YEAR", "MONTH", "DAY", "HOUR", "MINUTE"};
    for (uint8_t index = 0; index < 5; ++index) {
      text(labels[index], centers[index], 115, 1, MUTED);
      button(centers[index] - 45, 135, 90, 50, "+", BLUE, 2);
      drawDateTimeValue(index);
      button(centers[index] - 45, 265, 90, 50, "-", CARD, 2);
    }
    button(25, 370, 170, 55, "BACK", CARD, 1);
    button(605, 370, 170, 55, "SAVE", GREEN, 2);
    drawFooter();
  }

  void drawDateTimeValue(uint8_t index) {
    const int16_t centers[] = {100, 250, 400, 550, 700};
    const uint16_t values[] = {editYear_, editMonth_, editDay_, editHour_,
                               editMinute_};
    display_.fillRect(centers[index] - 50, 195, 100, 60, BACKGROUND);
    char value[6];
    if (index == 0) snprintf(value, sizeof(value), "%04u", values[index]);
    else snprintf(value, sizeof(value), "%02u", values[index]);
    text(value, centers[index], 225, 3, TFT_WHITE);
  }

  void drawDiagnosticIndicator(int16_t x, const char *label, bool active) {
    const uint16_t color = active ? GREEN : CARD;
    display_.fillRoundRect(x, 145, 160, 145, 16, color);
    display_.drawRoundRect(x, 145, 160, 145, 16,
                           active ? TFT_GREEN : MUTED);
    display_.setTextDatum(middle_center);
    display_.setTextColor(TFT_WHITE, color);
    display_.setTextSize(3);
    display_.drawString(label, x + 80, 190);
    display_.setTextSize(2);
    display_.drawString(active ? "HIGH" : "LOW", x + 80, 245);
  }

  void drawDiagnosticSignals() {
    drawDiagnosticIndicator(45, "LO", latestLow_);
    drawDiagnosticIndicator(225, "OK", latestPass_);
    drawDiagnosticIndicator(405, "HI", latestHigh_);
    drawDiagnosticIndicator(585, "BP", latestButtonPressed_);
  }

  void drawDiagnostic() {
    clear("TESTER DIAGNOSTIC", TFT_CYAN);
    text("Live signals received from the Secondary Controller", 400, 108, 1,
         MUTED);
    drawDiagnosticSignals();
    text("BP = tester button pressed", 400, 330, 1, TFT_CYAN);
    button(300, 375, 200, 55, "BACK", CARD, 1);
    drawFooter();
  }

  void drawFaceScan() {
    clear("FACIAL IDENTIFICATION");
    text("LIVE FACE POSITION", 400, 103, 1, MUTED);
    drawFaceTracker();
    button(25, 375, 225, 55, "New User Registration", CARD, 1);
    button(600, 375, 175, 55, "Use Badge", CARD, 1);
    drawFooter();
  }

  bool isTrackerAligned() const {
    if (!trackerFaceDetected_ || !trackerPositionValid_ ||
        trackerCameraWidth_ == 0 || trackerCameraHeight_ == 0) return false;
    const float widthRatio =
        (float)trackerFaceWidth_ / (float)trackerCameraWidth_;
    const float heightRatio =
        (float)trackerFaceHeight_ / (float)trackerCameraHeight_;
    return fabsf(trackerSmoothX_ - 150.0f) <= 32.0f &&
           fabsf(trackerSmoothY_ - 117.0f) <= 36.0f &&
           widthRatio >= 0.25f && widthRatio <= 0.58f &&
           heightRatio >= 0.30f && heightRatio <= 0.70f;
  }

  void drawFaceTracker() {
    constexpr int16_t left = 250;
    constexpr int16_t top = 115;
    constexpr int16_t width = 300;
    constexpr int16_t height = 235;

    if (!trackerSpriteReady_) return;
    trackerSprite_.fillScreen(BACKGROUND);

    // Clean square camera field with a strong, layered border.
    trackerSprite_.drawRect(0, 0, width, height, TFT_WHITE);
    trackerSprite_.drawRect(1, 1, width - 2, height - 2, TFT_WHITE);
    trackerSprite_.drawRect(5, 5, width - 10, height - 10, CARD);

    // High-quality neutral head-and-shoulders target, drawn as smooth Bezier
    // contours so it stays crisp without storing a large bitmap in flash.
    for (int8_t offset = -1; offset <= 1; ++offset) {
      const uint16_t color = trackerFaceDetected_
                                 ? (offset == 0 ? TFT_GREEN : GREEN)
                                 : (offset == 0 ? TFT_CYAN : BLUE);
      trackerSprite_.drawBezier(106 + offset, 83, 101 + offset, 42,
                                121 + offset, 22, 150 + offset, 20, color);
      trackerSprite_.drawBezier(150 + offset, 20, 181 + offset, 21,
                                201 + offset, 43, 195 + offset, 84, color);
      trackerSprite_.drawBezier(106 + offset, 83, 105 + offset, 119,
                                119 + offset, 140, 135 + offset, 147, color);
      trackerSprite_.drawBezier(195 + offset, 84, 195 + offset, 119,
                                181 + offset, 140, 165 + offset, 147, color);
      trackerSprite_.drawBezier(135 + offset, 147, 137 + offset, 166,
                                137 + offset, 171, 124 + offset, 174, color);
      trackerSprite_.drawBezier(165 + offset, 147, 163 + offset, 166,
                                163 + offset, 171, 176 + offset, 174, color);
      trackerSprite_.drawBezier(124 + offset, 174, 82 + offset, 177,
                                65 + offset, 197, 60 + offset, 231, color);
      trackerSprite_.drawBezier(176 + offset, 174, 218 + offset, 177,
                                235 + offset, 197, 240 + offset, 231, color);
    }

    trackerSprite_.pushSprite(left, top);
    display_.fillRect(190, 352, 420, 20, BACKGROUND);
    if (trackerFaceDetected_) {
      text("Identifying the user...", 400, 361, 2, TFT_GREEN);
    } else {
      text("PLEASE LOOK DIRECTLY AT THE CAMERA", 400, 361, 1, TFT_ORANGE);
    }
  }

  void drawBadgeScan() {
    clear("BADGE IDENTIFICATION");
    if (badgeRegistrationRequested_) {
      text("New user registration", 400, 145, 2, TFT_ORANGE);
    }
    button(280, 185, 240, 105,
           badgeReaderEnabling_ ? "ENABLING READER..."
                                : (badgeScanning_ ? "SCANNING..." : "Scan Badge"),
           TFT_DARKGREEN, 2);
    text(badgeReaderEnabling_
             ? "Please wait some seconds, the barcode reader is enabling"
             : (badgeScanning_
                    ? "Please present your badge barcode to the reader"
                    : "Press the button to activate the barcode reader"),
         400, 325, 2);
    drawFooter();
  }

  void drawRegistration() {
    clear("NEW USER REGISTRATION", TFT_CYAN);
    String badgeLabel = "Badge ID: " + currentBadge_;
    text(badgeLabel.c_str(), 400, 108, 1, TFT_YELLOW);
    drawField(35, 126, 350, 50, "First name", firstName_, activeField_ == 0);
    drawField(415, 126, 350, 50, "Last name", lastName_, activeField_ == 1);

    const char *rows[] = {"QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM"};
    const uint8_t lengths[] = {10, 9, 7};
    const int16_t starts[] = {40, 76, 148};
    for (uint8_t row = 0; row < 3; ++row) {
      const int16_t y = 195 + row * 55;
      for (uint8_t key = 0; key < lengths[row]; ++key) {
        char label[2] = {rows[row][key], '\0'};
        button(starts[row] + key * 72, y, 64, 46, label, CARD, 2);
      }
    }
    button(80, 365, 330, 55, "SPACE", CARD);
    button(425, 365, 135, 55, "BACK", CARD, 1);
    button(575, 365, 145, 55, "SAVE", GREEN, 2);
    drawFooter();
  }

  void redrawRegistrationField(uint8_t field) {
    if (field == 0) {
      drawField(35, 126, 350, 50, "First name", firstName_, activeField_ == 0);
    } else {
      drawField(415, 126, 350, 50, "Last name", lastName_, activeField_ == 1);
    }
  }

  void drawField(int16_t x, int16_t y, int16_t width, int16_t height,
                 const char *label, const String &value, bool active) {
    const uint16_t border = active ? TFT_CYAN : MUTED;
    display_.fillRoundRect(x, y, width, height, 10, CARD);
    display_.drawRoundRect(x, y, width, height, 10, border);
    display_.setTextDatum(top_left);
    display_.setTextSize(1);
    display_.setTextColor(border, CARD);
    display_.drawString(label, x + 12, y + 6);
    display_.setTextSize(2);
    display_.setTextColor(TFT_WHITE, CARD);
    String shown = value;
    if (active && registrationCaretVisible_) shown += "|";
    display_.drawString(shown.c_str(), x + 12, y + 25);
  }

  void handleRegistrationTouch(uint16_t x, uint16_t y) {
    if (inside(x, y, 35, 126, 350, 50)) {
      const uint8_t previous = activeField_;
      activeField_ = 0;
      redrawRegistrationField(previous);
      if (previous != activeField_) redrawRegistrationField(activeField_);
      return;
    }
    if (inside(x, y, 415, 126, 350, 50)) {
      const uint8_t previous = activeField_;
      activeField_ = 1;
      redrawRegistrationField(previous);
      if (previous != activeField_) redrawRegistrationField(activeField_);
      return;
    }

    String &field = activeField_ == 0 ? firstName_ : lastName_;
    const char *rows[] = {"QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM"};
    const uint8_t lengths[] = {10, 9, 7};
    const int16_t starts[] = {40, 76, 148};
    for (uint8_t row = 0; row < 3; ++row) {
      const int16_t keyY = 195 + row * 55;
      for (uint8_t key = 0; key < lengths[row]; ++key) {
        if (inside(x, y, starts[row] + key * 72, keyY, 64, 46)) {
          if (field.length() < 20) {
            char letter = rows[row][key];
            if (field.length() > 0) letter = tolower(letter);
            field += letter;
          }
          redrawRegistrationField(activeField_);
          return;
        }
      }
    }

    if (inside(x, y, 80, 365, 330, 55) && field.length() < 20) {
      field += ' ';
      redrawRegistrationField(activeField_);
    } else if (inside(x, y, 425, 365, 135, 55) && field.length()) {
      field.remove(field.length() - 1);
      redrawRegistrationField(activeField_);
    } else if (inside(x, y, 575, 365, 145, 55) && firstName_.length() &&
               lastName_.length()) {
      currentUser_ = firstName_ + " " + lastName_;
      changeScreen(Screen::FaceConsent);
    }
  }

  void drawFaceConsent() {
    clear("FACIAL REGISTRATION", TFT_CYAN);
    text((firstName_ + " " + lastName_).c_str(), 400, 135, 2, TFT_CYAN);
    text("Would you like to register your face?", 400, 195, 2);
    //text("This allows identification without scanning your badge.", 400, 225,
    //     1, MUTED);
    button(150, 245, 220, 90, "YES", GREEN, 3);
    button(430, 245, 220, 90, "NO", RED, 3);
    drawFooter();
  }

  void drawRegistrationLimit() {
    clear("REGISTRATION CAPACITY", TFT_ORANGE);
    if (registrationLimit_ == RegistrationLimit::Faces) {
      text("Maximum facial ID limit reached", 400, 155, 2, TFT_ORANGE);
      text("Please use your badge for future identification", 400, 205, 2);
      text("Your badge registration will still be saved", 400, 250, 1,
           MUTED);
      button(275, 330, 250, 65, "CONTINUE", GREEN, 2);
    } else {
      text("Maximum user registration limit reached", 400, 155, 2,
           TFT_ORANGE);
      text("Please remove users who no longer require access", 400, 205, 1);
      text("Contact an administrator to manage Stored Users", 400, 250, 1,
           MUTED);
      button(275, 330, 250, 65, "BACK", CARD, 2);
    }
    drawFooter();
  }

  void drawFaceEnrollment() {
    clear("REGISTER YOUR FACE", TFT_CYAN);
    if (enrollmentFailed_) {
      text("Face registration failed", 400, 325, 2, TFT_RED);
      button(150, 360, 220, 60, "TRY AGAIN", BLUE, 1);
      button(430, 360, 220, 60, "SKIP", CARD, 1);
    } else {
      text("Follow these instructions:", 225, 105, 2, TFT_CYAN);
	  text("1. Place your face in the frame", 225, 155, 2);
	  text("2. Please don't smile", 225, 195, 2);
	  text("3. Please don't move", 225, 235, 2);
	  text("4. Wait until the bar is full", 225, 275, 2);
      drawFaceEnrollmentTracker();
      display_.drawRoundRect(80, 365, 640, 38, 10, MUTED);
      drawFaceEnrollmentProgress(millis());
    }
    drawFooter();
  }

  void drawFaceEnrollmentTracker() {
    constexpr int16_t left = 475;
    constexpr int16_t top = 95;
    constexpr int16_t width = 300;
    constexpr int16_t height = 235;
    if (!trackerSpriteReady_) return;

    trackerSprite_.fillScreen(BACKGROUND);
    const bool aligned = enrollmentFaceAligned_ && isTrackerAligned();
    const uint16_t primary = aligned ? TFT_GREEN : TFT_CYAN;
    const uint16_t secondary = aligned ? GREEN : BLUE;
    trackerSprite_.drawRect(0, 0, width, height, TFT_WHITE);
    trackerSprite_.drawRect(1, 1, width - 2, height - 2, TFT_WHITE);
    trackerSprite_.drawRect(5, 5, width - 10, height - 10, CARD);
    for (int8_t offset = -1; offset <= 1; ++offset) {
      const uint16_t color = offset == 0 ? primary : secondary;
      trackerSprite_.drawBezier(106 + offset, 83, 101 + offset, 42,
                                121 + offset, 22, 150 + offset, 20, color);
      trackerSprite_.drawBezier(150 + offset, 20, 181 + offset, 21,
                                201 + offset, 43, 195 + offset, 84, color);
      trackerSprite_.drawBezier(106 + offset, 83, 105 + offset, 119,
                                119 + offset, 140, 135 + offset, 147, color);
      trackerSprite_.drawBezier(195 + offset, 84, 195 + offset, 119,
                                181 + offset, 140, 165 + offset, 147, color);
      trackerSprite_.drawBezier(135 + offset, 147, 137 + offset, 166,
                                137 + offset, 171, 124 + offset, 174, color);
      trackerSprite_.drawBezier(165 + offset, 147, 163 + offset, 166,
                                163 + offset, 171, 176 + offset, 174, color);
      trackerSprite_.drawBezier(124 + offset, 174, 82 + offset, 177,
                                65 + offset, 197, 60 + offset, 231, color);
      trackerSprite_.drawBezier(176 + offset, 174, 218 + offset, 177,
                                235 + offset, 197, 240 + offset, 231, color);
    }
    trackerSprite_.pushSprite(left, top);
  }

  void drawFaceEnrollmentProgress(uint32_t now) {
    constexpr int16_t x = 82;
    constexpr int16_t y = 367;
    constexpr int16_t width = 636;
    constexpr int16_t height = 34;
    int16_t progressWidth = 0;
    if (enrollmentFaceAligned_ && enrollmentFaceAlignedMs_ != 0) {
      const uint32_t elapsed = now - enrollmentFaceAlignedMs_;
      progressWidth = static_cast<int16_t>(
          min<uint32_t>(width, elapsed * width / FACE_ENROLLMENT_STABLE_MS));
      // Roughly 30 visual updates per second are enough for a smooth bar and
      // avoid large, rapid framebuffer writes on the RGB panel.
      progressWidth = (progressWidth / 4) * 4;
    }
    if (progressWidth == lastEnrollmentProgressWidth_) return;
    if (lastEnrollmentProgressWidth_ < 0 ||
        progressWidth < lastEnrollmentProgressWidth_) {
      display_.fillRect(x, y, width, height, BACKGROUND);
      display_.fillRect(80, 407, 640, 30, BACKGROUND);
      text(enrollmentFaceAligned_ ? "PLEASE DON'T MOVE"
                                  : "POSITION YOUR FACE INSIDE THE FRAME",
           400, 422, 1,
           enrollmentFaceAligned_ ? TFT_GREEN : TFT_ORANGE);
      lastEnrollmentProgressWidth_ = 0;
    }
    if (progressWidth > lastEnrollmentProgressWidth_) {
      display_.fillRect(x + lastEnrollmentProgressWidth_, y,
                        progressWidth - lastEnrollmentProgressWidth_, height,
                        GREEN);
    }
    lastEnrollmentProgressWidth_ = progressWidth;
  }

  void drawTest() {
    clear("ESD WRIST-STRAP TEST", TFT_CYAN);
    text(currentUser_.length() ? currentUser_.c_str() : "Identified user", 400,
         115, 2, TFT_CYAN);
    text("1. Insert the banana plug into the station", 400, 175, 2);
    text("2. Press and hold the tester button with your index finger", 400,
         220, 2);
    display_.drawRoundRect(150, 270, 500, 45, 12, MUTED);
    drawTestProgressBar(false, 0);
    lastTestProgressWidth_ = 0;
    drawFooter();
  }

  void drawTestProgress(uint32_t heldMs) {
    const uint32_t limited = heldMs > TEST_SAMPLE_DELAY_MS
                                 ? TEST_SAMPLE_DELAY_MS
                                 : heldMs;
    // Quantize the animation to about 30 frames per second. The RGB panel reads
    // continuously from PSRAM, so rewriting its framebuffer every 10 ms can
    // appear as a moving/rolling screen while the bar fills.
    constexpr uint32_t PROGRESS_FRAME_MS = 33;
    const uint32_t renderedMs =
        (limited >= TEST_SAMPLE_DELAY_MS)
            ? TEST_SAMPLE_DELAY_MS
            : (limited / PROGRESS_FRAME_MS) * PROGRESS_FRAME_MS;
    const int16_t progressWidth = static_cast<int16_t>(
        (renderedMs * 496) / TEST_SAMPLE_DELAY_MS);
    if (progressWidth != lastTestProgressWidth_) {
      drawTestProgressBar(true, progressWidth);
      lastTestProgressWidth_ = progressWidth;
    }
  }

  void drawTestProgressBar(bool active, int16_t progressWidth) {
    constexpr int16_t BAR_X = 152;
    constexpr int16_t BAR_Y = 272;
    constexpr int16_t BAR_WIDTH = 496;
    constexpr int16_t BAR_HEIGHT = 41;

    if (!active) {
      display_.fillRect(BAR_X, BAR_Y, BAR_WIDTH, BAR_HEIGHT, BACKGROUND);
      return;
    }

    // Update only the pixels that changed. Pushing the complete 496x41 sprite
    // for every animation frame competed with the RGB panel's continuous PSRAM
    // scanout and made the whole screen appear to shift. Incremental strips
    // reduce each update from roughly 40 KB to only a few hundred bytes.
    const int16_t previousWidth =
        lastTestProgressWidth_ > 0 ? lastTestProgressWidth_ : 0;
    if (progressWidth > previousWidth) {
      display_.fillRect(BAR_X + previousWidth, BAR_Y,
                        progressWidth - previousWidth, BAR_HEIGHT, MUTED);
    }

    // Transparent text keeps TESTING legible across both the filled and
    // unfilled portions without repainting the bar background.
    display_.setTextDatum(middle_center);
    display_.setTextColor(TFT_WHITE);
    display_.setTextSize(2);
    display_.drawString("TESTING", 400, 293);
  }

  void drawFailure() {
    clear(finalTestingError_ ? "TESTING ERROR" : "TEST NOT PASSED", RED);
    display_.fillCircle(400, 145, 48, RED);
    textOnBackground("!", 400, 145, 4, TFT_WHITE, RED);
    const char *reason = finalTestingError_ ? "Invalid tester signals. Try again." :
                         finalHigh_ ? "Result: HIGH" :
                         (finalLow_ ? "Result: LOW" : "Result: NOT OK");
    text(reason, 400, 215, 3, TFT_ORANGE);
    text("Try again, adjust or replace the wrist strap,", 400, 275, 2);
    text("or moisten the skin if necessary.", 400, 310, 2);
    button(265, 375, 270, 60, "TRY AGAIN", BLUE, 2);
    drawFooter();
  }

  void drawThanks() {
    clear("TEST PASSED", GREEN);
    display_.fillCircle(400, 145, 52, GREEN);
    textOnBackground("OK", 400, 145, 3, TFT_WHITE, GREEN);
    text("Thank you!", 400, 225, 3, TFT_GREEN);
    text("You are ready to start working at the bench!", 400, 275, 2);
    text("Returning to the welcome screen...", 400, 330, 1, MUTED);
    button(275, 365, 250, 55, "Finish now", CARD, 1);
    drawFooter();
  }

  void drawReportDateFilter(bool start) {
    clear(start ? "REPORT START DATE" : "REPORT END DATE", TFT_CYAN);
    const uint16_t year = start ? reportStartYear_ : reportEndYear_;
    const uint8_t month = start ? reportStartMonth_ : reportEndMonth_;
    const uint8_t day = start ? reportStartDay_ : reportEndDay_;
    const int16_t centers[] = {200, 400, 600};
    const char *labels[] = {"YEAR", "MONTH", "DAY"};
    const uint16_t values[] = {year, month, day};
    for (uint8_t i = 0; i < 3; ++i) {
      text(labels[i], centers[i], 120, 1, MUTED);
      button(centers[i] - 55, 145, 110, 55, "+", BLUE, 2);
      char value[8]; snprintf(value, sizeof(value), "%u", values[i]);
      text(value, centers[i], 245, 3, TFT_WHITE);
      button(centers[i] - 55, 285, 110, 55, "-", CARD, 2);
    }
    button(25, 375, 170, 55, "BACK", CARD, 1);
    button(605, 375, 170, 55, "NEXT", BLUE, 1);
    drawFooter();
  }

  void drawReportDateValues(bool start) {
    const uint16_t values[] = {
        start ? reportStartYear_ : reportEndYear_,
        start ? reportStartMonth_ : reportEndMonth_,
        start ? reportStartDay_ : reportEndDay_};
    const int16_t centers[] = {200, 400, 600};
    for (uint8_t i = 0; i < 3; ++i) {
      display_.fillRect(centers[i] - 70, 215, 140, 60, BACKGROUND);
      char value[8]; snprintf(value, sizeof(value), "%u", values[i]);
      text(value, centers[i], 245, 3, TFT_WHITE);
    }
  }

  void drawReportTimeRange() {
    clear("REPORT TIME RANGE", TFT_CYAN);
    const int16_t centers[] = {125, 305, 495, 675};
    const char *labels[] = {"START HOUR", "START MIN", "END HOUR", "END MIN"};
    const uint8_t values[] = {reportStartHour_, reportStartMinute_, reportEndHour_, reportEndMinute_};
    for (uint8_t i = 0; i < 4; ++i) {
      text(labels[i], centers[i], 120, 1, MUTED);
      button(centers[i] - 50, 145, 100, 55, "+", BLUE, 2);
      char value[4]; snprintf(value, sizeof(value), "%02u", values[i]);
      text(value, centers[i], 245, 3, TFT_WHITE);
      button(centers[i] - 50, 285, 100, 55, "-", CARD, 2);
    }
    button(25, 375, 170, 55, "BACK", CARD, 1);
    button(605, 375, 170, 55, "NEXT", BLUE, 1);
    drawFooter();
  }

  void drawReportTimeValues() {
    const int16_t centers[] = {125, 305, 495, 675};
    const uint8_t values[] = {reportStartHour_, reportStartMinute_, reportEndHour_, reportEndMinute_};
    for (uint8_t i = 0; i < 4; ++i) {
      display_.fillRect(centers[i] - 55, 215, 110, 60, BACKGROUND);
      char value[4]; snprintf(value, sizeof(value), "%02u", values[i]);
      text(value, centers[i], 245, 3, TFT_WHITE);
    }
  }

  void drawReportResultFilter() {
    clear("REPORT RESULT", TFT_CYAN);
    text("Select the test result to include", 400, 130, 2, MUTED);
    const char *labels[] = {"ALL", "OK", "HI", "LO", "NOT FINISHED"};
    const int16_t xs[] = {25, 180, 335, 490, 645};
    for (uint8_t i = 0; i < 5; ++i) button(xs[i], 185, 130, 80, labels[i], CARD, 1.3f);
    button(25, 375, 170, 55, "BACK", CARD, 1);
    drawFooter();
  }

  void drawReport() {
    clear("ESD TEST REPORT", TFT_CYAN);
    display_.setTextDatum(top_left);
    display_.setTextSize(1.2f);
    display_.setTextColor(TFT_CYAN, BACKGROUND);
    display_.drawString("DATE", 15, 132);
    display_.drawString("TIME", 92, 132);
    display_.drawString("IDENTIFIER", 145, 132);
    display_.drawString("NAME", 235, 132);
    display_.drawString("RESULT", 465, 132);
    if (sensorDisplayEnabled_) {
      display_.drawString("TEMP C", 550, 132);
      display_.drawString("RH %", 655, 132);
    }
    display_.drawFastHLine(12, 148, 776, MUTED);

    drawReportTable();
    button(35, 390, 170, 45, "BACK", CARD, 1);
    button(220, 390, 110, 45, "PREV", reportOffset_ > 0 ? BLUE : CARD, 1);
    button(350, 390, 110, 45, "NEXT",
           reportOffset_ + REPORT_ROWS < reportRecordCount_ ? BLUE : CARD, 1);
    if (reportRecordCount_ > 0) {
      button(590, 390, 180, 45,
             reportDeleteConfirmation_ ? "CONFIRM DELETE" : "DELETE ALL",
             reportDeleteConfirmation_ ? RED : CARD, 1);
    }
    drawFooter();
  }

  void drawReportTable() {
    if (!reportTableSpriteReady_) {
      // Low-memory fallback. Normal OPI-PSRAM builds use the off-screen path.
      display_.fillRect(10, 124, 780, 258, BACKGROUND);
      text("Report display buffer unavailable", 400, 240, 2, TFT_ORANGE);
      return;
    }

    // Compose the entire viewport in invisible PSRAM. Only the completed frame
    // is copied to the RGB framebuffer, so users never see a cleared table.
    reportTableSprite_.fillScreen(BACKGROUND);
    reportTableSprite_.setTextDatum(top_left);
    reportTableSprite_.setTextSize(1.2f);
    if (!sdCardReady_) {
      reportTableSprite_.setTextDatum(middle_center);
      reportTableSprite_.setTextSize(2);
      reportTableSprite_.setTextColor(TFT_ORANGE, BACKGROUND);
      reportTableSprite_.drawString("SD card unavailable", 390, 116);
    } else if (reportRecordCount_ == 0) {
      reportTableSprite_.setTextDatum(middle_center);
      reportTableSprite_.setTextSize(2);
      reportTableSprite_.setTextColor(MUTED, BACKGROUND);
      reportTableSprite_.drawString("No ESD test records yet", 390, 116);
    } else {
      File file = SD.open(REPORT_PATH, FILE_READ);
      uint16_t recordIndex = 0;
      uint8_t visibleRow = 0;
      bool header = true;
      while (file && file.available() && visibleRow < REPORT_ROWS) {
        String line = file.readStringUntil('\n');
        line.trim();
        if (header) {
          header = false;
          continue;
        }
        if (!line.length() || !reportLineMatchesFilters(line)) continue;
        if (recordIndex++ < reportOffset_) continue;

        const int16_t y = 13 + visibleRow * 34;
        if (visibleRow % 2 == 0)
          reportTableSprite_.fillRect(0, y - 6, 780, 30, CARD);
        reportTableSprite_.setTextColor(
            TFT_WHITE, visibleRow % 2 == 0 ? CARD : BACKGROUND);
        reportTableSprite_.drawString(
            reportField(line, 0).substring(5).c_str(), 5, y);
        reportTableSprite_.drawString(
            reportField(line, 1).substring(0, 5).c_str(), 82, y);
        reportTableSprite_.drawString(reportField(line, 2).c_str(), 135, y);
        String name = reportField(line, 3);
        if (name.length() > 25) name = name.substring(0, 25);
        reportTableSprite_.drawString(name.c_str(), 225, y);
        reportTableSprite_.drawString(reportField(line, 4).c_str(), 455, y);
        if (sensorDisplayEnabled_) {
          reportTableSprite_.drawString(reportField(line, 5).c_str(), 540, y);
          reportTableSprite_.drawString(reportField(line, 6).c_str(), 645, y);
        }
        ++visibleRow;
      }
      if (file) file.close();
    }

    char countText[48];
    snprintf(countText, sizeof(countText), "Rows %u-%u of %u",
             reportRecordCount_ ? reportOffset_ + 1 : 0,
             min<uint16_t>(reportOffset_ + REPORT_ROWS, reportRecordCount_),
             reportRecordCount_);
    reportTableSprite_.setTextDatum(middle_center);
    reportTableSprite_.setTextSize(1);
    reportTableSprite_.setTextColor(MUTED, BACKGROUND);
    reportTableSprite_.drawString(countText, 680, 212);
    reportTableSprite_.pushSprite(10, 150);
  }

  void drawStoredUsers() {
    clear("STORED USERS", TFT_CYAN);
    text("Select one user to remove", 400, 82, 1, MUTED);
    display_.setTextDatum(top_left);
    display_.setTextSize(1);
    display_.setTextColor(TFT_CYAN, BACKGROUND);
    display_.drawString("ID", 30, 108);
    display_.drawString("NAME", 285, 108);
    display_.drawString("FACIAL ID STORED", 610, 108);
    display_.drawFastHLine(20, 126, 760, MUTED);

    drawStoredUsersContent();
    drawFooter();
  }

  void drawStoredUsersContent() {
    if (!usersTableSpriteReady_) {
      display_.fillRect(20, 128, 760, 250, BACKGROUND);
      text("User display buffer unavailable", 400, 240, 2, TFT_ORANGE);
      return;
    }

    usersTableSprite_.fillScreen(BACKGROUND);
    usersTableSprite_.setTextDatum(top_left);
    usersTableSprite_.setTextSize(1);

    const uint8_t totalUsers = userCount();
    const uint8_t firstVisibleUser = storedUserPage_ * STORED_USER_ROWS;
    uint8_t usedUserIndex = 0;
    uint8_t visibleRow = 0;
    for (uint8_t index = 0; index < MAX_USERS; ++index) {
      if (!users_[index].used) continue;
      if (usedUserIndex++ < firstVisibleUser) continue;
      if (visibleRow >= STORED_USER_ROWS) break;
      const int16_t y = 15 + visibleRow * 34;
      const uint8_t position = firstVisibleUser + visibleRow;
      const uint16_t rowColor = position == storedUserSelected_
                                    ? BLUE
                                    : (visibleRow % 2 == 0 ? CARD : BACKGROUND);
      usersTableSprite_.fillRect(0, y - 6, 760, 30, rowColor);
      usersTableSprite_.setTextColor(TFT_WHITE, rowColor);
      String badge = users_[index].badge;
      if (badge.length() > 32) badge = badge.substring(0, 32);
      usersTableSprite_.drawString(badge.c_str(), 10, y);
      String name = userFullName(users_[index]);
      if (name.length() > 28) name = name.substring(0, 28);
      usersTableSprite_.drawString(name.c_str(), 265, y);
      char faceLabel[18];
      if (users_[index].faceId >= 0) {
        snprintf(faceLabel, sizeof(faceLabel), "YES (ID %d)", users_[index].faceId);
      } else {
        snprintf(faceLabel, sizeof(faceLabel), "NO");
      }
      usersTableSprite_.drawString(faceLabel, 590, y);
      ++visibleRow;
    }

    if (visibleRow == 0) {
      usersTableSprite_.setTextDatum(middle_center);
      usersTableSprite_.setTextSize(2);
      usersTableSprite_.setTextColor(MUTED, BACKGROUND);
      usersTableSprite_.drawString("No users stored", 380, 112);
    }
    char countLabel[24];
    const uint8_t firstShown = totalUsers == 0 ? 0 : firstVisibleUser + 1;
    const uint8_t lastShown = min<uint8_t>(firstVisibleUser + visibleRow,
                                           totalUsers);
    snprintf(countLabel, sizeof(countLabel), "%u-%u of %u users", firstShown,
             lastShown, totalUsers);
    usersTableSprite_.setTextDatum(middle_center);
    usersTableSprite_.setTextSize(1);
    usersTableSprite_.setTextColor(MUTED, BACKGROUND);
    usersTableSprite_.drawString(countLabel, 380, 237);
    usersTableSprite_.pushSprite(20, 128);

    // Controls are small and are refreshed independently from the table.
    button(20, 390, 140, 45, "BACK", CARD, 1);
    button(180, 390, 120, 45, "PREV", storedUserPage_ > 0 ? BLUE : CARD, 1);
    button(320, 390, 120, 45, "NEXT",
           firstVisibleUser + visibleRow < totalUsers ? BLUE : CARD, 1);
    if (pendingUserDeleteIndex_ >= 0) {
      button(470, 390, 300, 45, "SYNCING CAMERA...", BLUE, 1);
    } else if (storedUserSelected_ != NO_USER_SELECTION) {
      button(470, 390, 300, 45,
             userDeleteConfirmation_ ? "CONFIRM REMOVE" : "REMOVE USER",
             userDeleteConfirmation_ ? RED : CARD, 1);
    } else {
      button(470, 390, 300, 45, "REMOVE USER", TFT_DARKGREY, 1);
    }
  }

  void drawFooter() {
    display_.fillRect(0, 448, 800, 32, CARD);
    if (!sensorDisplayEnabled_) return;
    display_.setTextDatum(middle_center);
    display_.setTextSize(1);
    display_.setTextColor(MUTED, CARD);
    char footer[90];
    if (isnan(temperatureC_) || isnan(humidity_)) {
      snprintf(footer, sizeof(footer), "Temperature: -- C     Humidity: -- %%RH");
    } else {
      snprintf(footer, sizeof(footer), "Temperature: %.1f C     Humidity: %.1f %%RH",
               temperatureC_, humidity_);
    }
    display_.drawString(footer, 400, 464);
  }
};

//////////////////////////////////////////////////////////////////////////////////////////////////////////
