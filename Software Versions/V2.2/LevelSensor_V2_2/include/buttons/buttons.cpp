#include "LevelSensorV1.h"

void debounceBluetoothResetButton() {
  bluetoothActivateCurrentMillis = millis();
  analogConfigActivateCurrentMillis = millis();

  if (!digitalRead(bluetoothResetPin) && !boardTestMode) {
    bluetoothResetButtonPressed = true;
    if (bluetoothActivateCurrentMillis - bluetoothActivatePreviousMillis >= bluetoothActivateWaitInterval) {
      if (!bleOnDisplay && !analogConfigMode) {
        resetBluetooth();

        displayBLEOn();
        bleOnDisplay = true;
        bleOnDisplayCurrentMillis = millis();
        bleOnDisplayPreviousMillis = bleOnDisplayCurrentMillis;
      }

      if (analogConfigMode) {
        resetBoard();

        displayDone();
        bleOnDisplay = true;
        bleOnDisplayCurrentMillis = millis();
        bleOnDisplayPreviousMillis = bleOnDisplayCurrentMillis;

        bluetoothActivatePreviousMillis = bluetoothActivateCurrentMillis;
      }
    }
  } else {
    bluetoothActivatePreviousMillis = bluetoothActivateCurrentMillis;
  }

  if (digitalRead(bluetoothResetPin) && bluetoothResetButtonPressed) {
    bluetoothResetButtonPressed = false;
    
    if (analogConfigMode) {
      analogConfigModeTimeoutCurrentMillis = millis();
      analogConfigModeTimeoutPreviousMillis = analogConfigModeTimeoutCurrentMillis;

      analogConfigSelector++;
      if (analogConfigSelector > 4) {
        analogConfigSelector = 1;
      }

      switch (analogConfigSelector) {
        case 1:
          displayAnalogConfig20();
          analogOutput.setOutputLevel((uint16_t)((4095.0 / 20.0) * 20.0));
          break;
        case 2:
          displayAnalogConfig12();
          analogOutput.setOutputLevel((uint16_t)((4095.0 / 20.0) * 12.0));
          break;
        case 3:
          displayAnalogConfig4();
          analogOutput.setOutputLevel((uint16_t)((4095.0 / 20.0) * 4.0));
          break;
        case 4:
          analogOutput.setOutputLevel((uint16_t)((4095.0 / 20.0) * 0.0));
          break;
        default:
          break;
      }
    } else {
      analogConfigButtonPresses++;

      if (analogConfigButtonPresses >= 5) {
        stopBluetooth();
        
        analogConfigMode = true;

        display420ma();

        analogConfigSelector = 0;
        analogConfigButtonPresses = 0;

        analogConfigModeTimeoutCurrentMillis = millis();
        analogConfigModeTimeoutPreviousMillis = analogConfigModeTimeoutCurrentMillis;
      }

      analogConfigActivatePreviousMillis = analogConfigActivateCurrentMillis;
    }
  }

  if (analogConfigActivateCurrentMillis - analogConfigActivatePreviousMillis >= analogConfigActivateWaitInterval) {
    analogConfigButtonPresses = 0;
  }
}

void debounceAlarmTestButton() {
  if (digitalRead(alarmTestPin) && !alarmTestButtonPressed) {
    alarmTestButtonPressed = true;
    testOverride = true;
    boardTestSequence();
  }
  if (!digitalRead(alarmTestPin) && alarmTestButtonPressed) {
    alarmTestButtonPressed = false;
    testOverride = false;
    resetBoard();
  }
}

void debounceAlarmSilenceButton() {
  static unsigned long long previousButtonMillis = 0;
  static unsigned long long currentButtonMillis = 0;
  static const unsigned short alarmTestHoldInterval = 3000; // Hold Silence Button for 3 seconds to trigger Test Mode.
  static const unsigned short alarmTestSilenceHoldInterval = 6000; // Hold Silence Button for 6 seconds to silence the Alarm in Test Mode.
  static bool alarmTestSilenceActive = false;

  if (digitalRead(alarmSilencePin)) {
    currentButtonMillis = millis();
    if (!alarmSilenceButtonPressed) {
      previousButtonMillis = currentButtonMillis;
      alarmSilenceButtonPressed = true;
      silenceOverride = true;
      digitalWrite(alarmHornPin, LOW);
    }

    if (currentButtonMillis - previousButtonMillis >= alarmTestHoldInterval && !testOverride) {
      silenceOverride = false;
      testOverride = true;
      boardTestSequence();
    }

    if (currentButtonMillis - previousButtonMillis >= alarmTestSilenceHoldInterval && !alarmTestSilenceActive) {
      alarmTestSilenceActive = true;
      silenceOverride = true;
      digitalWrite(alarmHornPin, LOW);
    }
  }
  if (!digitalRead(alarmSilencePin) && alarmSilenceButtonPressed) {
    if (testOverride) {
      testOverride = false;
      resetBoard();
    }
    alarmSilenceButtonPressed = false;
    alarmTestSilenceActive = false;
    silenceOverride = false;
  }
}