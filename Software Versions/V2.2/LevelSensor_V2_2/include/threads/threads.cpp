#include "LevelSensorV1.h"

using namespace ESPressio::Threads;

class LevelSensorThread : public Thread {
  protected:
    void OnInitialization() override {
      // Anything we need to do here prior to the Thread's Loop starting

      if (isRS485Input) {
        // Initialize Level Sensor Baud Rate
        setLevelSensorBaudRate();

        // Allow some time for initialization
        delay(2500);

        // Initialize Level Sensor Measure Range
        setLevelSensorMeasureRange();

        // Allow some time for initialization
        delay(2500);

        // Initialize Level Sensor Low Level
        setLevelSensorLowLevel();

        // Allow some time for initialization
        delay(2500);

        // Initialize Level Sensor High Level
        setLevelSensorHighLevel();

        // Allow some time for initialization
        delay(2500);

        // Initialize Level Sensor Rate Speed
        setLevelSensorRateSpeed();

        // Allow some time for initialization
        delay(2500);

        // Initialize Level Sensor Damping
        setLevelSensorDamping();
      }

      // Allow some time for initialization
      delay(1000);
    }

    void OnLoop() override {
      // Whatever we want to do within the Loop
      
      //CHECK LEVEL SENSOR BAUD RATE
      if (!baudRateWriteSuccess && isRS485Input && !analogConfigMode) {
        setLevelSensorBaudRate();
      }

      //CHECK LEVEL SENSOR MEASURE RANGE
      if (!measureRangeWriteSuccess && isRS485Input && !analogConfigMode) {
        setLevelSensorMeasureRange();
      }

      //CHECK LEVEL SENSOR LOW LEVEL
      if (!lowLevelWriteSuccess && isRS485Input && !analogConfigMode) {
        setLevelSensorLowLevel();
      }

      //CHECK LEVEL SENSOR HIGH LEVEL
      if (!highLevelWriteSuccess && isRS485Input && !analogConfigMode) {
        setLevelSensorHighLevel();
      }

      //CHECK LEVEL SENSOR RATE SPEED
      if (!rateSpeedWriteSuccess && isRS485Input && !analogConfigMode) {
        setLevelSensorRateSpeed();
      }

      //CHECK LEVEL SENSOR DAMPING
      if (!dampingWriteSuccess && isRS485Input && !analogConfigMode) {
        setLevelSensorDamping();
      }

      //POTENTIOMETER TESTING
      //if (!(testOverride || simulationMode)) {
        //sensorValue = readLevelSensorValue420mA();
        //displayIntLong((double)((sensorValue / sensorUnitsPerMeter) * wholeSensorUnitConversionValue));

        //checkRelayOneConditions(sensorValue / sensorUnitsPerMeter);
        //checkRelayTwoConditions(sensorValue / sensorUnitsPerMeter);
        //checkRelayThreeConditions(sensorValue / sensorUnitsPerMeter);
        //setAnalogOutputValue(sensorValue / sensorUnitsPerMeter);
      //}

      //LEVEL SENSOR READING
      currentLevelSensorReadMillis = millis();
      if ((!(testOverride || simulationMode || otaInProgress)) && (currentLevelSensorReadMillis - previousLevelSensorReadMillis >= levelSensorReadWaitInterval)) {
        previousLevelSensorReadMillis = currentLevelSensorReadMillis;
        if (analogConfigMode && analogConfigSelector == 4) {
          currentDepth = readAnalogInputValue();
          currentDepth = (currentDepth / 4095.0) * MAX_ANALOG_INPUT_VOLTS * 100.0; // Convert raw ADC value to voltage (0-3.2V range)
          currentDepth = ((currentDepth / 100.0) / AI_RESISTOR_VALUE) * 1000.0 * 100.0;
        } else if (isRS485Input) {
          currentDepth = readLevelSensorValueRS485();
        } else {
          currentDepth = readLevelSensorValue420mA();
        }
      }
      
      delay(10);
    }
};