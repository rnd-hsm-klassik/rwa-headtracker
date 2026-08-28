#include "SparkFun_BNO080_Arduino_Library.h"
#include "sdkconfig.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include "utility/imumaths.h"
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Wire.h>
#include <math.h>

// Set to 1 for verbose serial output on the sensor/BLE hot path
#define DEBUGGING 0

// Set to 1 for a 5 s serial heartbeat (sensor reports since last beat,
// BNO080 reset count). cheap enough to leave on outside latency tests
#define DIAGNOSTICS 0

// Firmware version, bump together with CHANGELOG.md
#define FW_VERSION "0.2.1"

//************************************************************************/
// Sparkfun BNO080 Orientation Sensor
//************************************************************************/

BNO080 bno080;
unsigned long imuSampleCount = 0; // sensor reports since last heartbeat
unsigned long notifyCount = 0;    // BLE notifies sent since last heartbeat
unsigned int imuResets = 0;       // spontaneous BNO080 resets seen

// A BNO080 reset wipes its report configuration, so both setup() and the
// reset self-healing in loop() must go through here.
void enableImuReports() {
    bno080.enableARVRStabilizedRotationVector(10);
    bno080.enableLinearAccelerometer(10);
    // Kommt anscheinend mit LinearAccelerometer in Konflikt - getrennt testen
    // bno080.enableStepCounter(500);
}

#define BUF_LEN 20
byte byteBuffer[BUF_LEN];
char charBuffer[BUF_LEN] = {0x00};
// Per-unit BLE name: tools/flash.sh injects -DDEVICE_NAME="<name>" from
// tools/known-boards.txt. The fallback below is deliberately not a real
// unit name, so a plain IDE build is recognizable in a BLE scan.
#ifndef DEVICE_NAME
#define DEVICE_NAME "rwaht00"
#endif
String deviceName = DEVICE_NAME;

//************************************************************************/
// Bluethooth Setup
//************************************************************************/

// Deactivate brown out detection
#undef ESP_ERROR_CHECK
#define ESP_ERROR_CHECK(x)                                                \
do {                                                                      \
    esp_err_t rc = (x);                                                   \
    if (rc != ESP_OK) {                                                   \
        ESP_LOGE("err", "esp_err_t = %d", rc);                            \
        assert(0 && #x);                                                  \
    }                                                                     \
} while (0);

//=========================================================================

BLECharacteristic *pCharacteristicTracking;
bool deviceConnected = false;
uint8_t value = 0;

#define SERVICE_UUID          "713D0000-503E-4C75-BA94-3148F18D941E"
#define CHARACTERISTIC_UUID   "713D0002-503E-4C75-BA94-3148F18D941E"

class MyCharacteristicCallbacks : public BLECharacteristicCallbacks {
    // Here I get the commands from the App (client)
    void onWrite(BLECharacteristic *pCharacteristicTracking) {
        String value = pCharacteristicTracking->getValue();

        if (value.length() > 0) {
            Serial.println("*********");
            Serial.print("New value: ");
            for (int i = 0; i < value.length(); i++)
            Serial.print(value[i]);
            Serial.println();
            Serial.println("*********");
        }
    }
};

class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer *pServer) { deviceConnected = true; };
    void onDisconnect(BLEServer *pServer) {
        deviceConnected = false;
        BLEDevice::startAdvertising(); // resume so the app can reconnect
    }
};

const int LED_PIN = 13;  // Onboard red LED, shows status (see updateStatusLed)
const int BAT_PIN = A13; // Messure half the battery voltage
float batVoltage = 0;

// Low-battery detection with hysteresis, so the LED does not flicker
// between modes as the reading wobbles under radio load
const float LOW_BATT_TRIP_V = 3.30;
const float LOW_BATT_CLEAR_V = 3.40;
const unsigned long BATT_SAMPLE_INTERVAL_MS = 10000;
bool lowBattery = false;

void updateBatteryStatus() {
    static unsigned long lastSampleMs = 0;
    if (millis() - lastSampleMs < BATT_SAMPLE_INTERVAL_MS)
        return;
    lastSampleMs = millis();

    batVoltage = 0.002 * analogRead(BAT_PIN);
    if (batVoltage < LOW_BATT_TRIP_V)
        lowBattery = true;
    else if (batVoltage > LOW_BATT_CLEAR_V)
        lowBattery = false;
}

// Status LED: off = connected and battery ok, 1 s blink = waiting for a
// BLE connection, 100 ms blink = low battery (wins over the wait blink).
// Non-blocking: never delay in here.
void updateStatusLed() {
    static unsigned long lastToggleMs = 0;
    static bool ledOn = false;

    unsigned long blinkIntervalMs;
    if (lowBattery)
        blinkIntervalMs = 100;
    else if (!deviceConnected)
        blinkIntervalMs = 1000;
    else {
        if (ledOn) {
            ledOn = false;
            digitalWrite(LED_PIN, LOW);
        }
        return;
    }

    if (millis() - lastToggleMs >= blinkIntervalMs) {
        lastToggleMs = millis();
        ledOn = !ledOn;
        digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
    }
}

void setup(void) {
    // Deactivate brown out detection
    // WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); //disable brownout detector

    Serial.begin(115200);
    Serial.println("BNO080 ESP32 Headtracker v" FW_VERSION);

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    Wire.begin();
    Wire.setClock(400000); // Increase I2C data rate to 400kHz

    // Activate IMU functionalities
    bno080.begin();

    // bno080.calibrateAll();
    enableImuReports();

    Serial.println(F("Rotation vector enabled"));
    Serial.println(F("Linear Accelerometer enabled"));
    Serial.println(F("Step counter enabled"));
    Serial.println(F("Output in form yaw, pitch, lin_accel_z, step_count and in new line accuracy"));

    delay(1000);

    // Bluetooth Setup
    Serial.println("1- Download and install an BLE scanner app in your phone");
    Serial.println("2- Scan for BLE devices in the app");
    Serial.println("3- Connect to BNO080 ESP32 Headtracker");
    Serial.println("4- Go to CUSTOM CHARACTERISTIC in CUSTOM SERVICE and write something");
    Serial.println("5- See the magic =)");

    batVoltage = 0.002 * analogRead(BAT_PIN);
    lowBattery = batVoltage < LOW_BATT_TRIP_V;
    Serial.print("Battery: ");
    Serial.print(batVoltage);
    Serial.println(" V");
    // TODO: Buzzer peep tone while low power

    BLEDevice::init(deviceName.c_str());
    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    BLEService *pService = pServer->createService(SERVICE_UUID);

    pCharacteristicTracking = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_NOTIFY |
        BLECharacteristic::PROPERTY_INDICATE
    );

    // https://www.bluetooth.com/specifications/gatt/viewer?attributeXmlFile=org.bluetooth.descriptor.gatt.client_characteristic_configuration.xml
    // Create a BLE Descriptor
    pCharacteristicTracking->addDescriptor(new BLE2902());
    pCharacteristicTracking->setCallbacks(new MyCharacteristicCallbacks());
    pCharacteristicTracking->setValue(deviceName.c_str());
    pService->start();

    BLEAdvertising *pAdvertising = pServer->getAdvertising();
    // Advertise the tracker service UUID: RWA Player's scan FILTERS on it
    // (required so discovery works while the app is backgrounded), so
    // without it the Player never sees the unit at all - only unfiltered
    // scanners like RWA Creator do. The name moves to the scan response
    // (flags + one 128-bit UUID nearly fill the 31 B advertisement), same
    // pattern as the rtk-rover firmware.
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    // Ask the central for a short connection interval; iOS otherwise
    // defaults to ~30 ms, which dominates the latency budget.
    pAdvertising->setMinPreferred(0x06); // 6 x 1.25 ms = 7.5 ms
    pAdvertising->setMaxPreferred(0x24); // 36 x 1.25 ms = 45 ms
    pAdvertising->start();
}

bool disconnectedMessage = false;
enum dataFormat {
    stringFormat, // current format
    byteFormat,
    oscFormat,
    customFormat

};

dataFormat currentDataFormat = stringFormat;
/* To Do */
// dataFormat currentDataFormat = byteFormat;
// dataFormat currentDataFormat = oscFormat;
// dataFormat currentDataFormat = customFormat;

void loop(void) {

    updateBatteryStatus();
    updateStatusLed();

    // Self-healing: a spontaneous BNO080 reset silently wipes the report
    // configuration and the stream stops. hasReset() is a cached flag
    // (set while packets are parsed, reading it costs no I2C).
    if (bno080.hasReset()) {
        imuResets++;
        Serial.println(F("BNO080 reset detected, re-enabling reports"));
        enableImuReports();
    }

#if DIAGNOSTICS
    static unsigned long lastHeartbeatMs = 0;
    if (millis() - lastHeartbeatMs >= 5000) {
        lastHeartbeatMs = millis();
        Serial.printf("hb up=%lus samples=%lu notifies=%lu resets=%u "
                      "connected=%d heap=%u minheap=%u\n",
                      millis() / 1000, imuSampleCount, notifyCount, imuResets,
                      deviceConnected, ESP.getFreeHeap(), ESP.getMinFreeHeap());
        imuSampleCount = 0;
        notifyCount = 0;
    }
#endif

    if (deviceConnected == true) {
        disconnectedMessage = false;

        // Getting sensor data

        switch (currentDataFormat) {
            case byteFormat:
            // Serial.println("sending byte format");
            break;

            case stringFormat:
            // Serial.println("sending string format");
            sendingInStringFormat();
            break;

            case oscFormat:
            // Serial.println("sending osc format");
            break;

            case customFormat:
            // Serial.println("sending custom format");
            break;

            default:
            Serial.println("error: undefined data transfer format");
            break;
        }

    } else {
        if (disconnectedMessage == false) {
            Serial.println("not connected\n...\n");
            disconnectedMessage = true;
        }
    }

    // Poll at 1 ms: with 100 Hz sensor reports, a 10 ms delay added up to
    // 10 ms of sampling jitter on top of each report interval.
    delay(1);
}

/*
roll  = Mathf.Atan2(2*y*w - 2*x*z, 1 - 2*y*y - 2*z*z);
pitch = Mathf.Atan2(2*x*w - 2*y*z, 1 - 2*x*x - 2*z*z);
yaw   =  Mathf.Asin(2*x*y + 2*z*w);
*/

void sendingInStringFormat() {
    // TODO: Separate getting values from sending values

    if (bno080.dataAvailable() == true) {
        imuSampleCount++;
        // Pace notifies to the BLE connection interval: notifying faster
        // than the link delivers only queues stale samples in the BT stack.
        // Skipped reports are still drained by dataAvailable() above, so
        // the next notify always carries the freshest values.
        static unsigned long lastNotifyMs = 0;
        if (millis() - lastNotifyMs < 12)
            return;
        lastNotifyMs = millis();

        float quatI = bno080.getQuatI();
        float quatJ = bno080.getQuatJ();
        float quatK = bno080.getQuatK();
        float quatReal = bno080.getQuatReal();

        imu::Quaternion quat = imu::Quaternion(quatReal, quatI, quatJ, quatK);
        quat.normalize();
        imu::Vector<3> q_to_euler = quat.toEuler();

        int yaw_degrees, pitch_degrees;
        float yaw_degrees_f, pitch_degrees_f, lin_accel_z_f;
        float yaw = q_to_euler.x();

        yaw_degrees_f = yaw * -180.0 / M_PI; // conversion to degrees
        if (yaw_degrees_f < 0)
        yaw_degrees_f += 360.0; // convert negative to positive angles
        yaw_degrees = (int)(round(yaw_degrees_f));

        float pitch = q_to_euler.z();
        pitch_degrees_f = pitch * -180.0 / M_PI;
        // if( pitch_degrees < 0 )
        //   pitch_degrees += 180.0; // convert negative to positive angles
        pitch_degrees = (int)(round(pitch_degrees_f));

        lin_accel_z_f = bno080.getLinAccelZ(); // float

        unsigned int steps = 0;
        // steps = bno080.getStepCount();

        // Data package: same "yaw pitch lin_accel_z steps" wire format as
        // the String version, without per-sample heap allocations
        char dataStr[24];
        snprintf(dataStr, sizeof(dataStr), "%d %d %.2f %u",
                 yaw_degrees, pitch_degrees, lin_accel_z_f, steps);
        // Send data
        pCharacteristicTracking->setValue((uint8_t *)dataStr, strlen(dataStr));
        // Say here is new data
        pCharacteristicTracking->notify();
        notifyCount++;

#if DEBUGGING
        Serial.println(dataStr);
        Serial.print(F("QuatRadianAccuracy: "));
        Serial.println(bno080.getQuatRadianAccuracy(), 2);
#endif
    }
}

//************************************************************************/
// Display sensor calibration status
//************************************************************************/

/*
void displayCalStatus(void) {
    // Get the four calibration values (0..3)
    // Any sensor data reporting 0 should be ignored,
    // 3 means 'fully calibrated"
    uint8_t system, gyro, accel, mag;
    system = gyro = accel = mag = 0;
    bno.getCalibration(&system, &gyro, &accel, &mag);

    // The data should be ignored until the system calibration is > 0
    Serial.print("\t");
    if (!system) {
        Serial.print("! ");
    }

    // Display the individual values
    Serial.print("Sys:");
    Serial.print(system, DEC);
    Serial.print(" G:");
    Serial.print(gyro, DEC);
    Serial.print(" A:");
    Serial.print(accel, DEC);
    Serial.print(" M:");
    Serial.println(mag, DEC);
}
*/
