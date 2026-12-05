#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <nrf_gpio.h>
#include <stdio.h>

#include "MotionDetector.h"

namespace {

constexpr uint8_t kImuAddress = 0x6A;
constexpr uint8_t kWhoAmI = 0x0F;
constexpr uint8_t kAccelControl = 0x10;
constexpr uint8_t kGyroControl = 0x11;
constexpr uint8_t kInterfaceControl = 0x12;
constexpr uint8_t kGyroOutputStart = 0x22;
constexpr uint32_t kLedDurationMs = 3000;

BLEUart alertService;
MotionDetector detector;
ImuSample eventWindow[kWindowSamples];
uint32_t nextSampleMs = 0;
uint32_t eventTimeMs = 0;
bool imuReady = false;
bool eventAvailable = false;
bool alertPending = false;
bool alertLedOn = false;

bool writeRegister(uint8_t reg, uint8_t value) {
    Wire1.beginTransmission(kImuAddress);
    Wire1.write(reg);
    Wire1.write(value);
    return Wire1.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t* data, uint8_t count) {
    Wire1.beginTransmission(kImuAddress);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0 || Wire1.requestFrom(kImuAddress, count) != count) {
        return false;
    }
    for (uint8_t i = 0; i < count; ++i) {
        data[i] = Wire1.read();
    }
    return true;
}

bool setupImu() {
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
    nrf_gpio_cfg(g_ADigitalPinMap[PIN_LSM6DS3TR_C_POWER], NRF_GPIO_PIN_DIR_OUTPUT,
                 NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL,
                 NRF_GPIO_PIN_H0H1, NRF_GPIO_PIN_NOSENSE);
    digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
    delay(20);

    Wire1.begin();
    Wire1.setClock(400000);
    uint8_t chipId = 0;
    return readRegisters(kWhoAmI, &chipId, 1) && chipId == 0x6A &&
           writeRegister(kInterfaceControl, 0x44) &&   // Block data update and auto-increment
           writeRegister(kAccelControl, 0x48) &&      // 104 Hz, +/-4 g
           writeRegister(kGyroControl, 0x48);         // 104 Hz, +/-1000 degrees/s
}

int16_t readAxis(const uint8_t* bytes) {
    return static_cast<int16_t>(uint16_t(bytes[0]) | (uint16_t(bytes[1]) << 8));
}

bool readImu(ImuSample& sample) {
    uint8_t data[12];
    if (!readRegisters(kGyroOutputStart, data, sizeof(data))) {
        return false;
    }
    for (size_t axis = 0; axis < 3; ++axis) {
        sample.axes[axis] = readAxis(data + 6 + 2 * axis);
        sample.axes[axis + 3] = readAxis(data + 2 * axis);
    }
    for (int16_t value : sample.axes) {
        if (value <= -32760 || value >= 32760) {
            return false;
        }
    }
    return true;
}

void setupBluetooth() {
    Bluefruit.autoConnLed(false);
    Bluefruit.begin();
    Bluefruit.setName("SynapSense");
    alertService.begin();

    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addService(alertService);
    Bluefruit.ScanResponse.addName();
    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(32, 244);
    Bluefruit.Advertising.setFastTimeout(30);
    Bluefruit.Advertising.start(0);
}

void recordEvent(uint32_t now) {
    detector.copyWindow(eventWindow);
    eventTimeMs = now;
    eventAvailable = true;
    alertPending = true;
    alertLedOn = true;
    digitalWrite(LED_RED, LOW);
}

void sendAlert() {
    if (!alertPending || !alertService.notifyEnabled()) {
        return;
    }
    char message[21];
    const int length = snprintf(message, sizeof(message), "Motion @%lus",
                                static_cast<unsigned long>(eventTimeMs / 1000));
    alertPending = alertService.write(reinterpret_cast<const uint8_t*>(message), length) !=
                   static_cast<size_t>(length);
}

void checkSerial() {
    if (!Serial.available() || Serial.read() != 'd') {
        return;
    }
    if (!eventAvailable) {
        Serial.println("No motion event saved.");
        return;
    }

    Serial.print("Event uptime (ms): ");
    Serial.println(eventTimeMs);
    Serial.println("ms_from_window_start,ax,ay,az,gx,gy,gz");
    for (size_t i = 0; i < kWindowSamples; ++i) {
        Serial.print(i * kSamplePeriodMs);
        for (int16_t value : eventWindow[i].axes) {
            Serial.print(',');
            Serial.print(value);
        }
        Serial.println();
    }
}

}

void setup() {
    Serial.begin(115200);
    pinMode(LED_RED, OUTPUT);
    pinMode(LED_BLUE, OUTPUT);
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_BLUE, HIGH);

    setupBluetooth();
    imuReady = setupImu();
    digitalWrite(LED_BLUE, imuReady ? HIGH : LOW);
    nextSampleMs = millis() + kSamplePeriodMs;
}

void loop() {
    const uint32_t now = millis();
    if (static_cast<int32_t>(now - nextSampleMs) >= 0) {
        if (now - nextSampleMs >= kSamplePeriodMs) {
            detector.discardWindow();
            nextSampleMs = now;
        }
        nextSampleMs += kSamplePeriodMs;

        if (imuReady) {
            ImuSample sample;
            const bool valid = readImu(sample);
            digitalWrite(LED_BLUE, valid ? HIGH : LOW);
            if (!valid) {
                detector.discardWindow();
            } else if (detector.addSample(sample)) {
                recordEvent(now);
            }
        }
        sendAlert();
    }

    if (alertLedOn && now - eventTimeMs >= kLedDurationMs) {
        digitalWrite(LED_RED, HIGH);
        alertLedOn = false;
    }
    checkSerial();
    delay(1);
}
