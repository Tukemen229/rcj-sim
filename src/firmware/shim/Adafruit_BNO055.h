// IMU（BNO055）の代役。向きはシミュレーターのコンパス値を返す。
#pragma once
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <utility/imumaths.h>

typedef enum {
    OPERATION_MODE_CONFIG = 0x00,
    OPERATION_MODE_IMUPLUS = 0x08,
    OPERATION_MODE_NDOF = 0x0C
} adafruit_bno055_opmode_t;

class Adafruit_BNO055 {
public:
    typedef enum {
        VECTOR_ACCELEROMETER = 0x08,
        VECTOR_MAGNETOMETER = 0x0E,
        VECTOR_GYROSCOPE = 0x14,
        VECTOR_EULER = 0x1A,
        VECTOR_LINEARACCEL = 0x28,
        VECTOR_GRAVITY = 0x2E
    } adafruit_vector_type_t;

    Adafruit_BNO055(int32_t = -1, uint8_t = 0x28, TwoWire* = nullptr) {}
    bool begin(adafruit_bno055_opmode_t = OPERATION_MODE_NDOF) { return true; }
    // VECTOR_EULER のとき x = 向き（0〜360 度、時計回りがプラス）。ほかの種類は 0 を返す
    imu::Vector<3> getVector(adafruit_vector_type_t type);
    // orientation.x = 向き（getVector(VECTOR_EULER) の x と同じ）
    bool getEvent(sensors_event_t* event) {
        if (event) event->orientation.x = (float)getVector(VECTOR_EULER).x();
        return true;
    }
};
