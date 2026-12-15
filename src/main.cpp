// std
#include <Arduino.h>

// local
#include "Laser.h"
#include "Link.h"
#include "Motor.h"
#include "Protocol.h"
#include "Session.h"

// pins
static constexpr uint8_t PIN_LASER = 9;
static constexpr uint8_t PIN_DIR_X = 12;
static constexpr uint8_t PIN_PUL_X = 8;
static constexpr uint8_t PIN_DIR_Y = 6;
static constexpr uint8_t PIN_PUL_Y = 7;

// unconnected analog pins, sampled for boot ID entropy
static constexpr uint8_t ENTROPY_PINS[] = {A0, A1, A2, A3, A4, A5, A6, A7};
static constexpr uint8_t ENTROPY_ROUNDS = 16;

// state
static Motor plane{PIN_DIR_X, PIN_PUL_X, PIN_DIR_Y, PIN_PUL_Y};
static Laser laser{PIN_LASER};
static Link serialLink{Serial};
static Session session{plane, laser, serialLink};

/// Generate a random, non-zero boot ID. Mixes ADC noise from floating pins and the timing jitter
/// of the conversions (FNV-1a), seeds the RNG with the result, and draws from it.
/// @returns The boot ID.
static uint32_t generateBootId() {
    uint32_t hash = 2166136261ul;
    const auto mix = [&hash](const uint32_t value) {
        for (uint8_t i = 0; i < 4; i++) {
            hash ^= static_cast<uint8_t>(value >> (8 * i));
            hash *= 16777619ul;
        }
    };

    uint32_t bootId = 0;
    while (bootId == 0) {
        for (uint8_t round = 0; round < ENTROPY_ROUNDS; round++) {
            for (const uint8_t pin : ENTROPY_PINS) {
                mix(static_cast<uint32_t>(analogRead(pin)));
                mix(micros());
            }
        }
        randomSeed(hash);
        bootId = (static_cast<uint32_t>(random(0x10000)) << 16) |
            static_cast<uint32_t>(random(0x10000));
    }
    return bootId;
}

void setup() {
    // initialize serial connection
    Serial.begin(Protocol::BAUD_RATE);

    // init state vars
    plane.init();
    laser.init();

    // announce the device
    session.begin(generateBootId(), millis());
}

void loop() {
    // current time, read once per iteration
    const unsigned long nowMillis = millis();
    const unsigned long nowMicros = micros();

    // 1. advance the hardware
    laser.update(nowMillis);
    plane.update(nowMillis, nowMicros);

    // 2. report finished actions before accepting new ones
    session.collectResults(nowMillis);

    // 3. handle at most one received frame
    const uint8_t * body = nullptr;
    uint8_t length = 0;
    if (serialLink.poll(nowMillis, body, length)) {
        session.handleFrame(body, length, nowMillis, nowMicros);
    }

    // 4. stop moving if the host has gone silent
    session.checkHostTimeout(nowMillis);

    // 5. telemetry
    session.updatePos(nowMillis);

    // 6. write at most one frame, never blocking
    serialLink.flush(nowMillis);
}
