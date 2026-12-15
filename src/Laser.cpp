#include "Laser.h"

Laser::Laser(const uint8_t laserPin) : laserPin_(laserPin) {}

void Laser::init() {
    // setup outputs
    pinMode(laserPin_, OUTPUT);
    digitalWrite(laserPin_, LOW);

    // set state
    isInitialized_ = true;
}

Laser::StartError Laser::startFire(
    const unsigned long nowMillis,
    const unsigned long durationMillis
) {
    // sanity checks
    if (durationMillis == 0 || durationMillis > MAX_FIRE_DURATION_MILLIS) {
        return StartError::INVALID_DURATION;
    }
    if (!isInitialized_) { return StartError::NOT_INITIALIZED; }
    if (isFiring_) { return StartError::FIRING; }
    if (hasResult_) { return StartError::RESULT_PENDING; }

    // start fire
    digitalWrite(laserPin_, HIGH);

    // update private values
    isFiring_ = true;
    fire_ = {
        .durationMillis = durationMillis,
        .startMillis = nowMillis,
    };

    return StartError::OK;
}

void Laser::stop(const unsigned long nowMillis) {
    // ensure firing
    if (!isFiring_) { return; }

    // update state
    finishFire(false, nowMillis);
}

void Laser::update(const unsigned long nowMillis) {
    // only update while firing
    if (!isFiring_) { return; }

    // update if enough time elapsed
    if (nowMillis - fire_.startMillis >= fire_.durationMillis) {
        finishFire(true, nowMillis);
    }
}

bool Laser::takeFireResult(FireResult & result) {
    // ensure result exists
    if (!hasResult_) { return false; }

    // pass result to caller
    result = result_;

    // update state
    hasResult_ = false;
    result_ = {};

    return true;
}

void Laser::finishFire(const bool completed, const unsigned long nowMillis) {
    // end fire
    digitalWrite(laserPin_, LOW);

    // update state
    hasResult_ = true;
    result_ = {
        .completed = completed,
        .startMillis = fire_.startMillis,
        .endMillis = nowMillis,
    };

    isFiring_ = false;
    fire_ = {};
}
