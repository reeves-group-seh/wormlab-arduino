#include "Motor.h"

static constexpr uint8_t X_LEFT_DIRECTION = HIGH;
static constexpr uint8_t X_RIGHT_DIRECTION = LOW;
static constexpr uint8_t Y_UP_DIRECTION = HIGH;
static constexpr uint8_t Y_DOWN_DIRECTION = LOW;

Motor::Motor(
    const uint8_t xDirectionPin,
    const uint8_t xPulsePin,
    const uint8_t yDirectionPin,
    const uint8_t yPulsePin
)
    : xAxis_(xDirectionPin, xPulsePin), yAxis_(yDirectionPin, yPulsePin) {}

void Motor::init() {
    xAxis_.init();
    yAxis_.init();
    isInitialized_ = true;
}

Motor::StartError Motor::startMove(
    const unsigned long nowMillis,
    const unsigned long nowMicros,
    const unsigned long steps,
    const unsigned long stepIntervalMicros,
    const XDirection xDirection,
    const YDirection yDirection
) {
    // sanity checks
    if (steps == 0) { return StartError::INVALID_STEPS; }
    if ((stepIntervalMicros < MIN_STEP_INTERVAL_MICROS) ||
        (stepIntervalMicros > MAX_STEP_INTERVAL_MICROS)) {
        return StartError::INVALID_INTERVAL;
    }
    if (xDirection == XDirection::NONE && yDirection == YDirection::NONE) {
        return StartError::INVALID_DIRECTION;
    }
    if (!isInitialized_) { return StartError::NOT_INITIALIZED; }
    if (isMoving_) { return StartError::MOVING; }
    if (hasResult_) { return StartError::RESULT_PENDING; }

    // set directions
    setDirections(xDirection, yDirection);

    // update state values
    isMoving_ = true;
    movement_ = {
        .stepsRequested = steps,
        .stepsCompleted = 0,
        .stepIntervalMicros = stepIntervalMicros,
        .startMillis = nowMillis,
        .lastStepMicros = nowMicros,
        .xDirection = xDirection,
        .yDirection = yDirection,
    };

    return StartError::OK;
}

Motor::StartError Motor::startJog(
    const unsigned long nowMillis,
    const unsigned long nowMicros,
    const unsigned long stepIntervalMicros,
    const XDirection xDirection,
    const YDirection yDirection
) {
    // sanity checks
    if ((stepIntervalMicros < MIN_STEP_INTERVAL_MICROS) ||
        (stepIntervalMicros > MAX_STEP_INTERVAL_MICROS)) {
        return StartError::INVALID_INTERVAL;
    }
    if (xDirection == XDirection::NONE && yDirection == YDirection::NONE) {
        return StartError::INVALID_DIRECTION;
    }
    if (!isInitialized_) { return StartError::NOT_INITIALIZED; }
    if (isMoving_) { return StartError::MOVING; }
    if (hasResult_) { return StartError::RESULT_PENDING; }

    // set directions
    setDirections(xDirection, yDirection);

    // update state values
    isMoving_ = true;
    movement_ = {
        .stepsRequested = 0,
        .stepsCompleted = 0,
        .stepIntervalMicros = stepIntervalMicros,
        .startMillis = nowMillis,
        .lastStepMicros = nowMicros,
        .xDirection = xDirection,
        .yDirection = yDirection,
    };

    return StartError::OK;
}

void Motor::stop(const unsigned long nowMillis, const EndReason reason) {
    // ensure moving
    if (!isMoving_) { return; }

    // update state
    finishMovement(reason, nowMillis);
}

void
Motor::update(const unsigned long nowMillis, const unsigned long nowMicros) {
    if (!isMoving_) { return; }

    // update if enough time elapsed
    if (nowMicros - movement_.lastStepMicros >= movement_.stepIntervalMicros) {
        // update step time
        movement_.lastStepMicros = nowMicros;

        // perform step
        if (movement_.xDirection != XDirection::NONE) { xAxis_.startStep(); }
        if (movement_.yDirection != YDirection::NONE) { yAxis_.startStep(); }
        delayMicroseconds(STEP_PULSE_MICROS);
        if (movement_.xDirection != XDirection::NONE) { xAxis_.stopStep(); }
        if (movement_.yDirection != YDirection::NONE) { yAxis_.stopStep(); }

        // record step
        movement_.stepsCompleted++;
        switch (movement_.xDirection) {
            case XDirection::LEFT : {
                xPos_--;
                break;
            }
            case XDirection::RIGHT : {
                xPos_++;
                break;
            }
            default : {
                break;
            }
        }
        switch (movement_.yDirection) {
            case YDirection::UP : {
                yPos_++;
                break;
            }
            case YDirection::DOWN : {
                yPos_--;
                break;
            }
            default : {
                break;
            }
        }

        // update state
        if (movement_.stepsRequested !=
            0 &&
            movement_.stepsCompleted >= movement_.stepsRequested) {
            finishMovement(EndReason::COMPLETED, nowMillis);
        }
    }
}

bool Motor::takeMovementResult(MovementResult & result) {
    // ensure result exists
    if (!hasResult_) { return false; }

    // pass result to caller
    result = result_;

    // update state
    hasResult_ = false;
    result_ = {};

    return true;
}

Motor::Axis::Axis(const uint8_t directionPin, const uint8_t pulsePin)
    : directionPin_(directionPin), pulsePin_(pulsePin) {}

void Motor::Axis::init() const {
    pinMode(directionPin_, OUTPUT);
    pinMode(pulsePin_, OUTPUT);
}

void Motor::Axis::setDirection(const uint8_t direction) const {
    digitalWrite(directionPin_, direction);
}

void Motor::Axis::startStep() const {
    digitalWrite(pulsePin_, HIGH);
}

void Motor::Axis::stopStep() const {
    digitalWrite(pulsePin_, LOW);
}

void
Motor::finishMovement(const EndReason reason, const unsigned long nowMillis) {
    // update state
    hasResult_ = true;
    result_ = {
        .jog = movement_.stepsRequested == 0,
        .endReason = reason,
        .steps = movement_.stepsCompleted,
        .stepIntervalMicros = movement_.stepIntervalMicros,
        .startMillis = movement_.startMillis,
        .endMillis = nowMillis,
        .xDirection = movement_.xDirection,
        .yDirection = movement_.yDirection,
    };

    isMoving_ = false;
    movement_ = {};
}

void Motor::setDirections(
    const XDirection xDirection,
    const YDirection yDirection
) const {
    // set directions
    switch (xDirection) {
        case XDirection::LEFT : {
            xAxis_.setDirection(X_LEFT_DIRECTION);
            break;
        }
        case XDirection::RIGHT : {
            xAxis_.setDirection(X_RIGHT_DIRECTION);
            break;
        }
        default : {
            break;
        }
    }
    switch (yDirection) {
        case YDirection::UP : {
            yAxis_.setDirection(Y_UP_DIRECTION);
            break;
        }
        case YDirection::DOWN : {
            yAxis_.setDirection(Y_DOWN_DIRECTION);
            break;
        }
        default : {
            break;
        }
    }
}
