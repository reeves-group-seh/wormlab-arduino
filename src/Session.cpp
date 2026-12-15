#include "Session.h"

using Protocol::MsgType;
using Protocol::NakReason;
using Protocol::StopTarget;

namespace {

/// Write the state snapshot shared by `RDY`, `INF` and `POS`: `mstate, lstate,
/// limits, x, y`.
void
putSnapshot(BodyWriter & writer, const Motor & motor, const Laser & laser) {
    writer.putChar(static_cast<char>(motor.state()));
    writer.putChar(static_cast<char>(laser.state()));
    writer.putU8(motor.limits());
    writer.putI32(motor.xPos());
    writer.putI32(motor.yPos());
}

bool isXDirection(const char value) {
    switch (static_cast<Motor::XDirection>(value)) {
        case Motor::XDirection::LEFT :
        case Motor::XDirection::RIGHT :
        case Motor::XDirection::NONE : return true;
        default : return false;
    }
}

bool isYDirection(const char value) {
    switch (static_cast<Motor::YDirection>(value)) {
        case Motor::YDirection::UP :
        case Motor::YDirection::DOWN :
        case Motor::YDirection::NONE : return true;
        default : return false;
    }
}

bool isStopTarget(const char value) {
    switch (static_cast<StopTarget>(value)) {
        case StopTarget::MOTOR :
        case StopTarget::LASER :
        case StopTarget::ALL : return true;
        default : return false;
    }
}

} // namespace

Session::Session(Motor & motor, Laser & laser, Link & link)
    : motor_(motor), laser_(laser), link_(link) {}

void Session::begin(const uint32_t bootId, const unsigned long nowMillis) {
    bootId_ = bootId;
    sendReady(nowMillis);
}

void Session::collectResults(const unsigned long nowMillis) {
    uint8_t payload[Protocol::MAX_PAYLOAD_BYTES];

    Motor::MovementResult movement;
    if (motor_.takeMovementResult(movement)) {
        BodyWriter writer{payload, sizeof(payload)};
        writer.putU32(motorCmdId_);
        writer.putU8(static_cast<uint8_t>(movement.endReason));
        writer.putU32(movement.startMillis);
        writer.putU32(movement.endMillis);
        writer.putU32(movement.steps);
        writer.putU32(movement.stepIntervalMicros);
        writer.putChar(static_cast<char>(movement.xDirection));
        writer.putChar(static_cast<char>(movement.yDirection));
        writer.putU8(motor_.limits());
        writer.putI32(motor_.xPos());
        writer.putI32(motor_.yPos());
        link_.queue(MsgType::END_M, payload, writer.length(), nowMillis, true);
    }

    Laser::FireResult fire;
    if (laser_.takeFireResult(fire)) {
        BodyWriter writer{payload, sizeof(payload)};
        writer.putU32(laserCmdId_);
        writer.putU8(fire.completed ? 1 : 0);
        writer.putU32(fire.startMillis);
        writer.putU32(fire.endMillis);
        link_.queue(MsgType::END_L, payload, writer.length(), nowMillis, true);
    }
}

void Session::handleFrame(
    const uint8_t * const body,
    const uint8_t length,
    const unsigned long nowMillis,
    const unsigned long nowMicros
) {
    // any frame that passed its CRC shows the host is still there
    lastHostMillis_ = nowMillis;

    // type and size checks
    const uint8_t type = body[0];
    const uint8_t expected = Protocol::hostBodyBytes(type);
    if (expected == 0) {
        link_.queueError(Protocol::ErrReason::TYPE, type, nowMillis);
        return;
    }
    if (length != expected) {
        link_.queueError(Protocol::ErrReason::SIZE, length, nowMillis);
        return;
    }

    // dispatch on the fields after the type byte
    BodyReader reader{body + 1, static_cast<uint8_t>(length - 1)};
    switch (static_cast<MsgType>(type)) {
        case MsgType::HEL : {
            handleHello(reader, nowMillis);
            break;
        }
        case MsgType::PIN : {
            handlePing(reader, nowMillis);
            break;
        }
        case MsgType::STA : {
            handleStatus(reader, nowMillis);
            break;
        }
        case MsgType::FIR : {
            handleFire(reader, nowMillis);
            break;
        }
        case MsgType::MOV : {
            handleMove(reader, nowMillis, nowMicros);
            break;
        }
        case MsgType::JOG : {
            handleJog(reader, nowMillis, nowMicros);
            break;
        }
        case MsgType::STP : {
            handleStop(reader, nowMillis);
            break;
        }
        default : {
            break;
        }
    }
}

void Session::checkHostTimeout(const unsigned long nowMillis) {
    if (!motor_.isMoving()) { return; }
    if (nowMillis - lastHostMillis_ < HOST_TIMEOUT_MILLIS) { return; }

    // report the movement now, so its `END` precedes the idle `POS`
    motor_.stop(nowMillis, Motor::EndReason::TIMEOUT);
    collectResults(nowMillis);
}

void Session::updatePos(const unsigned long nowMillis) {
    if (sessionId_ == 0) { return; }

    const bool active = motor_.isMoving() || laser_.isFiring();
    bool due = false;
    if (active && !wasActive_) {
        // the 20 Hz cadence starts from the beginning of the activity
        lastPosMillis_ = nowMillis;
    } else if (active) {
        due = nowMillis - lastPosMillis_ >= ACTIVE_POS_PERIOD_MILLIS;
    } else if (wasActive_) {
        // transition to fully idle
        due = true;
    } else {
        due = nowMillis - lastPosMillis_ >= IDLE_POS_PERIOD_MILLIS;
    }
    wasActive_ = active;
    if (!due) { return; }

    // a dropped POS is not retried; the next one is a period later
    lastPosMillis_ = nowMillis;
    uint8_t payload[Protocol::POS_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    putSnapshot(writer, motor_, laser_);
    link_.queue(MsgType::POS, payload, writer.length(), nowMillis, false);
}

void Session::handleHello(BodyReader & reader, const unsigned long nowMillis) {
    const uint16_t version = reader.getU16();
    const uint32_t sessionId = reader.getU32();

    if (sessionId_ != 0) {
        sendNak(0, NakReason::STATE, nowMillis);
        return;
    }
    if (version != Protocol::VERSION || sessionId == 0) {
        sendNak(0, NakReason::ARG, nowMillis);
        return;
    }

    sessionId_ = sessionId;
    lastCmdId_ = 0;
    lastPosMillis_ = nowMillis;
    wasActive_ = false;
    sendReady(nowMillis);
}

void Session::handlePing(BodyReader & reader, const unsigned long nowMillis) {
    uint8_t payload[Protocol::PON_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    writer.putU32(reader.getU32());
    link_.queue(MsgType::PON, payload, writer.length(), nowMillis, true);
}

void Session::handleStatus(BodyReader & reader, const unsigned long nowMillis) {
    uint8_t payload[Protocol::INF_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    writer.putU32(reader.getU32());
    putSnapshot(writer, motor_, laser_);
    link_.queue(MsgType::INF, payload, writer.length(), nowMillis, true);
}

void Session::handleFire(BodyReader & reader, const unsigned long nowMillis) {
    const uint32_t cmdId = reader.getU32();
    const uint32_t durationMillis = reader.getU32();
    if (!acceptCommandId(cmdId, nowMillis)) { return; }

    // argument checks
    if (durationMillis == 0) {
        sendNak(cmdId, NakReason::ARG, nowMillis);
        return;
    }
    if (durationMillis > Laser::MAX_FIRE_DURATION_MILLIS) {
        sendNak(cmdId, NakReason::RANGE, nowMillis);
        return;
    }

    // start
    switch (laser_.startFire(nowMillis, durationMillis)) {
        case Laser::StartError::OK : {
            laserCmdId_ = cmdId;
            sendAck(cmdId, nowMillis);
            break;
        }
        case Laser::StartError::FIRING :
        case Laser::StartError::RESULT_PENDING : {
            sendNak(cmdId, NakReason::BUSY, nowMillis);
            break;
        }
        case Laser::StartError::INVALID_DURATION : {
            sendNak(
                cmdId,
                durationMillis == 0 ? NakReason::ARG : NakReason::RANGE,
                nowMillis
            );
            break;
        }
        case Laser::StartError::NOT_INITIALIZED : {
            sendNak(cmdId, NakReason::STATE, nowMillis);
            break;
        }
    }
}

void Session::handleMove(
    BodyReader & reader,
    const unsigned long nowMillis,
    const unsigned long nowMicros
) {
    const uint32_t cmdId = reader.getU32();
    const uint32_t steps = reader.getU32();
    const uint32_t intervalMicros = reader.getU32();
    const char x = reader.getChar();
    const char y = reader.getChar();
    if (!acceptCommandId(cmdId, nowMillis)) { return; }

    // argument checks: every ARG check precedes every RANGE check
    if (!checkDirections(x, y, cmdId, nowMillis)) { return; }
    if (steps == 0) {
        sendNak(cmdId, NakReason::ARG, nowMillis);
        return;
    }
    if (!checkInterval(intervalMicros, cmdId, nowMillis)) { return; }

    // start
    const Motor::StartError error = motor_.startMove(
        nowMillis,
        nowMicros,
        steps,
        intervalMicros,
        static_cast<Motor::XDirection>(x),
        static_cast<Motor::YDirection>(y)
    );
    replyMotorStart(error, cmdId, nowMillis);
}

void Session::handleJog(
    BodyReader & reader,
    const unsigned long nowMillis,
    const unsigned long nowMicros
) {
    const uint32_t cmdId = reader.getU32();
    const uint32_t intervalMicros = reader.getU32();
    const char x = reader.getChar();
    const char y = reader.getChar();
    if (!acceptCommandId(cmdId, nowMillis)) { return; }

    // argument checks
    if (!checkDirections(x, y, cmdId, nowMillis)) { return; }
    if (!checkInterval(intervalMicros, cmdId, nowMillis)) { return; }

    // start
    const Motor::StartError error = motor_.startJog(
        nowMillis,
        nowMicros,
        intervalMicros,
        static_cast<Motor::XDirection>(x),
        static_cast<Motor::YDirection>(y)
    );
    replyMotorStart(error, cmdId, nowMillis);
}

void Session::handleStop(BodyReader & reader, const unsigned long nowMillis) {
    const uint32_t cmdId = reader.getU32();
    const char target = reader.getChar();
    if (!acceptCommandId(cmdId, nowMillis)) { return; }

    if (!isStopTarget(target)) {
        sendNak(cmdId, NakReason::ARG, nowMillis);
        return;
    }

    const StopTarget stopTarget = static_cast<StopTarget>(target);
    if (stopTarget != StopTarget::LASER) {
        motor_.stop(nowMillis, Motor::EndReason::STOPPED);
    }
    if (stopTarget != StopTarget::MOTOR) { laser_.stop(nowMillis); }
    sendAck(cmdId, nowMillis);

    // report the stopped actions now, so they cannot be reordered behind an
    // action that finishes on its own in a later iteration
    collectResults(nowMillis);
}

bool
Session::acceptCommandId(const uint32_t cmdId, const unsigned long nowMillis) {
    if (sessionId_ == 0) {
        sendNak(cmdId, NakReason::STATE, nowMillis);
        return false;
    }
    if (cmdId == lastCmdId_) {
        sendNak(cmdId, NakReason::DUP, nowMillis);
        return false;
    }
    if (cmdId < lastCmdId_) {
        sendNak(cmdId, NakReason::SEQ, nowMillis);
        return false;
    }
    lastCmdId_ = cmdId;
    return true;
}

bool Session::checkDirections(
    const char x,
    const char y,
    const uint32_t cmdId,
    const unsigned long nowMillis
) {
    const bool xNone = x == static_cast<char>(Motor::XDirection::NONE);
    const bool yNone = y == static_cast<char>(Motor::YDirection::NONE);
    const bool valid = isXDirection(x) && isYDirection(y) && !(xNone && yNone);
    if (!valid) { sendNak(cmdId, NakReason::ARG, nowMillis); }
    return valid;
}

bool Session::checkInterval(
    const uint32_t intervalMicros,
    const uint32_t cmdId,
    const unsigned long nowMillis
) {
    const bool tooShort = intervalMicros < Motor::MIN_STEP_INTERVAL_MICROS;
    const bool tooLong = intervalMicros > Motor::MAX_STEP_INTERVAL_MICROS;
    const bool valid = !tooShort && !tooLong;
    if (!valid) { sendNak(cmdId, NakReason::RANGE, nowMillis); }
    return valid;
}

void Session::replyMotorStart(
    const Motor::StartError error,
    const uint32_t cmdId,
    const unsigned long nowMillis
) {
    switch (error) {
        case Motor::StartError::OK : {
            motorCmdId_ = cmdId;
            sendAck(cmdId, nowMillis);
            break;
        }
        case Motor::StartError::MOVING :
        case Motor::StartError::RESULT_PENDING : {
            sendNak(cmdId, NakReason::BUSY, nowMillis);
            break;
        }
        case Motor::StartError::INVALID_STEPS :
        case Motor::StartError::INVALID_DIRECTION : {
            sendNak(cmdId, NakReason::ARG, nowMillis);
            break;
        }
        case Motor::StartError::INVALID_INTERVAL : {
            sendNak(cmdId, NakReason::RANGE, nowMillis);
            break;
        }
        case Motor::StartError::NOT_INITIALIZED : {
            sendNak(cmdId, NakReason::STATE, nowMillis);
            break;
        }
        case Motor::StartError::AT_LIMIT : {
            sendNak(cmdId, NakReason::LIMIT, nowMillis);
            break;
        }
    }
}

void Session::sendReady(const unsigned long nowMillis) {
    uint8_t payload[Protocol::RDY_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    writer.putU16(Protocol::VERSION);
    writer.putU32(sessionId_);
    writer.putU32(bootId_);
    putSnapshot(writer, motor_, laser_);
    link_.queue(MsgType::RDY, payload, writer.length(), nowMillis, true);
}

void Session::sendAck(const uint32_t cmdId, const unsigned long nowMillis) {
    uint8_t payload[Protocol::ACK_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    writer.putU32(cmdId);
    link_.queue(MsgType::ACK, payload, writer.length(), nowMillis, true);
}

void Session::sendNak(
    const uint32_t cmdId,
    const NakReason reason,
    const unsigned long nowMillis
) {
    uint8_t payload[Protocol::NAK_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    writer.putU32(cmdId);
    writer.putU8(static_cast<uint8_t>(reason));
    link_.queue(MsgType::NAK, payload, writer.length(), nowMillis, true);
}
