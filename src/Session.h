#ifndef SESSION_H
#define SESSION_H

#include <Arduino.h>

#include "Framing.h"
#include "Laser.h"
#include "Link.h"
#include "Motor.h"
#include "Protocol.h"

/// The protocol's session layer: the handshake, command handling, and the
/// events reported for the motor and laser.
class Session {
  public:
    /// Time between `POS` frames while the motor is moving or the laser is
    /// firing.
    static constexpr unsigned long ACTIVE_POS_PERIOD_MILLIS = 50ul;

    /// Time between `POS` heartbeats while idle.
    static constexpr unsigned long IDLE_POS_PERIOD_MILLIS = 1000ul;

    /// How long the host may be silent before a movement is stopped.
    static constexpr unsigned long HOST_TIMEOUT_MILLIS = 500ul;

    /// Create a session over the given hardware and link.
    /// @param motor The motor to command.
    /// @param laser The laser to command.
    /// @param link The link to send frames over.
    Session(Motor & motor, Laser & laser, Link & link);

    /// Announce the device with an unsolicited `RDY`. Call once in `setup`.
    /// @param bootId This boot's random, non-zero boot ID.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    void begin(uint32_t bootId, unsigned long nowMillis);

    /// Collect finished fires and movements and queue their `END` frames. Call
    /// on every main loop iteration, after updating the motor and laser.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    void collectResults(unsigned long nowMillis);

    /// Handle a received, CRC-checked frame.
    /// @param body The decoded body, without CRC.
    /// @param length Number of bytes in `body`.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    /// @param nowMicros System clock time in microseconds (from calling
    /// `micros`).
    void handleFrame(
        const uint8_t * body,
        uint8_t length,
        unsigned long nowMillis,
        unsigned long nowMicros
    );

    /// Stop the motor if the host has been silent for `HOST_TIMEOUT_MILLIS`, so
    /// a lost host cannot leave the stage moving. The laser is left alone, since
    /// its fires are already bounded. Call on every main loop iteration, after
    /// handling received frames.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    void checkHostTimeout(unsigned long nowMillis);

    /// Queue a `POS` if one is due. Call on every main loop iteration.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    void updatePos(unsigned long nowMillis);

  private:
    /// The motor.
    Motor & motor_;

    /// The laser.
    Laser & laser_;

    /// The link.
    Link & link_;

    /// This boot's ID.
    uint32_t bootId_ = 0;

    /// The established session's ID, or 0 before the handshake.
    uint32_t sessionId_ = 0;

    /// The last command ID seen in this session.
    uint32_t lastCmdId_ = 0;

    /// Command ID of the motor's current or last movement.
    uint32_t motorCmdId_ = 0;

    /// Command ID of the laser's current or last fire.
    uint32_t laserCmdId_ = 0;

    /// Time the last valid frame was received from the host.
    unsigned long lastHostMillis_ = 0;

    /// Time of the last `POS` (or of the last idle-to-active transition).
    unsigned long lastPosMillis_ = 0;

    /// Whether the motor or laser was active at the last `updatePos`.
    bool wasActive_ = false;

    void handleHello(BodyReader & reader, unsigned long nowMillis);
    void handlePing(BodyReader & reader, unsigned long nowMillis);
    void handleStatus(BodyReader & reader, unsigned long nowMillis);
    void handleFire(BodyReader & reader, unsigned long nowMillis);
    void handleMove(
        BodyReader & reader,
        unsigned long nowMillis,
        unsigned long nowMicros
    );
    void handleJog(
        BodyReader & reader,
        unsigned long nowMillis,
        unsigned long nowMicros
    );
    void handleStop(BodyReader & reader, unsigned long nowMillis);

    /// Apply the session and command ID checks, consuming the ID if they pass.
    /// @param cmdId The received command ID.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    /// @returns `true` if the command may proceed, `false` if it was refused
    /// with a `NAK`.
    bool acceptCommandId(uint32_t cmdId, unsigned long nowMillis);

    /// Validate a motor direction pair, answering `NAK` if it is invalid.
    /// @returns `true` if the directions are valid.
    bool
    checkDirections(char x, char y, uint32_t cmdId, unsigned long nowMillis);

    /// Validate a step interval, answering `NAK` if it is out of range.
    /// @returns `true` if the interval is valid.
    bool checkInterval(
        uint32_t intervalMicros,
        uint32_t cmdId,
        unsigned long nowMillis
    );

    /// Answer a motor start: `ACK` on success, otherwise the mapped `NAK`.
    void replyMotorStart(
        Motor::StartError error,
        uint32_t cmdId,
        unsigned long nowMillis
    );

    void sendReady(unsigned long nowMillis);
    void sendAck(uint32_t cmdId, unsigned long nowMillis);
    void sendNak(
        uint32_t cmdId,
        Protocol::NakReason reason,
        unsigned long nowMillis
    );
};

#endif // SESSION_H
