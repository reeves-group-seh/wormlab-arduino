#ifndef LINK_H
#define LINK_H

#include <Arduino.h>

#include "Protocol.h"

/// The protocol's transport layer: receives and validates frames, and queues,
/// numbers and writes outbound frames without ever blocking.
class Link {
  public:
    /// Number of encoded frames the outbound queue can hold.
    static constexpr uint8_t QUEUE_SLOTS = 8;

    /// A disposable frame is dropped when more than this many slots are in use.
    static constexpr uint8_t PRESSURE_SLOTS = QUEUE_SLOTS / 2;

    /// Create a link over a serial port. Does not open the port.
    /// @param serial The serial port to talk over.
    Link(HardwareSerial & serial);

    /// Read received bytes until one complete frame is available. Frames that
    /// fail framing checks (size limit, COBS, length, CRC) are answered with
    /// `ERR` here and never returned.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    /// @param body Set to the decoded body (without CRC). Valid until the next
    /// call to `poll`.
    /// @param length Set to the length of `body`.
    /// @returns `true` if a valid frame was received, `false` otherwise.
    bool poll(unsigned long nowMillis, const uint8_t *& body, uint8_t & length);

    /// Number, encode and queue a device-to-host frame.
    /// @param type The message type.
    /// @param payload The fields after the common header.
    /// @param length Number of bytes in `payload`.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`); becomes `ts`.
    /// @param durable `false` for a disposable frame (`POS`), which is dropped
    /// without consuming a sequence number when the queue is under pressure.
    /// @returns `true` if the frame was queued, `false` if it was dropped.
    bool queue(
        Protocol::MsgType type,
        const uint8_t * payload,
        uint8_t length,
        unsigned long nowMillis,
        bool durable
    );

    /// Queue an `ERR` frame.
    /// @param reason The error reason.
    /// @param detail The reason-specific detail value.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    void queueError(
        Protocol::ErrReason reason,
        uint32_t detail,
        unsigned long nowMillis
    );

    /// Report any overflow, then write the oldest queued frame if it fits in
    /// the serial transmit buffer. Writes at most one frame and never blocks.
    /// Call once per main loop iteration.
    /// @param nowMillis System clock time in milliseconds (from calling
    /// `millis`).
    void flush(unsigned long nowMillis);

  private:
    /// An encoded frame, ready to write.
    struct Slot {
        uint8_t length;
        uint8_t bytes[Protocol::MAX_ENCODED_BYTES];
    };

    /// The serial port.
    HardwareSerial & serial_;

    /// Received bytes of the current, not yet delimited, frame.
    uint8_t rxBuffer_[Protocol::MAX_FRAME_BYTES];

    /// Number of bytes in `rxBuffer_`.
    uint8_t rxLength_ = 0;

    /// Whether received bytes are being discarded until the next delimiter.
    bool discarding_ = false;

    /// The outbound queue, a ring of encoded frames.
    Slot slots_[QUEUE_SLOTS];

    /// Index of the oldest queued frame.
    uint8_t head_ = 0;

    /// Number of queued frames.
    uint8_t count_ = 0;

    /// The sequence number of the next frame.
    uint32_t nextSeq_ = 1;

    /// Durable frames lost to overflow and not yet reported with `ERR OVF`.
    uint32_t lostFrames_ = 0;
};

#endif // LINK_H
