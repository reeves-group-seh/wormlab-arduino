#include "Link.h"

#include "Framing.h"

/// The shortest valid decoded frame: a type byte and the CRC.
static constexpr uint8_t MIN_DECODED_BYTES = 1 + Protocol::CRC_BYTES;

Link::Link(HardwareSerial & serial) : serial_(serial) {}

bool Link::poll(
    const unsigned long nowMillis,
    const uint8_t *& body,
    uint8_t & length
) {
    while (serial_.available() > 0) {
        const uint8_t byte = static_cast<uint8_t>(serial_.read());

        // resynchronize after an oversized frame
        if (discarding_) {
            if (byte == 0) { discarding_ = false; }
            continue;
        }

        // accumulate
        if (byte != 0) {
            rxBuffer_[rxLength_++] = byte;
            if (rxLength_ >= Protocol::MAX_FRAME_BYTES) {
                rxLength_ = 0;
                discarding_ = true;
                queueError(Protocol::ErrReason::SIZE, 0, nowMillis);
            }
            continue;
        }

        // ignore empty frames
        if (rxLength_ == 0) { continue; }

        // decode and check a delimited frame
        const uint8_t encodedLength = rxLength_;
        rxLength_ = 0;
        uint8_t decodedLength = 0;
        const bool decoded =
            cobsDecode(rxBuffer_, encodedLength, decodedLength);
        if (!decoded || decodedLength < MIN_DECODED_BYTES) {
            queueError(Protocol::ErrReason::FRAME, 0, nowMillis);
            return false;
        }
        const uint8_t bodyLength = decodedLength - Protocol::CRC_BYTES;
        BodyReader crcReader{rxBuffer_ + bodyLength, Protocol::CRC_BYTES};
        if (crc16(rxBuffer_, bodyLength) != crcReader.getU16()) {
            queueError(Protocol::ErrReason::FRAME, 0, nowMillis);
            return false;
        }

        body = rxBuffer_;
        length = bodyLength;
        return true;
    }

    return false;
}

bool Link::queue(
    const Protocol::MsgType type,
    const uint8_t * const payload,
    const uint8_t length,
    const unsigned long nowMillis,
    const bool durable
) {
    if (length > Protocol::MAX_PAYLOAD_BYTES) { return false; }

    // a disposable frame under pressure is dropped before it is numbered
    if (!durable && count_ > PRESSURE_SLOTS) { return false; }

    // a durable frame always consumes a sequence number
    const uint32_t seq = nextSeq_++;
    if (count_ >= QUEUE_SLOTS) {
        lostFrames_++;
        return false;
    }

    // header, payload, CRC
    uint8_t raw[Protocol::MAX_BODY_BYTES + Protocol::CRC_BYTES];
    BodyWriter writer{raw, sizeof(raw)};
    writer.putU8(static_cast<uint8_t>(type));
    writer.putU32(seq);
    writer.putU32(nowMillis);
    for (uint8_t i = 0; i < length; i++) { writer.putU8(payload[i]); }
    writer.putU16(crc16(raw, writer.length()));

    // encode into the next free slot
    Slot & slot = slots_[(head_ + count_) % QUEUE_SLOTS];
    slot.length = cobsEncode(raw, writer.length(), slot.bytes);
    count_++;
    return true;
}

void Link::queueError(
    const Protocol::ErrReason reason,
    const uint32_t detail,
    const unsigned long nowMillis
) {
    uint8_t payload[Protocol::ERR_BODY_BYTES - Protocol::HEADER_BYTES];
    BodyWriter writer{payload, sizeof(payload)};
    writer.putU8(static_cast<uint8_t>(reason));
    writer.putU32(detail);
    queue(Protocol::MsgType::ERR, payload, writer.length(), nowMillis, true);
}

void Link::flush(const unsigned long nowMillis) {
    // report overflow once there is room
    if (lostFrames_ != 0 && count_ < QUEUE_SLOTS) {
        const uint32_t lost = lostFrames_;
        lostFrames_ = 0;
        queueError(Protocol::ErrReason::OVF, lost, nowMillis);
    }

    // write whole frames only, and only when they fit
    if (count_ == 0) { return; }
    const Slot & slot = slots_[head_];
    if (serial_.availableForWrite() < static_cast<int>(slot.length)) { return; }
    serial_.write(slot.bytes, slot.length);
    head_ = (head_ + 1) % QUEUE_SLOTS;
    count_--;
}
