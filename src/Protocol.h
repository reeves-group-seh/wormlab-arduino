#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

/// Constants of the serial protocol. See `docs/format.md`, which this file must
/// agree with.
namespace Protocol {

/// The protocol version spoken by this firmware.
static constexpr uint16_t VERSION = 2;

/// The serial baud rate.
static constexpr unsigned long BAUD_RATE = 500000ul;

/// The largest permitted encoded frame, including its delimiter.
static constexpr uint8_t MAX_FRAME_BYTES = 48;

/// Size of the CRC appended to every body.
static constexpr uint8_t CRC_BYTES = 2;

/// Size of the header that begins every device-to-host body (`type u8, seq u32,
/// ts u32`).
static constexpr uint8_t HEADER_BYTES = 9;

/// Message type bytes. Host-to-device types are `0x00`-`0x7F`, device-to-host
/// `0x80`-`0xFF`.
enum class MsgType : uint8_t {
    // host to device
    HEL = 0x01,
    PIN = 0x02,
    STA = 0x03,
    FIR = 0x10,
    MOV = 0x11,
    JOG = 0x12,
    STP = 0x13,

    // device to host
    RDY = 0x81,
    PON = 0x82,
    INF = 0x83,
    POS = 0x84,
    ACK = 0x90,
    NAK = 0x91,
    END_M = 0x92,
    END_L = 0x93,
    ERR = 0xE0
};

// host-to-device body sizes
static constexpr uint8_t HEL_BODY_BYTES = 7;
static constexpr uint8_t PIN_BODY_BYTES = 5;
static constexpr uint8_t STA_BODY_BYTES = 5;
static constexpr uint8_t FIR_BODY_BYTES = 9;
static constexpr uint8_t MOV_BODY_BYTES = 15;
static constexpr uint8_t JOG_BODY_BYTES = 11;
static constexpr uint8_t STP_BODY_BYTES = 6;

// device-to-host body sizes, header included
static constexpr uint8_t RDY_BODY_BYTES = 30;
static constexpr uint8_t PON_BODY_BYTES = 13;
static constexpr uint8_t INF_BODY_BYTES = 24;
static constexpr uint8_t POS_BODY_BYTES = 20;
static constexpr uint8_t ACK_BODY_BYTES = 13;
static constexpr uint8_t NAK_BODY_BYTES = 14;
static constexpr uint8_t END_M_BODY_BYTES = 41;
static constexpr uint8_t END_L_BODY_BYTES = 22;
static constexpr uint8_t ERR_BODY_BYTES = 14;

/// The largest body of any message type.
static constexpr uint8_t MAX_BODY_BYTES = END_M_BODY_BYTES;

/// The largest payload (fields after the header) of any device-to-host message.
static constexpr uint8_t MAX_PAYLOAD_BYTES = MAX_BODY_BYTES - HEADER_BYTES;

/// The encoded size of a body: CRC, one COBS overhead byte, and the delimiter.
constexpr uint8_t encodedBytes(uint8_t bodyBytes) {
    return bodyBytes + CRC_BYTES + 1 + 1;
}

/// The largest encoded frame actually produced, including its delimiter.
static constexpr uint8_t MAX_ENCODED_BYTES = encodedBytes(MAX_BODY_BYTES);

// verify these constants match the spec
static_assert(
    MAX_ENCODED_BYTES == 45,
    "largest frame must match the spec (END_M, 45 bytes)"
);
static_assert(
    MAX_ENCODED_BYTES <= MAX_FRAME_BYTES,
    "frames must fit the size limit"
);
static_assert(
    MAX_BODY_BYTES + CRC_BYTES < 254,
    "COBS overhead must be a single byte"
);

/// The expected body size of a host-to-device message type.
/// @param type The received type byte.
/// @returns The body size in bytes, or 0 if the type is not a known
/// host-to-device type.
inline uint8_t hostBodyBytes(uint8_t type) {
    switch (static_cast<MsgType>(type)) {
        case MsgType::HEL : return HEL_BODY_BYTES;
        case MsgType::PIN : return PIN_BODY_BYTES;
        case MsgType::STA : return STA_BODY_BYTES;
        case MsgType::FIR : return FIR_BODY_BYTES;
        case MsgType::MOV : return MOV_BODY_BYTES;
        case MsgType::JOG : return JOG_BODY_BYTES;
        case MsgType::STP : return STP_BODY_BYTES;
        default : return 0;
    }
}

/// Why a command was refused (`NAK`).
enum class NakReason : uint8_t {
    BUSY = 1,
    RANGE = 2,
    ARG = 3,
    STATE = 4,
    SEQ = 5,
    DUP = 6,
    LIMIT = 7
};

/// A frame-level problem (`ERR`).
enum class ErrReason : uint8_t { FRAME = 1, SIZE = 2, TYPE = 3, OVF = 4 };

/// Target of a `STP` command.
enum class StopTarget : char { MOTOR = 'M', LASER = 'L', ALL = 'A' };

} // namespace Protocol

#endif // PROTOCOL_H
