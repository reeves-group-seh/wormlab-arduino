#ifndef FRAMING_H
#define FRAMING_H

#include <stdint.h>

/// Compute the CRC-16/CCITT-FALSE of a buffer (polynomial `0x1021`, initial
/// value `0xFFFF`, no reflection, no final XOR).
/// @param data The bytes to checksum.
/// @param length Number of bytes in `data`.
/// @returns The CRC.
uint16_t crc16(const uint8_t * data, uint8_t length);

/// COBS-encode a buffer and append the `0x00` delimiter.
/// @param input The bytes to encode. Must be shorter than 254 bytes.
/// @param length Number of bytes in `input`.
/// @param output Destination; must hold at least `length + 2` bytes.
/// @returns The number of bytes written to `output`, including the delimiter.
uint8_t cobsEncode(const uint8_t * input, uint8_t length, uint8_t * output);

/// COBS-decode a frame in place. The frame must not include its delimiter.
/// @param buffer The encoded frame; overwritten with the decoded bytes.
/// @param length Number of encoded bytes in `buffer`.
/// @param decodedLength Set to the number of decoded bytes on success.
/// @returns `true` if the frame was valid COBS, `false` otherwise.
bool cobsDecode(uint8_t * buffer, uint8_t length, uint8_t & decodedLength);

/// Writes little-endian fields into a fixed buffer.
class BodyWriter {
  public:
    /// Create a writer over a buffer.
    /// @param buffer Destination for the written fields.
    /// @param capacity Size of `buffer` in bytes.
    BodyWriter(uint8_t * buffer, uint8_t capacity)
        : buffer_(buffer), capacity_(capacity) {}

    void putU8(uint8_t value) {
        if (length_ >= capacity_) {
            overflowed_ = true;
            return;
        }
        buffer_[length_++] = value;
    }

    void putU16(uint16_t value) {
        putU8(static_cast<uint8_t>(value));
        putU8(static_cast<uint8_t>(value >> 8));
    }

    void putU32(uint32_t value) {
        putU16(static_cast<uint16_t>(value));
        putU16(static_cast<uint16_t>(value >> 16));
    }

    void putI32(int32_t value) {
        putU32(static_cast<uint32_t>(value));
    }

    void putChar(char value) {
        putU8(static_cast<uint8_t>(value));
    }

    /// Number of bytes written so far.
    uint8_t length() const {
        return length_;
    }

    /// Whether a write was attempted past the end of the buffer.
    bool overflowed() const {
        return overflowed_;
    }

  private:
    uint8_t * buffer_;
    uint8_t capacity_;
    uint8_t length_ = 0;
    bool overflowed_ = false;
};

/// Reads little-endian fields from a fixed buffer. Reads past the end return
/// zero.
class BodyReader {
  public:
    /// Create a reader over a buffer.
    /// @param buffer The bytes to read.
    /// @param length Size of `buffer` in bytes.
    BodyReader(const uint8_t * buffer, uint8_t length)
        : buffer_(buffer), length_(length) {}

    uint8_t getU8() {
        return position_ < length_ ? buffer_[position_++] : 0;
    }

    uint16_t getU16() {
        const uint16_t low = getU8();
        return low | static_cast<uint16_t>(getU8()) << 8;
    }

    uint32_t getU32() {
        const uint32_t low = getU16();
        return low | static_cast<uint32_t>(getU16()) << 16;
    }

    int32_t getI32() {
        return static_cast<int32_t>(getU32());
    }

    char getChar() {
        return static_cast<char>(getU8());
    }

  private:
    const uint8_t * buffer_;
    uint8_t length_;
    uint8_t position_ = 0;
};

#endif // FRAMING_H
