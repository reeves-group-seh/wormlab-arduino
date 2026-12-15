#include "Framing.h"

#ifdef __AVR__

#include <util/crc16.h>

/// Folds one byte into a CRC-16/CCITT-FALSE (polynomial 0x1021) using
/// avr-libc's assembly routine.
static inline uint16_t crc16Update(const uint16_t crc, const uint8_t byte) {
    return _crc_xmodem_update(crc, byte);
}

#else

/// Folds one byte into a CRC-16/CCITT-FALSE (polynomial 0x1021), bit by bit.
static inline uint16_t crc16Update(uint16_t crc, const uint8_t byte) {
    crc ^= static_cast<uint16_t>(byte) << 8;
    for (uint8_t bit = 0; bit < 8; bit++) {
        crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                             : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

#endif // __AVR__

uint16_t crc16(const uint8_t * const data, const uint8_t length) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) { crc = crc16Update(crc, data[i]); }
    return crc;
}

uint8_t cobsEncode(
    const uint8_t * const input,
    const uint8_t length,
    uint8_t * const output
) {
    // index of the pending code byte, and the next free output index
    uint8_t codeIndex = 0;
    uint8_t outIndex = 1;
    uint8_t code = 1;

    for (uint8_t i = 0; i < length; i++) {
        if (input[i] == 0) {
            output[codeIndex] = code;
            codeIndex = outIndex++;
            code = 1;
        } else {
            output[outIndex++] = input[i];
            code++;
        }
    }
    output[codeIndex] = code;

    // delimiter
    output[outIndex++] = 0;
    return outIndex;
}

bool cobsDecode(
    uint8_t * const buffer,
    const uint8_t length,
    uint8_t & decodedLength
) {
    // the write index never overtakes the read index, so decoding in place is safe
    uint8_t in = 0;
    uint8_t out = 0;

    while (in < length) {
        const uint8_t code = buffer[in++];
        if (code == 0) { return false; }
        if (static_cast<uint16_t>(in) + code - 1 > length) { return false; }

        for (uint8_t i = 1; i < code; i++) { buffer[out++] = buffer[in++]; }

        // a code below 0xFF implies a zero, except after the final block
        if (code != 0xFF && in < length) { buffer[out++] = 0; }
    }

    decodedLength = out;
    return true;
}
