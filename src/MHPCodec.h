/*
    MaSzyna Hardware Protocol v2 (MHPv2) - Arduino client library
    Frame layer: CRC32C, COBS framing and bounds checked payload access.

    This Source Code Form is subject to the terms of the Mozilla Public License,
    v. 2.0. If a copy of the MPL was not distributed with this file, You can
    obtain one at http://mozilla.org/MPL/2.0/.
*/

#ifndef MHP_CODEC_H
#define MHP_CODEC_H

#include <Arduino.h>
#include "MHPProtocol.h"

/* CRC-32C (Castagnoli), the checksum protecting header and payload.
   Nibble table implementation: 64 bytes of table, two lookups per byte. */
uint32_t mhpCrc32c(const uint8_t *data, uint16_t size);

/* Writes one COBS encoded frame, including the trailing 0x00 delimiter. */
void mhpWriteFrame(Stream &stream, const uint8_t *packet, uint16_t size);

/* Incremental COBS decoder. Feed it received bytes one at a time; it returns
   true once a complete packet sits in the buffer. Recovers from arbitrary
   corruption at the next delimiter. */
class MHPFrameDecoder
{
public:
    MHPFrameDecoder(uint8_t *buffer, uint16_t capacity)
        : m_buffer(buffer), m_capacity(capacity), m_oversized(0) { reset(); }

    void reset();
    /* returns true when a complete packet is available in data()/length() */
    bool feed(uint8_t byte);

    const uint8_t *data() const { return m_buffer; }
    uint16_t length() const { return m_frameLength; }
    /* frames dropped because they did not fit the buffer */
    uint16_t oversized() const { return m_oversized; }

private:
    uint8_t *m_buffer;
    uint16_t m_capacity;
    uint16_t m_length;
    uint16_t m_frameLength;
    uint16_t m_oversized;
    uint8_t m_code;
    uint8_t m_copy;
    bool m_overflow;
};

/* Bounds checked payload composer. Every integer is little endian, floats are
   IEEE 754, strings are a one byte length followed by the text. */
class MHPWriter
{
public:
    MHPWriter(uint8_t *buffer, uint16_t capacity)
        : m_data(buffer), m_capacity(capacity), m_size(0), m_overflow(false) {}

    void reset() { m_size = 0; m_overflow = false; }

    void u8(uint8_t value);
    void i8(int8_t value) { u8((uint8_t)value); }
    void u16(uint16_t value);
    void i16(int16_t value) { u16((uint16_t)value); }
    void u32(uint32_t value);
    void i32(int32_t value) { u32((uint32_t)value); }
    void f32(float value);
    void str(const char *value);
    void patchU8(uint16_t offset, uint8_t value);
    void patchU16(uint16_t offset, uint16_t value);

    uint16_t size() const { return m_size; }
    bool overflow() const { return m_overflow; }
    const uint8_t *data() const { return m_data; }
    /* room left, useful when batching a variable number of items */
    uint16_t room() const { return (m_size < m_capacity ? m_capacity - m_size : 0); }

private:
    uint8_t *m_data;
    uint16_t m_capacity;
    uint16_t m_size;
    bool m_overflow;
};

/* Bounds checked payload parser. Reading past the end sets the error flag and
   yields zero, so a truncated or hostile message can never walk off the buffer. */
class MHPReader
{
public:
    MHPReader(const uint8_t *data, uint16_t size)
        : m_data(data), m_size(size), m_position(0), m_error(false) {}

    uint8_t u8();
    int8_t i8() { return (int8_t)u8(); }
    uint16_t u16();
    int16_t i16() { return (int16_t)u16(); }
    uint32_t u32();
    int32_t i32() { return (int32_t)u32(); }
    float f32();
    /* copies at most Capacity-1 characters and terminates the result */
    uint8_t str(char *out, uint8_t capacity);
    void skipString();
    void skip(uint16_t count);

    bool ok() const { return !m_error; }
    bool exhausted() const { return m_position >= m_size; }
    uint16_t remaining() const { return (m_position < m_size ? m_size - m_position : 0); }
    void fail() { m_error = true; }

private:
    bool require(uint16_t count);

    const uint8_t *m_data;
    uint16_t m_size;
    uint16_t m_position;
    bool m_error;
};

#endif
