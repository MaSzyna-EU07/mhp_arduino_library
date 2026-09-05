/*
    MaSzyna Hardware Protocol v2 (MHPv2) - Arduino client library

    This Source Code Form is subject to the terms of the Mozilla Public License,
    v. 2.0. If a copy of the MPL was not distributed with this file, You can
    obtain one at http://mozilla.org/MPL/2.0/.
*/

#include "MHPCodec.h"
#include <string.h>

/* nibble table for the reflected Castagnoli polynomial 0x82F63B78 */
static const uint32_t mhp_crc_table[16] = {
    0x00000000UL, 0x105EC76FUL, 0x20BD8EDEUL, 0x30E349B1UL,
    0x417B1DBCUL, 0x5125DAD3UL, 0x61C69362UL, 0x7198540DUL,
    0x82F63B78UL, 0x92A8FC17UL, 0xA24BB5A6UL, 0xB21572C9UL,
    0xC38D26C4UL, 0xD3D3E1ABUL, 0xE330A81AUL, 0xF36E6F75UL
};

uint32_t mhpCrc32c(const uint8_t *data, uint16_t size)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint16_t index = 0; index < size; ++index) {
        crc ^= data[index];
        crc = (crc >> 4) ^ mhp_crc_table[crc & 0x0F];
        crc = (crc >> 4) ^ mhp_crc_table[crc & 0x0F];
    }
    return ~crc;
}

void mhpWriteFrame(Stream &stream, const uint8_t *packet, uint16_t size)
{
    uint16_t index = 0;
    for (;;) {
        uint16_t run = 0;
        while ((index + run < size) && (run < 254) && (packet[index + run] != 0)) {
            ++run;
        }
        stream.write((uint8_t)(run + 1));
        if (run > 0) {
            stream.write(packet + index, run);
            index += run;
        }
        if (index >= size) {
            break;
        }
        if (run == 254) {
            /* the block was cut by its maximum length, no zero was consumed */
            continue;
        }
        /* packet[index] is the zero represented by the code byte */
        ++index;
        if (index >= size) {
            /* the data ended with a zero, it needs an empty block of its own */
            stream.write((uint8_t)0x01);
            break;
        }
    }
    stream.write((uint8_t)0x00);
}

void MHPFrameDecoder::reset()
{
    m_length = 0;
    m_frameLength = 0;
    m_code = 0xFF;
    m_copy = 0;
    m_overflow = false;
}

bool MHPFrameDecoder::feed(uint8_t byte)
{
    if (byte == 0) {
        /* frame delimiter; whatever was gathered is either a packet or debris.
           the completed length is kept separately, so that the gathering buffer
           starts empty for the next frame while the caller still sees this one */
        bool const complete = (!m_overflow) && (m_length > 0);
        m_frameLength = (complete ? m_length : 0);
        if (m_overflow) {
            ++m_oversized;
        }
        m_length = 0;
        m_code = 0xFF;
        m_copy = 0;
        m_overflow = false;
        return complete;
    }

    if (m_overflow) {
        /* still waiting for the delimiter which ends the oversized frame */
        return false;
    }

    if (m_copy > 0) {
        if (m_length >= m_capacity) {
            m_overflow = true;
            return false;
        }
        m_buffer[m_length++] = byte;
        --m_copy;
        return false;
    }

    if (m_code != 0xFF) {
        if (m_length >= m_capacity) {
            m_overflow = true;
            return false;
        }
        m_buffer[m_length++] = 0;
    }
    m_code = byte;
    m_copy = (uint8_t)(byte - 1);
    return false;
}

void MHPWriter::u8(uint8_t value)
{
    if (m_size + 1 > m_capacity) {
        m_overflow = true;
        return;
    }
    m_data[m_size++] = value;
}

void MHPWriter::u16(uint16_t value)
{
    u8((uint8_t)value);
    u8((uint8_t)(value >> 8));
}

void MHPWriter::u32(uint32_t value)
{
    u8((uint8_t)value);
    u8((uint8_t)(value >> 8));
    u8((uint8_t)(value >> 16));
    u8((uint8_t)(value >> 24));
}

void MHPWriter::f32(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, 4);
    u32(bits);
}

void MHPWriter::str(const char *value)
{
    uint16_t length = 0;
    if (value != NULL) {
        while ((value[length] != 0) && (length < MHP_STRING_MAX)) {
            ++length;
        }
    }
    u8((uint8_t)length);
    for (uint16_t index = 0; index < length; ++index) {
        u8((uint8_t)value[index]);
    }
}

void MHPWriter::patchU8(uint16_t offset, uint8_t value)
{
    if (offset >= m_size) {
        return;
    }
    m_data[offset] = value;
}

void MHPWriter::patchU16(uint16_t offset, uint16_t value)
{
    if ((uint32_t)offset + 1 >= (uint32_t)m_size) {
        return;
    }
    m_data[offset] = (uint8_t)value;
    m_data[offset + 1] = (uint8_t)(value >> 8);
}

bool MHPReader::require(uint16_t count)
{
    if (m_error) {
        return false;
    }
    if ((uint32_t)m_position + count > (uint32_t)m_size) {
        m_error = true;
        return false;
    }
    return true;
}

uint8_t MHPReader::u8()
{
    if (!require(1)) {
        return 0;
    }
    return m_data[m_position++];
}

uint16_t MHPReader::u16()
{
    if (!require(2)) {
        return 0;
    }
    uint16_t const value = (uint16_t)m_data[m_position] | ((uint16_t)m_data[m_position + 1] << 8);
    m_position += 2;
    return value;
}

uint32_t MHPReader::u32()
{
    if (!require(4)) {
        return 0;
    }
    uint32_t const value = (uint32_t)m_data[m_position]
        | ((uint32_t)m_data[m_position + 1] << 8)
        | ((uint32_t)m_data[m_position + 2] << 16)
        | ((uint32_t)m_data[m_position + 3] << 24);
    m_position += 4;
    return value;
}

float MHPReader::f32()
{
    uint32_t const bits = u32();
    float value;
    memcpy(&value, &bits, 4);
    return value;
}

uint8_t MHPReader::str(char *out, uint8_t capacity)
{
    uint8_t const length = u8();
    if (!require(length)) {
        if ((out != NULL) && (capacity > 0)) {
            out[0] = 0;
        }
        return 0;
    }
    uint8_t copied = 0;
    if ((out != NULL) && (capacity > 0)) {
        copied = (length < (uint8_t)(capacity - 1)) ? length : (uint8_t)(capacity - 1);
        memcpy(out, m_data + m_position, copied);
        out[copied] = 0;
    }
    m_position += length;
    return copied;
}

void MHPReader::skipString()
{
    uint8_t const length = u8();
    skip(length);
}

void MHPReader::skip(uint16_t count)
{
    if (!require(count)) {
        return;
    }
    m_position += count;
}
