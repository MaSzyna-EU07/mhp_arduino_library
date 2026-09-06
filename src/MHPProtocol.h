/*
    MaSzyna Hardware Protocol v2 (MHPv2) - Arduino client library
    Protocol constants, shared with the simulator implementation.

    This Source Code Form is subject to the terms of the Mozilla Public License,
    v. 2.0. If a copy of the MPL was not distributed with this file, You can
    obtain one at http://mozilla.org/MPL/2.0/.
*/

#ifndef MHP_PROTOCOL_H
#define MHP_PROTOCOL_H

#include <stdint.h>

#define MHP_LIBRARY_VERSION "1.1.0"

#define MHP_PROTOCOL_MAJOR 2
#define MHP_PROTOCOL_MINOR 1

/* 'M', '2', little endian in the frame header */
#define MHP_MAGIC 0x324DU

#define MHP_HEADER_SIZE 24
#define MHP_CRC_SIZE 4
#define MHP_FRAME_OVERHEAD (MHP_HEADER_SIZE + MHP_CRC_SIZE)

#define MHP_FRAME_SIZE_MIN 64
#define MHP_FRAME_SIZE_MAX 4096

#define MHP_STRING_MAX 128

/* message types */
enum {
    MHP_MSG_HELLO                  = 0x0001,
    MHP_MSG_WELCOME                = 0x0002,
    MHP_MSG_HEARTBEAT              = 0x0003,
    MHP_MSG_ACK                    = 0x0004,
    MHP_MSG_NACK                   = 0x0005,
    MHP_MSG_PING                   = 0x0006,
    MHP_MSG_PONG                   = 0x0007,
    MHP_MSG_DEVICE_READY           = 0x0008,
    MHP_MSG_DEVICE_INFO            = 0x0010,
    MHP_MSG_DEVICE_DIAGNOSTICS     = 0x0011,
    MHP_MSG_DEVICE_LOG             = 0x0012,
    MHP_MSG_RESOLVE_SYMBOLS        = 0x0020,
    MHP_MSG_SYMBOLS_RESOLVED       = 0x0021,
    MHP_MSG_QUERY_SYMBOL           = 0x0022,
    MHP_MSG_SYMBOL_INFO            = 0x0023,
    MHP_MSG_SYMBOL_CONTEXT_CHANGED = 0x0024,
    MHP_MSG_SUBSCRIBE              = 0x0030,
    MHP_MSG_SUBSCRIBE_RESULT       = 0x0031,
    MHP_MSG_UNSUBSCRIBE            = 0x0032,
    MHP_MSG_STATE_UPDATE           = 0x0033,
    MHP_MSG_COMMAND_EVENT          = 0x0040,
    MHP_MSG_CONTROL_SET            = 0x0041,
    MHP_MSG_CONTROL_CLAIM          = 0x0042,
    MHP_MSG_CONTROL_CLAIM_RESULT   = 0x0043,
    MHP_MSG_CONTROL_RELEASE        = 0x0044,
    MHP_MSG_PROPERTY_READ          = 0x0050,
    MHP_MSG_PROPERTY_VALUE         = 0x0051,
    MHP_MSG_PROPERTY_WRITE         = 0x0052,

    MHP_MSG_DIAGNOSTIC_FUNCTIONS     = 0x0060,
    MHP_MSG_DIAGNOSTIC_RUN           = 0x0061,
    MHP_MSG_DIAGNOSTIC_CANCEL        = 0x0062,
    MHP_MSG_DIAGNOSTIC_STATUS        = 0x0063,
    MHP_MSG_DIAGNOSTIC_PROMPT        = 0x0064,
    MHP_MSG_DIAGNOSTIC_PROMPT_RESULT = 0x0065
};

/* header flags */
enum {
    MHP_FLAG_NONE          = 0x00,
    MHP_FLAG_ACK_REQUIRED  = 0x01,
    MHP_FLAG_RESPONSE      = 0x02,
    MHP_FLAG_ERROR         = 0x04,
    MHP_FLAG_HIGH_PRIORITY = 0x08,
    MHP_FLAG_SNAPSHOT      = 0x10
};

/* data types */
enum {
    MHP_TYPE_NONE    = 0x00,
    MHP_TYPE_BOOL    = 0x01,
    MHP_TYPE_UINT8   = 0x02,
    MHP_TYPE_INT8    = 0x03,
    MHP_TYPE_UINT16  = 0x04,
    MHP_TYPE_INT16   = 0x05,
    MHP_TYPE_UINT32  = 0x06,
    MHP_TYPE_INT32   = 0x07,
    MHP_TYPE_UINT64  = 0x08,
    MHP_TYPE_INT64   = 0x09,
    MHP_TYPE_FLOAT32 = 0x0A,
    MHP_TYPE_FLOAT64 = 0x0B,
    MHP_TYPE_STRING  = 0x0C,
    MHP_TYPE_BYTES   = 0x0D,
    MHP_TYPE_ENUM    = 0x0E,
    MHP_TYPE_BITFIELD = 0x0F
};

/* value quality */
enum {
    MHP_QUALITY_VALID          = 0,
    MHP_QUALITY_STALE          = 1,
    MHP_QUALITY_UNAVAILABLE    = 2,
    MHP_QUALITY_INVALID        = 3,
    MHP_QUALITY_NOT_APPLICABLE = 4
};

/* symbol kinds */
enum {
    MHP_KIND_STATE      = 0,
    MHP_KIND_COMMAND    = 1,
    MHP_KIND_PROPERTY   = 2,
    MHP_KIND_DIAGNOSTIC = 3
};

/* access */
enum {
    MHP_ACCESS_READ      = 0x01,
    MHP_ACCESS_WRITE     = 0x02,
    MHP_ACCESS_READWRITE = 0x03
};

/* subscription modes */
enum {
    MHP_PERIODIC           = 0,
    MHP_ON_CHANGE          = 1,
    MHP_PERIODIC_OR_CHANGE = 2
};

/* command actions */
enum {
    MHP_PRESS   = 0,
    MHP_RELEASE = 1,
    MHP_REPEAT  = 2
};

/* error codes */
enum {
    MHP_ERR_NONE                  = 0,
    MHP_ERR_UNSUPPORTED_VERSION   = 1,
    MHP_ERR_INVALID_SESSION       = 2,
    MHP_ERR_INVALID_FRAME         = 3,
    MHP_ERR_INVALID_LENGTH        = 4,
    MHP_ERR_INVALID_FIELD         = 5,
    MHP_ERR_UNKNOWN_MESSAGE       = 6,
    MHP_ERR_UNKNOWN_SYMBOL        = 7,
    MHP_ERR_UNKNOWN_HANDLE        = 8,
    MHP_ERR_ACCESS_DENIED         = 9,
    MHP_ERR_OUT_OF_RANGE          = 10,
    MHP_ERR_WRONG_TYPE            = 11,
    MHP_ERR_NOT_READY             = 12,
    MHP_ERR_BUSY                  = 13,
    MHP_ERR_CONTROL_NOT_OWNED     = 14,
    MHP_ERR_RATE_LIMITED          = 15,
    MHP_ERR_UNSUPPORTED_OPERATION = 16,
    MHP_ERR_INTERNAL_ERROR        = 17
};

/* capability flags advertised in HELLO */
enum {
    MHP_CAP_NONE             = 0x00000000UL,
    MHP_CAP_RECEIVE_STATE    = 0x00000001UL,
    MHP_CAP_SEND_COMMANDS    = 0x00000002UL,
    MHP_CAP_SEND_CONTROLS    = 0x00000004UL,
    MHP_CAP_DIAGNOSTICS      = 0x00000008UL,
    MHP_CAP_SOFT_TAKEOVER    = 0x00000010UL,
    MHP_CAP_CONTROL_LEASES   = 0x00000020UL,
    /* the device offers diagnostic routines the simulator can start */
    MHP_CAP_DIAGNOSTIC_FUNCTIONS = 0x00000040
};

/* severity of a text line sent to the simulator log */
enum {
    MHP_LOG_DEBUG   = 0,
    MHP_LOG_INFO    = 1,
    MHP_LOG_WARNING = 2,
    MHP_LOG_ERROR   = 3
};

/* progress of a diagnostic routine */
enum {
    MHP_DIAGNOSTIC_IDLE      = 0,
    MHP_DIAGNOSTIC_RUNNING   = 1,
    MHP_DIAGNOSTIC_SUCCEEDED = 2,
    MHP_DIAGNOSTIC_FAILED    = 3
};

/* the user closed the message box without choosing */
#define MHP_PROMPT_DISMISSED 0xFF
#define MHP_PROMPT_OPTIONS_MAX 4

/* client session states */
enum {
    MHP_LINK_HELLO       = 0,
    MHP_LINK_RESOLVING   = 1,
    MHP_LINK_SUBSCRIBING = 2,
    MHP_LINK_READY       = 3
};

#define MHP_INVALID_SYMBOL 0xFF

#endif
