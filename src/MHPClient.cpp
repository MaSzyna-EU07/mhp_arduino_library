/*
    MaSzyna Hardware Protocol v2 (MHPv2) - Arduino client library

    This Source Code Form is subject to the terms of the Mozilla Public License,
    v. 2.0. If a copy of the MPL was not distributed with this file, You can
    obtain one at http://mozilla.org/MPL/2.0/.
*/

#include "MHPClient.h"
#include <math.h>
#include <string.h>

namespace {

/* how long to wait for an answer to HELLO, RESOLVE_SYMBOLS or SUBSCRIBE */
const uint16_t MHP_REQUEST_TIMEOUT_MS = 500;
/* retries grow from this up to the cap below */
const uint16_t MHP_REQUEST_INTERVAL_MAX_MS = 4000;
/* reliable command retransmission: after 100, 200, 400, 800 and then every 1000 ms, for as long
   as the simulator keeps a session alive while it stands still, loading for example. giving up
   on a release would leave the control pressed */
const uint16_t MHP_ACK_TIMEOUT_MS = 100;
const uint16_t MHP_ACK_TIMEOUT_MAX_MS = 1000;
const uint8_t MHP_ACK_RETRIES = 60;
/* how long a control has to rest before its position is sent once more */
const uint16_t MHP_CONTROL_REPEAT_MS = 200;
/* how many bytes at most are consumed from the serial port in one poll() */
const uint16_t MHP_READ_BUDGET = 512;
/* the value helper treats this as "nothing sent yet" */
const float MHP_NOT_SENT = -1.0e30f;

uint16_t ackTimeout(uint8_t retries)
{
    uint16_t const timeout = (retries < 4 ? (uint16_t)(MHP_ACK_TIMEOUT_MS << retries) : MHP_ACK_TIMEOUT_MAX_MS);
    return (timeout < MHP_ACK_TIMEOUT_MAX_MS ? timeout : MHP_ACK_TIMEOUT_MAX_MS);
}

/* a refusal which only means "not now" */
bool isTransient(uint16_t error)
{
    return ((error == MHP_ERR_RATE_LIMITED) || (error == MHP_ERR_NOT_READY) || (error == MHP_ERR_BUSY));
}

float decodeDouble(uint32_t low, uint32_t high)
{
    int const exponent = (int)((high >> 20) & 0x7FF);
    uint32_t const mantissaHigh = high & 0x000FFFFFUL;
    bool const negative = ((high & 0x80000000UL) != 0);

    float result;
    if (exponent == 0x7FF) {
        return NAN;
    }
    if ((exponent == 0) && (mantissaHigh == 0) && (low == 0)) {
        return 0.0f;
    }
    float const mantissa = (float)mantissaHigh * 4294967296.0f + (float)low;
    result = (1.0f + mantissa / 4503599627370496.0f) * ldexp(1.0f, exponent - 1023);
    return (negative ? -result : result);
}

/* reads one value of the given type, always consuming the right number of bytes */
float readValue(MHPReader &reader, uint8_t type)
{
    switch (type) {
    case MHP_TYPE_BOOL:
    case MHP_TYPE_UINT8:
    case MHP_TYPE_ENUM:
        return (float)reader.u8();
    case MHP_TYPE_INT8:
        return (float)reader.i8();
    case MHP_TYPE_UINT16:
        return (float)reader.u16();
    case MHP_TYPE_INT16:
        return (float)reader.i16();
    case MHP_TYPE_UINT32:
    case MHP_TYPE_BITFIELD:
        return (float)reader.u32();
    case MHP_TYPE_INT32:
        return (float)reader.i32();
    case MHP_TYPE_UINT64:
    case MHP_TYPE_INT64: {
        uint32_t const low = reader.u32();
        uint32_t const high = reader.u32();
        return (float)low + (float)high * 4294967296.0f;
    }
    case MHP_TYPE_FLOAT32:
        return reader.f32();
    case MHP_TYPE_FLOAT64: {
        uint32_t const low = reader.u32();
        uint32_t const high = reader.u32();
        return decodeDouble(low, high);
    }
    case MHP_TYPE_STRING:
    case MHP_TYPE_BYTES:
        reader.skipString();
        return 0.0f;
    default:
        /* an unknown type has an unknown length, the rest of the packet is lost */
        reader.fail();
        return 0.0f;
    }
}

} /* anonymous namespace */

float mhpScale(long raw, long rawMin, long rawMax, float outMin, float outMax)
{
    if (rawMax == rawMin) {
        return outMin;
    }
    if (rawMin < rawMax) {
        if (raw < rawMin) { raw = rawMin; }
        if (raw > rawMax) { raw = rawMax; }
    } else {
        if (raw > rawMin) { raw = rawMin; }
        if (raw < rawMax) { raw = rawMax; }
    }
    float const position = (float)(raw - rawMin) / (float)(rawMax - rawMin);
    return outMin + position * (outMax - outMin);
}

MHPClient::MHPClient(Stream &stream)
    : m_stream(stream)
    , m_decoder(m_rxBuffer, MHP_FRAME_SIZE)
    , m_symbolCount(0)
    , m_deviceName("MHP device")
    , m_deviceRole("")
    , m_deviceId(NULL)
    , m_firmware(NULL)
    , m_hardware(NULL)
    , m_capabilities(MHP_CAP_RECEIVE_STATE | MHP_CAP_SEND_COMMANDS | MHP_CAP_SEND_CONTROLS | MHP_CAP_DIAGNOSTICS)
    , m_sessionId(0)
    , m_sessionStartedAt(0)
    , m_sequence(0)
    , m_transaction(0)
    , m_frameSize(MHP_FRAME_SIZE)
    , m_requestedFrameSize(MHP_FRAME_SIZE)
    , m_heartbeatInterval(500)
    , m_timeoutCount(5)
    , m_link(MHP_LINK_HELLO)
    , m_started(0)
    , m_lastHello(0)
    , m_lastHeartbeat(0)
    , m_lastRequest(0)
    , m_pingSentAt(0)
    , m_pingToken(0)
    , m_pingInterval(5)
    , m_lastPing(0)
    , m_pingPending(false)
    , m_requestTransaction(0)
    , m_cursor(0)
    , m_cursorEnd(0)
    , m_requestRetries(0)
    , m_onState(NULL)
    , m_onReady(NULL)
    , m_onDisconnect(NULL)
    , m_onError(NULL)
    , m_onSymbolInfo(NULL)
    , m_onContext(NULL)
    , m_onDiagnosticRun(NULL)
    , m_onDiagnosticCancel(NULL)
    , m_diagnosticCount(0)
    , m_diagnosticFunction(0)
    , m_diagnosticActive(false)
    , m_promptId(0)
    , m_promptSentAt(0)
    , m_promptText(NULL)
    , m_promptOptionCount(0)
    , m_promptOption(MHP_PROMPT_DISMISSED)
    , m_promptPending(false)
    , m_promptAnswered(false)
{
    memset(m_diagnostics, 0, sizeof(m_diagnostics));
    memset(m_promptOptions, 0, sizeof(m_promptOptions));
    memset(&m_statistics, 0, sizeof(m_statistics));
    memset(m_pending, 0, sizeof(m_pending));
    m_novalue.number = 0.0f;
    m_novalue.type = MHP_TYPE_NONE;
    m_novalue.quality = MHP_QUALITY_UNAVAILABLE;
}

uint8_t MHPClient::addSymbol(const char *name, uint8_t kind)
{
    if ((m_symbolCount >= MHP_MAX_SYMBOLS) || (name == NULL)) {
        return MHP_INVALID_SYMBOL;
    }
    Symbol &symbol = m_symbols[m_symbolCount];
    symbol.name = name;
    symbol.handle = 0;
    symbol.period = 100;
    symbol.deadband = 0.0f;
    symbol.kind = kind;
    symbol.type = MHP_TYPE_NONE;
    symbol.access = 0;
    symbol.mode = MHP_ON_CHANGE;
    symbol.flags = 0;
    if (kind == MHP_KIND_STATE) {
        symbol.value.number = 0.0f;
        symbol.value.type = MHP_TYPE_NONE;
        symbol.value.quality = MHP_QUALITY_UNAVAILABLE;
    } else {
        symbol.out.sent = MHP_NOT_SENT;
        symbol.out.sentAt = 0;
        symbol.out.sequence = 0;
        symbol.out.state = -1;
        symbol.out.repeat = false;
    }
    return m_symbolCount++;
}

uint8_t MHPClient::addState(const char *name)
{
    return addSymbol(name, MHP_KIND_STATE);
}

uint8_t MHPClient::subscribeState(const char *name, uint8_t mode, uint16_t periodMs, float deadband)
{
    uint8_t const index = addSymbol(name, MHP_KIND_STATE);
    if (index == MHP_INVALID_SYMBOL) {
        return index;
    }
    Symbol &symbol = m_symbols[index];
    symbol.flags |= SYMBOL_SUBSCRIBE;
    symbol.mode = mode;
    symbol.period = periodMs;
    symbol.deadband = deadband;
    return index;
}

uint8_t MHPClient::addCommand(const char *name)
{
    return addSymbol(name, MHP_KIND_COMMAND);
}

void MHPClient::setFrameSize(uint16_t bytes)
{
    if (bytes > MHP_FRAME_SIZE) {
        bytes = MHP_FRAME_SIZE;
    }
    if (bytes < MHP_FRAME_SIZE_MIN) {
        bytes = MHP_FRAME_SIZE_MIN;
    }
    m_requestedFrameSize = bytes;
    m_frameSize = bytes;
}

MHPClient::Symbol *MHPClient::symbolOf(uint8_t index)
{
    return (index < m_symbolCount ? &m_symbols[index] : NULL);
}

const MHPClient::Symbol *MHPClient::symbolOf(uint8_t index) const
{
    return (index < m_symbolCount ? &m_symbols[index] : NULL);
}

uint8_t MHPClient::symbolByHandle(uint16_t handle) const
{
    if (handle == 0) {
        return MHP_INVALID_SYMBOL;
    }
    for (uint8_t index = 0; index < m_symbolCount; ++index) {
        if (m_symbols[index].handle == handle) {
            return index;
        }
    }
    return MHP_INVALID_SYMBOL;
}

const char *MHPClient::symbolName(uint8_t symbol) const
{
    const Symbol *entry = symbolOf(symbol);
    return (entry != NULL ? entry->name : "");
}

const MHPValue &MHPClient::value(uint8_t symbol) const
{
    const Symbol *entry = symbolOf(symbol);
    if ((entry == NULL) || (entry->kind != MHP_KIND_STATE)) {
        return m_novalue;
    }
    return entry->value;
}

float MHPClient::getFloat(uint8_t symbol) const
{
    return value(symbol).number;
}

long MHPClient::getLong(uint8_t symbol) const
{
    return (long)value(symbol).number;
}

bool MHPClient::getBool(uint8_t symbol) const
{
    return (value(symbol).number != 0.0f);
}

uint8_t MHPClient::quality(uint8_t symbol) const
{
    return value(symbol).quality;
}

bool MHPClient::isApplicable(uint8_t symbol) const
{
    uint8_t const state = quality(symbol);
    return ((state != MHP_QUALITY_UNAVAILABLE) && (state != MHP_QUALITY_NOT_APPLICABLE));
}

bool MHPClient::isResolved(uint8_t symbol) const
{
    const Symbol *entry = symbolOf(symbol);
    return ((entry != NULL) && ((entry->flags & SYMBOL_RESOLVED) != 0));
}

uint16_t MHPClient::handleOf(uint8_t symbol) const
{
    const Symbol *entry = symbolOf(symbol);
    return (entry != NULL ? entry->handle : 0);
}

void MHPClient::begin(const char *deviceName, const char *deviceRole)
{
    m_deviceName = (deviceName != NULL ? deviceName : "MHP device");
    m_deviceRole = (deviceRole != NULL ? deviceRole : "");
    m_started = 1;
    resetSession(false);
    /* first HELLO goes out on the next poll() */
    m_lastHello = millis() - MHP_REQUEST_TIMEOUT_MS;
}

void MHPClient::resetSession(bool notify)
{
    bool const wasConnected = (m_sessionId != 0);

    m_sessionId = 0;
    m_sequence = 0;
    m_link = MHP_LINK_HELLO;
    m_frameSize = m_requestedFrameSize;
    m_cursor = 0;
    m_cursorEnd = 0;
    m_requestRetries = 0;
    m_requestTransaction = 0;
    m_pingPending = false;
    m_decoder.reset();

    for (uint8_t index = 0; index < m_symbolCount; ++index) {
        Symbol &symbol = m_symbols[index];
        symbol.handle = 0;
        symbol.flags &= (uint8_t)SYMBOL_SUBSCRIBE;
        if (symbol.kind == MHP_KIND_STATE) {
            symbol.value.quality = MHP_QUALITY_UNAVAILABLE;
            symbol.value.number = 0.0f;
        } else {
            /* the switch positions seen after reconnecting become the new baseline */
            symbol.out.sent = MHP_NOT_SENT;
            symbol.out.sentAt = 0;
            symbol.out.sequence = 0;
            symbol.out.state = -1;
            symbol.out.repeat = false;
        }
    }

    for (uint8_t index = 0; index < MHP_MAX_PENDING; ++index) {
        m_pending[index].active = false;
    }

    /* a routine cannot survive the session it was started in */
    abortDiagnostic();

    if (notify && wasConnected && (m_onDisconnect != NULL)) {
        m_onDisconnect();
    }
}

MHPWriter MHPClient::beginMessage()
{
    uint16_t capacity = m_frameSize;
    if (capacity > MHP_FRAME_SIZE) {
        capacity = MHP_FRAME_SIZE;
    }
    capacity = (uint16_t)(capacity - MHP_FRAME_OVERHEAD);
    return MHPWriter(m_txBuffer + MHP_HEADER_SIZE, capacity);
}

void MHPClient::endMessage(uint16_t type, uint8_t flags, const MHPWriter &writer)
{
    if (writer.overflow()) {
        return;
    }

    uint16_t const payload = writer.size();
    uint32_t const now = millis();

    uint8_t *header = m_txBuffer;
    header[0] = (uint8_t)(MHP_MAGIC & 0xFF);
    header[1] = (uint8_t)(MHP_MAGIC >> 8);
    header[2] = MHP_PROTOCOL_MAJOR;
    header[3] = MHP_PROTOCOL_MINOR;
    header[4] = flags;
    header[5] = MHP_HEADER_SIZE;
    header[6] = (uint8_t)(type & 0xFF);
    header[7] = (uint8_t)(type >> 8);
    header[8] = (uint8_t)(m_sessionId);
    header[9] = (uint8_t)(m_sessionId >> 8);
    header[10] = (uint8_t)(m_sessionId >> 16);
    header[11] = (uint8_t)(m_sessionId >> 24);
    header[12] = (uint8_t)(m_sequence);
    header[13] = (uint8_t)(m_sequence >> 8);
    header[14] = (uint8_t)(m_sequence >> 16);
    header[15] = (uint8_t)(m_sequence >> 24);
    header[16] = (uint8_t)(now);
    header[17] = (uint8_t)(now >> 8);
    header[18] = (uint8_t)(now >> 16);
    header[19] = (uint8_t)(now >> 24);
    header[20] = (uint8_t)(payload & 0xFF);
    header[21] = (uint8_t)(payload >> 8);
    header[22] = 0;
    header[23] = 0;
    ++m_sequence;

    uint16_t const packet = (uint16_t)(MHP_HEADER_SIZE + payload);
    uint32_t const crc = mhpCrc32c(m_txBuffer, packet);
    m_txBuffer[packet + 0] = (uint8_t)(crc);
    m_txBuffer[packet + 1] = (uint8_t)(crc >> 8);
    m_txBuffer[packet + 2] = (uint8_t)(crc >> 16);
    m_txBuffer[packet + 3] = (uint8_t)(crc >> 24);

    mhpWriteFrame(m_stream, m_txBuffer, (uint16_t)(packet + MHP_CRC_SIZE));
    ++m_statistics.txFrames;
}

void MHPClient::sendHello()
{
    MHPWriter writer = beginMessage();
    writer.u8(MHP_PROTOCOL_MAJOR);
    writer.u8(MHP_PROTOCOL_MINOR);
    writer.u16(m_requestedFrameSize);
    writer.u32(m_capabilities | (m_diagnosticCount > 0 ? (uint32_t)MHP_CAP_DIAGNOSTIC_FUNCTIONS : 0UL));
    writer.str(m_deviceName);
    writer.str(m_deviceRole);
    if (m_deviceId != NULL) {
        writer.str(m_deviceId);
        if (m_firmware != NULL) {
            writer.str(m_firmware);
            if (m_hardware != NULL) {
                writer.str(m_hardware);
            }
        }
    }
    /* whatever the line picked up while the board was starting would spoil the greeting; an
       extra delimiter ends it */
    m_stream.write((uint8_t)0x00);
    endMessage(MHP_MSG_HELLO, MHP_FLAG_NONE, writer);
    m_lastHello = millis();
}

void MHPClient::sendResolveChunk()
{
    if (m_cursor >= m_symbolCount) {
        m_link = MHP_LINK_SUBSCRIBING;
        m_cursor = 0;
        sendSubscribeChunk();
        return;
    }

    MHPWriter writer = beginMessage();
    /* a retry of the same chunk keeps its transaction id, so an answer which took longer than
       the retry interval is still recognised instead of being dropped as stale */
    if (m_requestRetries == 0) {
        m_requestTransaction = ++m_transaction;
    }
    writer.u32(m_requestTransaction);
    writer.u8(0);

    uint16_t room = writer.room();
    uint8_t count = 0;
    uint8_t index = m_cursor;
    while ((index < m_symbolCount) && (count < 64)) {
        uint16_t const length = (uint16_t)(strlen(m_symbols[index].name) + 1);
        if (length > room) {
            break;
        }
        room = (uint16_t)(room - length);
        ++count;
        ++index;
    }
    if (count == 0) {
        /* a single name longer than one frame; skip it rather than stall the link */
        if (m_onError != NULL) {
            m_onError(MHP_MSG_RESOLVE_SYMBOLS, MHP_ERR_INVALID_LENGTH);
        }
        ++m_cursor;
        sendResolveChunk();
        return;
    }

    for (uint8_t item = 0; item < count; ++item) {
        writer.str(m_symbols[m_cursor + item].name);
    }
    writer.patchU8(4, count);

    m_cursorEnd = (uint8_t)(m_cursor + count);
    endMessage(MHP_MSG_RESOLVE_SYMBOLS, MHP_FLAG_NONE, writer);
    m_lastRequest = millis();
}

void MHPClient::sendSubscribeChunk()
{
    /* find the next symbol which wants a subscription */
    while ((m_cursor < m_symbolCount)
        && (((m_symbols[m_cursor].flags & SYMBOL_SUBSCRIBE) == 0)
            || ((m_symbols[m_cursor].flags & SYMBOL_RESOLVED) == 0))) {
        ++m_cursor;
    }

    if (m_cursor >= m_symbolCount) {
        sendDeviceReady();
        return;
    }

    MHPWriter writer = beginMessage();
    if (m_requestRetries == 0) {
        m_requestTransaction = ++m_transaction;
    }
    writer.u32(m_requestTransaction);
    writer.u8(0);

    uint8_t count = 0;
    uint8_t index = m_cursor;
    while ((index < m_symbolCount) && (count < 64) && (writer.room() >= 9)) {
        Symbol const &symbol = m_symbols[index];
        if (((symbol.flags & SYMBOL_SUBSCRIBE) != 0) && ((symbol.flags & SYMBOL_RESOLVED) != 0)) {
            writer.u16(symbol.handle);
            writer.u8(symbol.mode);
            writer.u16(symbol.period);
            writer.f32(symbol.deadband);
            ++count;
        }
        ++index;
    }

    writer.patchU8(4, count);
    m_cursorEnd = index;
    endMessage(MHP_MSG_SUBSCRIBE, MHP_FLAG_NONE, writer);
    m_lastRequest = millis();
}

void MHPClient::sendDeviceReady()
{
    sendDiagnosticFunctions();

    MHPWriter writer = beginMessage();
    endMessage(MHP_MSG_DEVICE_READY, MHP_FLAG_NONE, writer);
    m_link = MHP_LINK_READY;
    if (m_onReady != NULL) {
        m_onReady();
    }
}

void MHPClient::sendHeartbeat()
{
    MHPWriter writer = beginMessage();
    writer.u32(millis());
    writer.u32(0);
    writer.u16(m_link);
    endMessage(MHP_MSG_HEARTBEAT, MHP_FLAG_NONE, writer);
    m_lastHeartbeat = millis();
}

void MHPClient::sendPing()
{
    MHPWriter writer = beginMessage();
    ++m_pingToken;
    writer.u32(m_pingToken);
    endMessage(MHP_MSG_PING, MHP_FLAG_NONE, writer);
    m_pingSentAt = millis();
    m_lastPing = m_pingSentAt;
    m_pingPending = true;
}

void MHPClient::sendPong(uint32_t token)
{
    MHPWriter writer = beginMessage();
    writer.u32(token);
    endMessage(MHP_MSG_PONG, MHP_FLAG_RESPONSE, writer);
}

void MHPClient::sendDiagnostics(float supplyVoltage, float temperature, uint32_t rxOverflows, uint32_t txOverflows, uint32_t watchdogResets, const char *build)
{
    if (!connected()) {
        return;
    }
    MHPWriter writer = beginMessage();
    writer.u32(millis());
    writer.f32(supplyVoltage);
    writer.f32(temperature);
    writer.u32(rxOverflows);
    writer.u32(txOverflows);
    writer.u32(watchdogResets);
    if (build != NULL) {
        writer.str(build);
    }
    endMessage(MHP_MSG_DEVICE_DIAGNOSTICS, MHP_FLAG_NONE, writer);
}

bool MHPClient::querySymbol(uint8_t symbol)
{
    Symbol *entry = symbolOf(symbol);
    if ((entry == NULL) || ((entry->flags & SYMBOL_RESOLVED) == 0)) {
        return false;
    }
    MHPWriter writer = beginMessage();
    writer.u32(++m_transaction);
    writer.u16(entry->handle);
    endMessage(MHP_MSG_QUERY_SYMBOL, MHP_FLAG_NONE, writer);
    return true;
}

bool MHPClient::sendCommandEvent(uint32_t transaction, uint8_t symbol, uint8_t action, float parameter1, float parameter2, bool acknowledge)
{
    Symbol *entry = symbolOf(symbol);
    if ((entry == NULL) || (entry->kind != MHP_KIND_COMMAND) || ((entry->flags & SYMBOL_RESOLVED) == 0)) {
        return false;
    }
    MHPWriter writer = beginMessage();
    writer.u32(transaction);
    writer.u16(entry->handle);
    writer.u8(action);
    writer.f32(parameter1);
    writer.f32(parameter2);
    writer.u32(0);
    endMessage(MHP_MSG_COMMAND_EVENT, acknowledge ? MHP_FLAG_ACK_REQUIRED : MHP_FLAG_NONE, writer);
    return true;
}

bool MHPClient::sendCommandFast(uint8_t symbol, uint8_t action, float parameter1, float parameter2)
{
    if (!ready()) {
        return false;
    }
    return sendCommandEvent(0, symbol, action, parameter1, parameter2, false);
}

bool MHPClient::sendCommand(uint8_t symbol, uint8_t action, float parameter1, float parameter2)
{
    return queueCommand(symbol, symbol, action, parameter1, parameter2);
}

bool MHPClient::queueCommand(uint8_t group, uint8_t symbol, uint8_t action, float parameter1, float parameter2)
{
    const Symbol *entry = symbolOf(symbol);
    if (!ready() || (entry == NULL) || (entry->kind != MHP_KIND_COMMAND) || ((entry->flags & SYMBOL_RESOLVED) == 0)) {
        return false;
    }

    uint8_t slot = MHP_MAX_PENDING;
    for (uint8_t index = 0; index < MHP_MAX_PENDING; ++index) {
        if (!m_pending[index].active) {
            slot = index;
            break;
        }
    }
    if (slot == MHP_MAX_PENDING) {
        /* all acknowledgement slots are busy; the caller decides what to do */
        return false;
    }

    Pending &pending = m_pending[slot];
    pending.transaction = ++m_transaction;
    pending.parameter1 = parameter1;
    pending.parameter2 = parameter2;
    pending.symbol = symbol;
    pending.action = action;
    pending.retries = 0;
    pending.group = group;
    pending.active = true;
    pending.sent = false;
    if (!isBlocked(pending)) {
        transmitPending(pending);
    }
    return true;
}

void MHPClient::transmitPending(Pending &pending)
{
    pending.sent = true;
    pending.sentAt = millis();
    sendCommandEvent(pending.transaction, pending.symbol, pending.action, pending.parameter1, pending.parameter2, true);
}

bool MHPClient::isBlocked(const Pending &pending) const
{
    for (uint8_t index = 0; index < MHP_MAX_PENDING; ++index) {
        const Pending &other = m_pending[index];
        if (other.active && (other.group == pending.group) && ((int32_t)(other.transaction - pending.transaction) < 0)) {
            return true;
        }
    }
    return false;
}

bool MHPClient::setControl(uint8_t symbol, float value)
{
    if (!ready()) {
        return false;
    }
    Symbol *entry = symbolOf(symbol);
    if ((entry == NULL) || (entry->kind != MHP_KIND_COMMAND) || ((entry->flags & SYMBOL_RESOLVED) == 0)) {
        return false;
    }

    MHPWriter writer = beginMessage();
    writer.u16(entry->handle);
    writer.u32(++entry->out.sequence);
    writer.f32(value);
    writer.u32(0);
    endMessage(MHP_MSG_CONTROL_SET, MHP_FLAG_NONE, writer);
    return true;
}

bool MHPClient::button(uint8_t symbol, bool pressed)
{
    Symbol *entry = symbolOf(symbol);
    if ((entry == NULL) || (entry->kind != MHP_KIND_COMMAND) || !ready()) {
        return false;
    }
    if (entry->out.state < 0) {
        /* baseline: the position held at connect time is not an event */
        entry->out.state = (pressed ? 1 : 0);
        return false;
    }
    if ((entry->out.state != 0) == pressed) {
        return false;
    }
    if (!sendCommand(symbol, pressed ? MHP_PRESS : MHP_RELEASE)) {
        /* the change is still to be sent, the next call tries again */
        return false;
    }
    entry->out.state = (pressed ? 1 : 0);
    return true;
}

bool MHPClient::button(uint8_t onSymbol, uint8_t offSymbol, bool state)
{
    Symbol *entry = symbolOf(onSymbol);
    if ((entry == NULL) || (entry->kind != MHP_KIND_COMMAND) || !ready()) {
        return false;
    }
    if (entry->out.state < 0) {
        entry->out.state = (state ? 1 : 0);
        return false;
    }
    if ((entry->out.state != 0) == state) {
        return false;
    }
    if (!queueCommand(onSymbol, state ? onSymbol : offSymbol, MHP_PRESS, 0.0f, 0.0f)) {
        return false;
    }
    entry->out.state = (state ? 1 : 0);
    return true;
}

bool MHPClient::control(uint8_t symbol, float value, float deadband, uint16_t minIntervalMs)
{
    Symbol *entry = symbolOf(symbol);
    if ((entry == NULL) || (entry->kind != MHP_KIND_COMMAND) || !ready()) {
        return false;
    }
    uint32_t const now = millis();
    if ((entry->out.sent != MHP_NOT_SENT) && (fabs(value - entry->out.sent) < deadband)) {
        if (entry->out.repeat && ((now - entry->out.sentAt) >= MHP_CONTROL_REPEAT_MS)) {
            entry->out.repeat = false;
            setControl(symbol, entry->out.sent);
        }
        return false;
    }
    if ((entry->out.sent != MHP_NOT_SENT) && ((now - entry->out.sentAt) < minIntervalMs)) {
        return false;
    }
    if (!setControl(symbol, value)) {
        return false;
    }
    entry->out.sent = value;
    entry->out.sentAt = now;
    entry->out.repeat = true;
    return true;
}

void MHPClient::servicePending()
{
    uint32_t const now = millis();
    for (uint8_t index = 0; index < MHP_MAX_PENDING; ++index) {
        Pending &pending = m_pending[index];
        if (!pending.active) {
            continue;
        }
        if (!pending.sent) {
            if (!isBlocked(pending)) {
                transmitPending(pending);
            }
            continue;
        }
        if ((now - pending.sentAt) < ackTimeout(pending.retries)) {
            continue;
        }
        if (pending.retries >= MHP_ACK_RETRIES) {
            pending.active = false;
            if (m_onError != NULL) {
                /* no answer at all; MHP_ERR_NONE means "gave up waiting" */
                m_onError(MHP_MSG_COMMAND_EVENT, MHP_ERR_NONE);
            }
            continue;
        }
        ++pending.retries;
        ++m_statistics.retransmissions;
        transmitPending(pending);
    }
}

void MHPClient::receive()
{
    uint16_t budget = MHP_READ_BUDGET;
    while ((budget-- > 0) && (m_stream.available() > 0)) {
        int const byte = m_stream.read();
        if (byte < 0) {
            break;
        }
        if (m_decoder.feed((uint8_t)byte)) {
            handleFrame(m_decoder.data(), m_decoder.length());
        }
    }
}

void MHPClient::handleFrame(const uint8_t *packet, uint16_t size)
{
    if (size < MHP_FRAME_OVERHEAD) {
        ++m_statistics.lengthErrors;
        return;
    }
    uint16_t const magic = (uint16_t)packet[0] | ((uint16_t)packet[1] << 8);
    if (magic != MHP_MAGIC) {
        ++m_statistics.frameErrors;
        return;
    }
    uint16_t const headerSize = packet[5];
    uint16_t const payloadLength = (uint16_t)packet[20] | ((uint16_t)packet[21] << 8);
    if ((headerSize < MHP_HEADER_SIZE) || ((uint32_t)headerSize + payloadLength + MHP_CRC_SIZE != size)) {
        ++m_statistics.lengthErrors;
        return;
    }
    uint32_t const expected = (uint32_t)packet[size - 4]
        | ((uint32_t)packet[size - 3] << 8)
        | ((uint32_t)packet[size - 2] << 16)
        | ((uint32_t)packet[size - 1] << 24);
    if (expected != mhpCrc32c(packet, (uint16_t)(size - MHP_CRC_SIZE))) {
        ++m_statistics.crcErrors;
        return;
    }
    if (packet[2] != MHP_PROTOCOL_MAJOR) {
        ++m_statistics.frameErrors;
        return;
    }

    uint8_t const flags = packet[4];
    uint16_t const type = (uint16_t)packet[6] | ((uint16_t)packet[7] << 8);
    uint32_t const session = (uint32_t)packet[8]
        | ((uint32_t)packet[9] << 8)
        | ((uint32_t)packet[10] << 16)
        | ((uint32_t)packet[11] << 24);

    ++m_statistics.rxFrames;
    m_statistics.lastFrameMs = millis();

    MHPReader reader(packet + headerSize, payloadLength);

    if (type == MHP_MSG_WELCOME) {
        handleWelcome(reader);
        return;
    }

    /* the simulator rejects our session: it restarted, or dropped us for being
       silent too long. the answer carries its own session id, so this has to be
       checked before the session filter below */
    if ((type == MHP_MSG_NACK) && (m_sessionId != 0)) {
        MHPReader peek(packet + headerSize, payloadLength);
        peek.u32();
        peek.u16();
        uint16_t const error = peek.u16();
        if (peek.ok() && (error == MHP_ERR_INVALID_SESSION)) {
            /* a rejection which was already on its way when the current session was handed to
               us refers to the previous one. acting on it would tear down a session which is
               perfectly good and restart the handshake, over and over */
            if ((millis() - m_sessionStartedAt) >= MHP_REQUEST_TIMEOUT_MS) {
                resetSession(true);
            }
            return;
        }
    }

    /* everything else belongs to the session we are in */
    if ((m_sessionId == 0) || (session != m_sessionId)) {
        return;
    }

    switch (type) {
    case MHP_MSG_PING:
        sendPong(reader.u32());
        break;
    case MHP_MSG_PONG: {
        uint32_t const token = reader.u32();
        if (m_pingPending && (token == m_pingToken)) {
            m_statistics.roundTripMs = (uint16_t)(millis() - m_pingSentAt);
            m_pingPending = false;
        }
        break;
    }
    case MHP_MSG_HEARTBEAT:
        break;
    case MHP_MSG_ACK:
        handleAck(reader, true);
        break;
    case MHP_MSG_NACK:
        handleAck(reader, false);
        break;
    case MHP_MSG_SYMBOLS_RESOLVED:
        handleSymbolsResolved(reader);
        break;
    case MHP_MSG_SUBSCRIBE_RESULT:
        handleSubscribeResult(reader);
        break;
    case MHP_MSG_SYMBOL_INFO:
        handleSymbolInfo(reader);
        break;
    case MHP_MSG_STATE_UPDATE:
        handleStateUpdate(reader, flags);
        break;
    case MHP_MSG_SYMBOL_CONTEXT_CHANGED:
        if (m_onContext != NULL) {
            m_onContext();
        }
        break;
    case MHP_MSG_DIAGNOSTIC_RUN:
        handleDiagnosticRun(reader, flags);
        break;
    case MHP_MSG_DIAGNOSTIC_CANCEL:
        handleDiagnosticCancel(reader);
        break;
    case MHP_MSG_DIAGNOSTIC_PROMPT_RESULT:
        handlePromptResult(reader);
        break;
    default:
        break;
    }
}

void MHPClient::handleWelcome(MHPReader &reader)
{
    uint8_t const major = reader.u8();
    reader.u8();
    uint32_t const session = reader.u32();
    uint16_t const frameSize = reader.u16();
    uint16_t const heartbeat = reader.u16();

    if (!reader.ok() || (major != MHP_PROTOCOL_MAJOR) || (session == 0)) {
        return;
    }

    if (session == m_sessionId) {
        /* the answer to a greeting repeated in the meantime; what is under way goes on */
        return;
    }

    if (m_sessionId != 0) {
        /* handles and commands of the previous session mean nothing in the new one */
        resetSession(true);
    }
    m_sessionId = session;
    m_sessionStartedAt = millis();
    m_sequence = 0;
    m_frameSize = frameSize;
    if (m_frameSize > MHP_FRAME_SIZE) {
        m_frameSize = MHP_FRAME_SIZE;
    }
    if (m_frameSize < MHP_FRAME_SIZE_MIN) {
        m_frameSize = MHP_FRAME_SIZE_MIN;
    }
    m_heartbeatInterval = (heartbeat >= 50 ? heartbeat : 500);
    m_link = MHP_LINK_RESOLVING;
    m_cursor = 0;
    m_requestRetries = 0;
    m_lastHeartbeat = millis();
    m_statistics.lastFrameMs = millis();
    ++m_statistics.sessions;

    sendResolveChunk();
}

void MHPClient::handleSymbolsResolved(MHPReader &reader)
{
    uint32_t const transaction = reader.u32();
    uint8_t const count = reader.u8();
    if (!reader.ok() || (transaction != m_requestTransaction) || (m_link != MHP_LINK_RESOLVING)) {
        return;
    }

    for (uint8_t item = 0; item < count; ++item) {
        uint16_t const handle = reader.u16();
        uint8_t const kind = reader.u8();
        uint8_t const type = reader.u8();
        uint8_t const access = reader.u8();
        if (!reader.ok()) {
            return;
        }
        uint8_t const index = (uint8_t)(m_cursor + item);
        if (index >= m_cursorEnd) {
            continue;
        }
        Symbol &symbol = m_symbols[index];
        symbol.handle = handle;
        symbol.type = type;
        symbol.access = access;
        if (handle != 0) {
            symbol.flags |= SYMBOL_RESOLVED;
            (void)kind;
        } else if (m_onError != NULL) {
            m_onError(MHP_MSG_RESOLVE_SYMBOLS, MHP_ERR_UNKNOWN_SYMBOL);
        }
    }

    m_cursor = m_cursorEnd;
    m_requestRetries = 0;
    if (m_cursor >= m_symbolCount) {
        m_link = MHP_LINK_SUBSCRIBING;
        m_cursor = 0;
        sendSubscribeChunk();
    } else {
        sendResolveChunk();
    }
}

void MHPClient::handleSubscribeResult(MHPReader &reader)
{
    uint32_t const transaction = reader.u32();
    uint8_t const count = reader.u8();
    if (!reader.ok() || (transaction != m_requestTransaction) || (m_link != MHP_LINK_SUBSCRIBING)) {
        return;
    }

    for (uint8_t item = 0; item < count; ++item) {
        uint16_t const handle = reader.u16();
        uint16_t const error = reader.u16();
        if (!reader.ok()) {
            return;
        }
        uint8_t const index = symbolByHandle(handle);
        if (index == MHP_INVALID_SYMBOL) {
            continue;
        }
        if (error == MHP_ERR_NONE) {
            m_symbols[index].flags |= SYMBOL_SUBSCRIBED;
        } else if (m_onError != NULL) {
            m_onError(MHP_MSG_SUBSCRIBE, error);
        }
    }

    m_cursor = m_cursorEnd;
    m_requestRetries = 0;
    sendSubscribeChunk();
}

void MHPClient::handleSymbolInfo(MHPReader &reader)
{
    if (m_onSymbolInfo == NULL) {
        return;
    }
    char unit[12];
    MHPSymbolInfo info;
    reader.u32();
    uint16_t const handle = reader.u16();
    info.kind = reader.u8();
    info.type = reader.u8();
    info.access = reader.u8();
    uint8_t const range = reader.u8();
    info.minimum = reader.f32();
    info.maximum = reader.f32();
    reader.skipString();
    reader.str(unit, sizeof(unit));
    if (!reader.ok()) {
        return;
    }
    info.symbol = symbolByHandle(handle);
    info.hasMinimum = ((range & 0x01) != 0);
    info.hasMaximum = ((range & 0x02) != 0);
    info.unit = unit;
    m_onSymbolInfo(info);
}

void MHPClient::handleStateUpdate(MHPReader &reader, uint8_t flags)
{
    (void)flags;
    uint16_t const count = reader.u16();
    for (uint16_t item = 0; item < count; ++item) {
        uint16_t const handle = reader.u16();
        uint8_t const type = reader.u8();
        uint8_t const quality = reader.u8();
        float const number = readValue(reader, type);
        if (!reader.ok()) {
            return;
        }
        uint8_t const index = symbolByHandle(handle);
        if ((index == MHP_INVALID_SYMBOL) || (m_symbols[index].kind != MHP_KIND_STATE)) {
            continue;
        }
        Symbol &symbol = m_symbols[index];
        symbol.value.number = number;
        symbol.value.type = type;
        symbol.value.quality = quality;
        if (m_onState != NULL) {
            m_onState(index, symbol.value);
        }
    }
}

void MHPClient::handleAck(MHPReader &reader, bool positive)
{
    uint32_t const transaction = reader.u32();
    uint16_t const message = reader.u16();
    uint16_t const error = (positive ? (uint16_t)MHP_ERR_NONE : reader.u16());
    if (!reader.ok()) {
        return;
    }

    if (!positive) {
        ++m_statistics.nacks;
    }

    for (uint8_t index = 0; index < MHP_MAX_PENDING; ++index) {
        if (m_pending[index].active && (m_pending[index].transaction == transaction)) {
            if (isTransient(error)) {
                /* stays pending, so it goes out again after its timeout */
                return;
            }
            m_pending[index].active = false;
            break;
        }
    }

    if (!positive && (m_onError != NULL)) {
        m_onError(message, error);
    }
}

/* ---- diagnostic routines and the text log ------------------------------- */

uint8_t MHPClient::addDiagnostic(const char *name)
{
    if ((m_diagnosticCount >= MHP_MAX_DIAGNOSTICS) || (name == NULL)) {
        return MHP_INVALID_SYMBOL;
    }
    m_diagnostics[m_diagnosticCount] = name;
    return m_diagnosticCount++;
}

void MHPClient::sendDiagnosticFunctions()
{
    if (m_diagnosticCount == 0) {
        return;
    }
    MHPWriter writer = beginMessage();
    writer.u8(m_diagnosticCount);
    for (uint8_t index = 0; index < m_diagnosticCount; ++index) {
        writer.u8(index);
        writer.str(m_diagnostics[index]);
    }
    endMessage(MHP_MSG_DIAGNOSTIC_FUNCTIONS, MHP_FLAG_NONE, writer);
}

void MHPClient::sendDiagnosticStatus(uint8_t state, uint8_t progress, const char *message)
{
    if (!connected()) {
        return;
    }
    MHPWriter writer = beginMessage();
    writer.u8(m_diagnosticFunction);
    writer.u8(state);
    writer.u8(progress);
    writer.str(message != NULL ? message : "");
    endMessage(MHP_MSG_DIAGNOSTIC_STATUS, MHP_FLAG_NONE, writer);
}

void MHPClient::handleDiagnosticRun(MHPReader &reader, uint8_t flags)
{
    uint32_t const transaction = reader.u32();
    uint8_t const function = reader.u8();
    bool const acknowledge = ((flags & MHP_FLAG_ACK_REQUIRED) != 0);

    uint16_t error = MHP_ERR_NONE;
    if (!reader.ok()) {
        error = MHP_ERR_INVALID_LENGTH;
    }
    else if (function >= m_diagnosticCount) {
        error = MHP_ERR_UNKNOWN_HANDLE;
    }
    else if (m_diagnosticActive) {
        error = MHP_ERR_BUSY;
    }
    else if (!ready()) {
        error = MHP_ERR_NOT_READY;
    }

    if (acknowledge) {
        MHPWriter writer = beginMessage();
        writer.u32(transaction);
        writer.u16(MHP_MSG_DIAGNOSTIC_RUN);
        if (error != MHP_ERR_NONE) {
            writer.u16(error);
        }
        endMessage(
            (error == MHP_ERR_NONE) ? (uint16_t)MHP_MSG_ACK : (uint16_t)MHP_MSG_NACK,
            (error == MHP_ERR_NONE) ? (uint8_t)MHP_FLAG_RESPONSE : (uint8_t)(MHP_FLAG_RESPONSE | MHP_FLAG_ERROR),
            writer);
    }

    if (error != MHP_ERR_NONE) {
        return;
    }

    m_diagnosticActive = true;
    m_diagnosticFunction = function;
    cancelPrompt();
    sendDiagnosticStatus(MHP_DIAGNOSTIC_RUNNING, 0, "started");

    if (m_onDiagnosticRun != NULL) {
        m_onDiagnosticRun(function);
    }
}

void MHPClient::handleDiagnosticCancel(MHPReader &reader)
{
    reader.u8();
    if (!m_diagnosticActive) {
        return;
    }
    uint8_t const function = m_diagnosticFunction;
    cancelPrompt();
    if (m_onDiagnosticCancel != NULL) {
        m_onDiagnosticCancel(function);
    }
    if (m_diagnosticActive) {
        /* the sketch did not end the routine itself */
        diagnosticFinished(false, "cancelled");
    }
}

void MHPClient::handlePromptResult(MHPReader &reader)
{
    uint32_t const id = reader.u32();
    uint8_t const option = reader.u8();
    if (!reader.ok() || !m_promptPending || (id != m_promptId)) {
        return;
    }
    m_promptPending = false;
    m_promptAnswered = true;
    m_promptOption = option;
}

bool MHPClient::prompt(const char *text, const char *option0, const char *option1, const char *option2)
{
    if (!ready() || !m_diagnosticActive || (text == NULL) || m_promptPending) {
        return false;
    }

    m_promptText = text;
    m_promptOptions[0] = option0;
    m_promptOptions[1] = option1;
    m_promptOptions[2] = option2;
    m_promptOptionCount = 0;
    for (uint8_t index = 0; index < 3; ++index) {
        if (m_promptOptions[index] == NULL) {
            break;
        }
        ++m_promptOptionCount;
    }

    ++m_promptId;
    m_promptAnswered = false;
    m_promptPending = true;
    sendPrompt();
    return true;
}

void MHPClient::sendPrompt()
{
    MHPWriter writer = beginMessage();
    writer.u32(m_promptId);
    writer.str(m_promptText);
    writer.u8(m_promptOptionCount);
    for (uint8_t index = 0; index < m_promptOptionCount; ++index) {
        writer.str(m_promptOptions[index]);
    }
    endMessage(MHP_MSG_DIAGNOSTIC_PROMPT, MHP_FLAG_NONE, writer);
    m_promptSentAt = millis();
}

uint8_t MHPClient::promptResult()
{
    m_promptAnswered = false;
    return m_promptOption;
}

void MHPClient::cancelPrompt()
{
    m_promptPending = false;
    m_promptAnswered = false;
    m_promptOption = MHP_PROMPT_DISMISSED;
}

void MHPClient::diagnosticProgress(uint8_t percent, const char *message)
{
    if (!m_diagnosticActive) {
        return;
    }
    sendDiagnosticStatus(MHP_DIAGNOSTIC_RUNNING, (percent <= 100 ? percent : 100), message);
}

void MHPClient::diagnosticFinished(bool success, const char *message)
{
    if (!m_diagnosticActive) {
        return;
    }
    cancelPrompt();
    sendDiagnosticStatus(success ? MHP_DIAGNOSTIC_SUCCEEDED : MHP_DIAGNOSTIC_FAILED, 100, message);
    m_diagnosticActive = false;
}

void MHPClient::abortDiagnostic()
{
    cancelPrompt();
    if (!m_diagnosticActive) {
        return;
    }
    uint8_t const function = m_diagnosticFunction;
    m_diagnosticActive = false;
    /* the link died mid routine; the sketch has to unwind whatever it was doing */
    if (m_onDiagnosticCancel != NULL) {
        m_onDiagnosticCancel(function);
    }
}

void MHPClient::log(uint8_t severity, const char *text)
{
    if (!connected() || (text == NULL)) {
        return;
    }
    MHPWriter writer = beginMessage();
    writer.u8(severity);
    writer.u32(millis());
    writer.str(text);
    endMessage(MHP_MSG_DEVICE_LOG, MHP_FLAG_NONE, writer);
}

void MHPClient::log(uint8_t severity, const char *text, long value)
{
    if (!connected() || (text == NULL)) {
        return;
    }

    /* built by hand, so that a log line does not drag printf into the sketch */
    char buffer[64];
    uint8_t position = 0;
    while ((text[position] != 0) && (position < (uint8_t)(sizeof(buffer) - 14))) {
        buffer[position] = text[position];
        ++position;
    }
    buffer[position++] = ' ';

    char digits[12];
    uint8_t count = 0;
    bool const negative = (value < 0);
    unsigned long magnitude = (unsigned long)(negative ? -value : value);
    do {
        digits[count++] = (char)('0' + (magnitude % 10));
        magnitude /= 10;
    } while ((magnitude > 0) && (count < sizeof(digits)));

    if (negative) {
        buffer[position++] = '-';
    }
    while (count > 0) {
        buffer[position++] = digits[--count];
    }
    buffer[position] = 0;

    log(severity, buffer);
}

void MHPClient::poll()
{
    if (m_started == 0) {
        return;
    }

    receive();

    uint32_t const now = millis();

    if (m_sessionId == 0) {
        if ((now - m_lastHello) >= MHP_REQUEST_TIMEOUT_MS) {
            sendHello();
        }
        return;
    }

    /* the session ends when the simulator goes quiet for too long */
    if ((now - m_statistics.lastFrameMs) > ((uint32_t)m_heartbeatInterval * m_timeoutCount)) {
        resetSession(true);
        return;
    }

    if ((m_link == MHP_LINK_RESOLVING) || (m_link == MHP_LINK_SUBSCRIBING)) {
        /* each retry waits longer than the last, so a slow link gets a chance to answer rather
           than being asked again before its reply arrives. the session itself is torn down only
           by the heartbeat timeout above: while frames keep arriving the link is alive, and
           restarting the handshake would throw away the progress already made */
        uint32_t interval = (uint32_t)MHP_REQUEST_TIMEOUT_MS * (1 + m_requestRetries);
        if (interval > MHP_REQUEST_INTERVAL_MAX_MS) {
            interval = MHP_REQUEST_INTERVAL_MAX_MS;
        }
        if ((now - m_lastRequest) >= interval) {
            if (m_requestRetries < 250) {
                ++m_requestRetries;
            }
            if (m_link == MHP_LINK_RESOLVING) {
                /* the chunk is rebuilt from the same cursor, so the retry is identical */
                sendResolveChunk();
            } else {
                sendSubscribeChunk();
            }
        }
    }

    if ((now - m_lastHeartbeat) >= m_heartbeatInterval) {
        sendHeartbeat();
    }

    if ((m_pingInterval > 0) && !m_pingPending && ((now - m_lastPing) >= ((uint32_t)m_pingInterval * 1000UL))) {
        sendPing();
    } else if (m_pingPending && ((now - m_pingSentAt) > 2000UL)) {
        m_pingPending = false;
        m_lastPing = now;
    }

    servicePending();

    /* a lost prompt would leave the routine waiting for an answer forever */
    if (m_promptPending && ((now - m_promptSentAt) > 2000UL)) {
        sendPrompt();
    }
}
