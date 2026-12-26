/*
    MaSzyna Hardware Protocol v2 (MHPv2) - Arduino client library
    Session layer: handshake, symbol resolution, subscriptions, commands.

    This Source Code Form is subject to the terms of the Mozilla Public License,
    v. 2.0. If a copy of the MPL was not distributed with this file, You can
    obtain one at http://mozilla.org/MPL/2.0/.
*/

#ifndef MHP_CLIENT_H
#define MHP_CLIENT_H

#include <Arduino.h>
#include "MHPProtocol.h"
#include "MHPCodec.h"

/*  Compile time limits. Define them before including the library, or through
    build flags, to trade RAM for capacity:

        -DMHP_MAX_SYMBOLS=8 -DMHP_FRAME_SIZE=96

    Rough cost: MHP_FRAME_SIZE bytes for the receive buffer, the same for the
    transmit buffer, and about 32 bytes per symbol.                            */

#ifndef MHP_MAX_SYMBOLS
#define MHP_MAX_SYMBOLS 16
#endif

#ifndef MHP_FRAME_SIZE
#define MHP_FRAME_SIZE 192
#endif

#ifndef MHP_MAX_PENDING
#define MHP_MAX_PENDING 4
#endif

#ifndef MHP_MAX_DIAGNOSTICS
#define MHP_MAX_DIAGNOSTICS 4
#endif

#if MHP_FRAME_SIZE < MHP_FRAME_SIZE_MIN
#error "MHP_FRAME_SIZE must be at least 64"
#endif

/* one value received from the simulator */
struct MHPValue
{
    float number;
    uint8_t type;
    uint8_t quality;
};

/* metadata answered by QUERY_SYMBOL */
struct MHPSymbolInfo
{
    uint8_t symbol;
    uint8_t kind;
    uint8_t type;
    uint8_t access;
    bool hasMinimum;
    bool hasMaximum;
    float minimum;
    float maximum;
    const char *unit;
};

/* link and protocol counters, mirroring what the simulator shows in its debug panel */
struct MHPStatistics
{
    uint32_t rxFrames;
    uint32_t txFrames;
    uint16_t crcErrors;
    uint16_t frameErrors;
    uint16_t lengthErrors;
    uint16_t nacks;
    uint16_t retransmissions;
    uint16_t sessions;
    uint16_t roundTripMs;
    uint32_t lastFrameMs;
};

typedef void (*MHPStateHandler)(uint8_t symbol, const MHPValue &value);
typedef void (*MHPEventHandler)();
typedef void (*MHPErrorHandler)(uint16_t message, uint16_t error);
typedef void (*MHPSymbolInfoHandler)(const MHPSymbolInfo &info);
/* called when the simulator asks the device to start or stop a diagnostic routine */
typedef void (*MHPDiagnosticHandler)(uint8_t function);

class MHPClient
{
public:
    explicit MHPClient(Stream &stream);

    /* ---- configuration, before begin() ---------------------------------- */

    /* registers a state symbol and subscribes to it; returns the symbol id */
    uint8_t subscribeState(const char *name, uint8_t mode = MHP_ON_CHANGE, uint16_t periodMs = 100, float deadband = 0.0f);
    /* registers a state symbol without subscribing (for QUERY_SYMBOL only) */
    uint8_t addState(const char *name);
    /* registers a command symbol, for sendCommand() and setControl() */
    uint8_t addCommand(const char *name);

    void setDeviceId(const char *id) { m_deviceId = id; }
    void setFirmwareVersion(const char *version) { m_firmware = version; }
    void setHardwareVersion(const char *version) { m_hardware = version; }
    void setCapabilities(uint32_t capabilities) { m_capabilities = capabilities; }
    /* frame size advertised in HELLO; never larger than MHP_FRAME_SIZE */
    void setFrameSize(uint16_t bytes);
    /* how many missed heartbeat intervals end the session, default 5 */
    void setHeartbeatTimeout(uint8_t missed) { m_timeoutCount = (missed > 1 ? missed : 2); }
    /* interval of the round trip time measurement, 0 disables it */
    void setPingInterval(uint16_t seconds) { m_pingInterval = seconds; }

    void onState(MHPStateHandler handler) { m_onState = handler; }
    void onReady(MHPEventHandler handler) { m_onReady = handler; }
    void onDisconnect(MHPEventHandler handler) { m_onDisconnect = handler; }
    void onError(MHPErrorHandler handler) { m_onError = handler; }
    void onSymbolInfo(MHPSymbolInfoHandler handler) { m_onSymbolInfo = handler; }
    /* called when the simulator reports a change of the controlled vehicle */
    void onContextChange(MHPEventHandler handler) { m_onContext = handler; }
    void onDiagnosticRun(MHPDiagnosticHandler handler) { m_onDiagnosticRun = handler; }
    void onDiagnosticCancel(MHPDiagnosticHandler handler) { m_onDiagnosticCancel = handler; }

    /* ---- diagnostic routines offered to the simulator ------------------- */

    /* registers a routine the operator can start from the simulator debug panel;
       returns its function id, or MHP_INVALID_SYMBOL when the table is full */
    uint8_t addDiagnostic(const char *name);

    bool diagnosticActive() const { return m_diagnosticActive; }
    uint8_t diagnosticFunction() const { return m_diagnosticFunction; }
    /* reports how far the routine got; shown in the debug panel */
    void diagnosticProgress(uint8_t percent, const char *message = NULL);
    /* ends the routine; the device goes back to its normal loop afterwards */
    void diagnosticFinished(bool success, const char *message = NULL);

    /* asks the simulator to show a message box and to report back which button was
       pressed. Only one prompt at a time, and only while a routine is running.
       With no labels the simulator shows a single OK button. */
    bool prompt(const char *text, const char *option0 = NULL, const char *option1 = NULL, const char *option2 = NULL);
    /* true while the user has not answered yet */
    bool promptPending() const { return m_promptPending; }
    /* true once an answer arrived and has not been read */
    bool promptAnswered() const { return m_promptAnswered; }
    /* reads the answer and clears it: option index, or MHP_PROMPT_DISMISSED */
    uint8_t promptResult();
    /* drops a prompt the device no longer cares about */
    void cancelPrompt();

    /* ---- text log ------------------------------------------------------- */

    /* sends one line to the simulator log and to its debug panel */
    void log(uint8_t severity, const char *text);
    void logDebug(const char *text) { log(MHP_LOG_DEBUG, text); }
    void logInfo(const char *text) { log(MHP_LOG_INFO, text); }
    void logWarning(const char *text) { log(MHP_LOG_WARNING, text); }
    void logError(const char *text) { log(MHP_LOG_ERROR, text); }
    /* the same with a number appended, so a sketch does not need to build strings */
    void log(uint8_t severity, const char *text, long value);

    /* ---- operation ------------------------------------------------------ */

    void begin(const char *deviceName, const char *deviceRole);
    /* call from loop(), as often as possible; never blocks waiting for data */
    void poll();

    bool connected() const { return m_sessionId != 0; }
    bool ready() const { return m_link == MHP_LINK_READY; }
    uint8_t linkState() const { return m_link; }
    uint32_t sessionId() const { return m_sessionId; }
    uint16_t frameSize() const { return m_frameSize; }
    const MHPStatistics &statistics() const { return m_statistics; }
    /* milliseconds since the last valid frame arrived */
    uint32_t silenceMs() const { return millis() - m_statistics.lastFrameMs; }

    /* ---- reading simulator state ---------------------------------------- */

    const MHPValue &value(uint8_t symbol) const;
    float getFloat(uint8_t symbol) const;
    long getLong(uint8_t symbol) const;
    bool getBool(uint8_t symbol) const;
    uint8_t quality(uint8_t symbol) const;
    /* true when the value can be trusted right now */
    bool isValid(uint8_t symbol) const { return quality(symbol) == MHP_QUALITY_VALID; }
    /* false when the symbol does not apply to the current vehicle */
    bool isApplicable(uint8_t symbol) const;
    bool isResolved(uint8_t symbol) const;
    uint16_t handleOf(uint8_t symbol) const;

    /* ---- driving the simulator ------------------------------------------ */

    /* discrete command, retransmitted until acknowledged; the next one with the same symbol
       waits for its turn, so a press never overtakes the release before it. false when all
       of the MHP_MAX_PENDING slots are taken: try again later */
    bool sendCommand(uint8_t symbol, uint8_t action = MHP_PRESS, float parameter1 = 0.0f, float parameter2 = 0.0f);
    /* discrete command without acknowledgement, for high rate or optional actions */
    bool sendCommandFast(uint8_t symbol, uint8_t action = MHP_PRESS, float parameter1 = 0.0f, float parameter2 = 0.0f);
    /* continuous control; idempotent, carries its own sequence number */
    bool setControl(uint8_t symbol, float value);

    /* button helper: sends PRESS and RELEASE on transitions only, and treats the
       state seen right after connecting as the baseline, so a switch which is
       already closed does not fire an event */
    bool button(uint8_t symbol, bool pressed);
    /* two command switch: one command for the closed state, one for the open one */
    bool button(uint8_t onSymbol, uint8_t offSymbol, bool state);
    /* analogue control helper: sends only real movement, at a bounded rate, and the position
       it stopped at once more, in case that very frame got lost on the line */
    bool control(uint8_t symbol, float value, float deadband = 0.002f, uint16_t minIntervalMs = 20);

    /* optional device diagnostics, shown in the simulator debug panel */
    void sendDiagnostics(float supplyVoltage = 0.0f, float temperature = 0.0f, uint32_t rxOverflows = 0, uint32_t txOverflows = 0, uint32_t watchdogResets = 0, const char *build = NULL);
    /* asks for the metadata of a symbol; answered through onSymbolInfo() */
    bool querySymbol(uint8_t symbol);

    /* number of registered symbols */
    uint8_t symbolCount() const { return m_symbolCount; }
    const char *symbolName(uint8_t symbol) const;

private:
    struct Symbol
    {
        const char *name;
        uint16_t handle;
        uint16_t period;
        float deadband;
        uint8_t kind;
        uint8_t type;
        uint8_t access;
        uint8_t mode;
        uint8_t flags;
        union {
            MHPValue value;
            struct {
                float sent;
                uint32_t sentAt;
                uint32_t sequence;
                /* buttons: the last position sent, -1 before the first reading */
                int8_t state;
                /* controls: the position reached has still to be sent once more */
                bool repeat;
            } out;
        };
    };

    struct Pending
    {
        uint32_t transaction;
        uint32_t sentAt;
        float parameter1;
        float parameter2;
        uint8_t symbol;
        uint8_t action;
        uint8_t retries;
        /* commands of one group are delivered strictly in the order they were given */
        uint8_t group;
        bool active;
        bool sent;
    };

    enum { SYMBOL_SUBSCRIBE = 0x01, SYMBOL_RESOLVED = 0x02, SYMBOL_SUBSCRIBED = 0x04 };

    uint8_t addSymbol(const char *name, uint8_t kind);
    Symbol *symbolOf(uint8_t index);
    const Symbol *symbolOf(uint8_t index) const;
    uint8_t symbolByHandle(uint16_t handle) const;

    void resetSession(bool notify);
    void receive();
    void handleFrame(const uint8_t *packet, uint16_t size);
    void handleWelcome(MHPReader &reader);
    void handleSymbolsResolved(MHPReader &reader);
    void handleSubscribeResult(MHPReader &reader);
    void handleSymbolInfo(MHPReader &reader);
    void handleStateUpdate(MHPReader &reader, uint8_t flags);
    void handleAck(MHPReader &reader, bool positive);
    void handleDiagnosticRun(MHPReader &reader, uint8_t flags);
    void handleDiagnosticCancel(MHPReader &reader);
    void handlePromptResult(MHPReader &reader);
    void sendDiagnosticFunctions();
    void sendDiagnosticStatus(uint8_t state, uint8_t progress, const char *message);
    void sendPrompt();
    void abortDiagnostic();

    MHPWriter beginMessage();
    void endMessage(uint16_t type, uint8_t flags, const MHPWriter &writer);
    void sendHello();
    void sendResolveChunk();
    void sendSubscribeChunk();
    void sendDeviceReady();
    void sendHeartbeat();
    void sendPing();
    void sendPong(uint32_t token);
    bool sendCommandEvent(uint32_t transaction, uint8_t symbol, uint8_t action, float parameter1, float parameter2, bool acknowledge);
    bool queueCommand(uint8_t group, uint8_t symbol, uint8_t action, float parameter1, float parameter2);
    void transmitPending(Pending &pending);
    /* true while an older command of the same group waits for its answer */
    bool isBlocked(const Pending &pending) const;
    void servicePending();

    Stream &m_stream;

    uint8_t m_rxBuffer[MHP_FRAME_SIZE];
    uint8_t m_txBuffer[MHP_FRAME_SIZE];
    MHPFrameDecoder m_decoder;

    Symbol m_symbols[MHP_MAX_SYMBOLS];
    uint8_t m_symbolCount;
    Pending m_pending[MHP_MAX_PENDING];

    const char *m_deviceName;
    const char *m_deviceRole;
    const char *m_deviceId;
    const char *m_firmware;
    const char *m_hardware;
    uint32_t m_capabilities;

    uint32_t m_sessionId;
    uint32_t m_sessionStartedAt;
    uint32_t m_sequence;
    uint32_t m_transaction;
    uint16_t m_frameSize;
    uint16_t m_requestedFrameSize;
    uint16_t m_heartbeatInterval;
    uint8_t m_timeoutCount;
    uint8_t m_link;
    uint8_t m_started;

    uint32_t m_lastHello;
    uint32_t m_lastHeartbeat;
    uint32_t m_lastRequest;
    uint32_t m_pingSentAt;
    uint32_t m_pingToken;
    uint16_t m_pingInterval;
    uint32_t m_lastPing;
    bool m_pingPending;

    uint32_t m_requestTransaction;
    uint8_t m_cursor;
    uint8_t m_cursorEnd;
    uint8_t m_requestRetries;

    MHPStatistics m_statistics;
    MHPValue m_novalue;

    MHPStateHandler m_onState;
    MHPEventHandler m_onReady;
    MHPEventHandler m_onDisconnect;
    MHPErrorHandler m_onError;
    MHPSymbolInfoHandler m_onSymbolInfo;
    MHPEventHandler m_onContext;
    MHPDiagnosticHandler m_onDiagnosticRun;
    MHPDiagnosticHandler m_onDiagnosticCancel;

    const char *m_diagnostics[MHP_MAX_DIAGNOSTICS];
    uint8_t m_diagnosticCount;
    uint8_t m_diagnosticFunction;
    bool m_diagnosticActive;

    uint32_t m_promptId;
    uint32_t m_promptSentAt;
    const char *m_promptText;
    const char *m_promptOptions[3];
    uint8_t m_promptOptionCount;
    uint8_t m_promptOption;
    bool m_promptPending;
    bool m_promptAnswered;
};

/* maps a raw reading onto an output range, clamped; handy for potentiometers */
float mhpScale(long raw, long rawMin, long rawMax, float outMin = 0.0f, float outMax = 1.0f);

#endif
