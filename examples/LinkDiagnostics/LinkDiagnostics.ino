/*
    MHPv2 - link diagnostics

    Subscribes to a couple of symbols and prints the state of the link to the USB
    serial port once a second. Useful when bringing up a new desk or chasing a
    flaky cable: the counters here mirror what the simulator shows in its own
    debug panel, so the two ends can be compared.

    Needs a board with two serial ports (Mega, Leonardo, ESP32, RP2040, STM32).

    eu07.ini:
        uart2 COM4 115200
        uart2debug yes
*/

#include <MHPv2.h>

#define MHP_PORT Serial1
#define LOG_PORT Serial

MHPClient mhp(MHP_PORT);

uint8_t symVelocity;
uint8_t symPipe;
uint8_t symDistance;

uint32_t lastReport = 0;

const char *linkName(uint8_t state)
{
    switch (state) {
    case MHP_LINK_HELLO: return "waiting for WELCOME";
    case MHP_LINK_RESOLVING: return "resolving symbols";
    case MHP_LINK_SUBSCRIBING: return "subscribing";
    default: return "ready";
    }
}

const char *qualityName(uint8_t quality)
{
    switch (quality) {
    case MHP_QUALITY_VALID: return "VALID";
    case MHP_QUALITY_STALE: return "STALE";
    case MHP_QUALITY_UNAVAILABLE: return "UNAVAILABLE";
    case MHP_QUALITY_INVALID: return "INVALID";
    default: return "NOT_APPLICABLE";
    }
}

void onSymbolInfo(const MHPSymbolInfo &info)
{
    LOG_PORT.print(F("symbol "));
    LOG_PORT.print(mhp.symbolName(info.symbol));
    LOG_PORT.print(F(" unit="));
    LOG_PORT.print(info.unit);
    if (info.hasMinimum && info.hasMaximum) {
        LOG_PORT.print(F(" range "));
        LOG_PORT.print(info.minimum);
        LOG_PORT.print(F(" .. "));
        LOG_PORT.print(info.maximum);
    }
    LOG_PORT.println();
}

void onReady()
{
    LOG_PORT.print(F("session "));
    LOG_PORT.print(mhp.sessionId());
    LOG_PORT.print(F(" ready, frame size "));
    LOG_PORT.println(mhp.frameSize());
    /* ask the simulator to describe the symbols, so a generic panel can scale itself */
    mhp.querySymbol(symVelocity);
    mhp.querySymbol(symPipe);
}

void onError(uint16_t message, uint16_t error)
{
    LOG_PORT.print(F("error: message 0x"));
    LOG_PORT.print(message, HEX);
    LOG_PORT.print(F(" code "));
    LOG_PORT.println(error);
}

void setup()
{
    LOG_PORT.begin(115200);
    MHP_PORT.begin(115200);

    symVelocity = mhp.subscribeState("state.velocity", MHP_PERIODIC_OR_CHANGE, 100, 0.1f);
    symPipe = mhp.subscribeState("state.pipe_pressure", MHP_PERIODIC_OR_CHANGE, 200, 0.01f);
    symDistance = mhp.subscribeState("state.distance", MHP_PERIODIC, 1000);

    mhp.onReady(onReady);
    mhp.onError(onError);
    mhp.onSymbolInfo(onSymbolInfo);

    mhp.begin("Link Diagnostics", "diag");
}

void loop()
{
    mhp.poll();

    uint32_t const now = millis();
    if ((now - lastReport) < 1000) {
        return;
    }
    lastReport = now;

    MHPStatistics const &stats = mhp.statistics();

    LOG_PORT.print(F("link: "));
    LOG_PORT.print(linkName(mhp.linkState()));
    LOG_PORT.print(F("  session "));
    LOG_PORT.print(mhp.sessionId());
    LOG_PORT.print(F("  silence "));
    LOG_PORT.print(mhp.silenceMs());
    LOG_PORT.print(F(" ms  rtt "));
    LOG_PORT.print(stats.roundTripMs);
    LOG_PORT.println(F(" ms"));

    LOG_PORT.print(F("frames rx "));
    LOG_PORT.print(stats.rxFrames);
    LOG_PORT.print(F(" tx "));
    LOG_PORT.print(stats.txFrames);
    LOG_PORT.print(F("  crc "));
    LOG_PORT.print(stats.crcErrors);
    LOG_PORT.print(F(" frame "));
    LOG_PORT.print(stats.frameErrors);
    LOG_PORT.print(F(" length "));
    LOG_PORT.print(stats.lengthErrors);
    LOG_PORT.print(F("  nack "));
    LOG_PORT.print(stats.nacks);
    LOG_PORT.print(F(" resent "));
    LOG_PORT.print(stats.retransmissions);
    LOG_PORT.print(F("  sessions "));
    LOG_PORT.println(stats.sessions);

    LOG_PORT.print(F("velocity "));
    LOG_PORT.print(mhp.getFloat(symVelocity));
    LOG_PORT.print(F(" km/h ("));
    LOG_PORT.print(qualityName(mhp.quality(symVelocity)));
    LOG_PORT.print(F(")  pipe "));
    LOG_PORT.print(mhp.getFloat(symPipe));
    LOG_PORT.print(F(" bar  distance "));
    LOG_PORT.println(mhp.getFloat(symDistance));
}
