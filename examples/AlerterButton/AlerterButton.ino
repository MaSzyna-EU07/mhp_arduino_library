/*
    MHPv2 - alerter (czuwak) button and lamps

    The smallest safety relevant panel there is: one acknowledgement button, the
    alerter and SHP lamps, and a buzzer following the audible warning.

    Three things make this different from an ordinary button:

    1. the acknowledgement is sent with sendCommand(), which waits for an ACK and
       retransmits until it gets one. A lost acknowledgement is a penalty brake
       application, so "fire and forget" is the wrong tool here;
    2. the button is debounced in hardware time, not in packets - a bouncing
       contact must not turn into a burst of commands;
    3. the position the button happens to be in when the desk connects is a
       baseline, never an event. button() does that for you, which is what stops
       a jammed or held pedal from acknowledging by itself right after a reconnect.

    A foot pedal wired in parallel with the button works without any extra code.

    Wiring (any board with a spare UART):
        Serial1 -> USB serial adapter -> the PC running MaSzyna
        D2      -> acknowledgement button to ground (INPUT_PULLUP)
        D3      -> alerter lamp
        D4      -> SHP lamp
        D5      -> buzzer (active buzzer module, or a relay)
        D13     -> link lamp

    eu07.ini:
        uart2 COM4 115200
*/

#include <MHPv2.h>

#define MHP_PORT Serial1

const uint8_t PIN_ACKNOWLEDGE = 2;
const uint8_t PIN_LAMP_ALERTER = 3;
const uint8_t PIN_LAMP_SHP = 4;
const uint8_t PIN_BUZZER = 5;
const uint8_t PIN_LAMP_LINK = 13;

/* a mechanical button settles well within this */
const uint16_t DEBOUNCE_MS = 20;

MHPClient mhp(MHP_PORT);

uint8_t cmdAcknowledge;
uint8_t stAlerter;
uint8_t stAlerterSound;
uint8_t stShp;

bool buttonState = false;        /* debounced state, true = pressed */
bool buttonRaw = false;
uint32_t buttonChangedAt = 0;

void onError(uint16_t message, uint16_t error)
{
    /* the acknowledgement never got through: the simulator did not answer, or it
       refused the command. Both are worth showing on the desk rather than hiding */
    if (message == MHP_MSG_COMMAND_EVENT) {
        mhp.logError("czuwak: brak potwierdzenia komendy");
    }
    (void)error;
}

void setup()
{
    pinMode(PIN_ACKNOWLEDGE, INPUT_PULLUP);
    pinMode(PIN_LAMP_ALERTER, OUTPUT);
    pinMode(PIN_LAMP_SHP, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    pinMode(PIN_LAMP_LINK, OUTPUT);

    MHP_PORT.begin(115200);

    /* the one command this panel sends */
    cmdAcknowledge = mhp.addCommand("command.alerteracknowledge");

    /* lamps react to changes only, there is nothing periodic about them */
    stAlerter = mhp.subscribeState("state.alerter", MHP_ON_CHANGE);
    stShp = mhp.subscribeState("state.shp", MHP_ON_CHANGE);
    /* the audible warning of the security system */
    stAlerterSound = mhp.subscribeState("state.alerter_sound", MHP_ON_CHANGE);

    mhp.setCapabilities(MHP_CAP_RECEIVE_STATE | MHP_CAP_SEND_COMMANDS);
    mhp.onError(onError);

    mhp.begin("Alerter Panel", "cab.safety");
}

/* returns true once the debounced state settles on a new value */
bool readButton()
{
    bool const raw = (digitalRead(PIN_ACKNOWLEDGE) == LOW);
    uint32_t const now = millis();

    if (raw != buttonRaw) {
        buttonRaw = raw;
        buttonChangedAt = now;
        return false;
    }
    if ((now - buttonChangedAt) < DEBOUNCE_MS) {
        return false;
    }
    if (raw == buttonState) {
        return false;
    }
    buttonState = raw;
    return true;
}

void loop()
{
    mhp.poll();

    /* debounce always, so the state is settled the moment the link comes up */
    readButton();

    if (mhp.ready()) {
        /* PRESS on the way down, RELEASE on the way up, nothing while held.
           the first call after connecting only records the baseline */
        mhp.button(cmdAcknowledge, buttonState);
    }

    /* outputs go dark when the link is not trustworthy: a lamp stuck on from
       before the cable was pulled is worse than a dark one */
    bool const live = mhp.ready() && (mhp.silenceMs() < 2000);

    digitalWrite(PIN_LAMP_LINK, live ? HIGH : LOW);
    digitalWrite(PIN_LAMP_ALERTER, (live && mhp.getBool(stAlerter)) ? HIGH : LOW);
    digitalWrite(PIN_LAMP_SHP, (live && mhp.getBool(stShp)) ? HIGH : LOW);
    digitalWrite(PIN_BUZZER, (live && mhp.getBool(stAlerterSound)) ? HIGH : LOW);
}
