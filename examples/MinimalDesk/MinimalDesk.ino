/*
    MHPv2 - minimal driving desk

    A potentiometer on the train brake, one horn button and one indicator lamp.
    Everything a controller really needs: register symbols, poll, react.

    Wiring (Arduino Mega / Leonardo / ESP32 - anything with a spare UART):
        Serial1 -> USB serial adapter -> the PC running MaSzyna
        A0      -> train brake potentiometer
        D2      -> horn button to ground
        D13     -> line breaker lamp

    eu07.ini:
        uart2 COM4 115200
*/

#include <MHPv2.h>

#define MHP_PORT Serial1

const uint8_t PIN_BRAKE = A0;
const uint8_t PIN_HORN = 2;
const uint8_t PIN_LAMP = 13;

MHPClient mhp(MHP_PORT);

uint8_t symLineBreaker;
uint8_t symTrainBrake;
uint8_t symHorn;

void setup()
{
    pinMode(PIN_HORN, INPUT_PULLUP);
    pinMode(PIN_LAMP, OUTPUT);

    MHP_PORT.begin(115200);

    /* what we want to receive */
    symLineBreaker = mhp.subscribeState("state.line_breaker", MHP_ON_CHANGE);
    /* what we want to drive */
    symTrainBrake = mhp.addCommand("command.trainbrakeset");
    symHorn = mhp.addCommand("command.horn");

    mhp.begin("Minimal Desk", "cab.main");
}

void loop()
{
    /* pumps the link; never blocks */
    mhp.poll();

    if (mhp.ready()) {
        /* analogue control: sent only when the lever really moves */
        float const brake = mhpScale(analogRead(PIN_BRAKE), 0, 1023, 0.0f, 1.0f);
        mhp.control(symTrainBrake, brake);

        /* button: press and release, with the position at connect time as baseline */
        mhp.button(symHorn, digitalRead(PIN_HORN) == LOW);
    }

    /* lamp follows the simulator, and goes dark when the value cannot be trusted */
    digitalWrite(PIN_LAMP, (mhp.isValid(symLineBreaker) && mhp.getBool(symLineBreaker)) ? HIGH : LOW);
}
