/*
    MHPv2 - indicator panel

    Receives only. Drives a PWM speedometer, a PWM brake pressure gauge and a
    row of lamps, and falls back to a safe state when the simulator goes quiet.

    Note how state.hv_voltage is treated: on a diesel locomotive the simulator
    reports it as NOT_APPLICABLE rather than as a meaningful 0 V, so the gauge
    is parked instead of showing zero.

    eu07.ini:
        uart2 COM5 500000
*/

#include <MHPv2.h>

#define MHP_PORT Serial1

const uint8_t PIN_SPEEDOMETER = 5;   /* PWM */
const uint8_t PIN_PIPE_GAUGE = 6;    /* PWM */
const uint8_t PIN_HV_GAUGE = 9;      /* PWM */
const uint8_t PIN_LAMP_SHP = 22;
const uint8_t PIN_LAMP_ALERTER = 23;
const uint8_t PIN_LAMP_SLIP = 24;
const uint8_t PIN_LAMP_LINK = 25;

MHPClient mhp(MHP_PORT);

uint8_t symVelocity;
uint8_t symPipe;
uint8_t symHvVoltage;
uint8_t symShp;
uint8_t symAlerter;
uint8_t symWheelslip;

void onReady()
{
    /* the initial snapshot has already arrived at this point */
    digitalWrite(PIN_LAMP_LINK, HIGH);
}

void onDisconnect()
{
    digitalWrite(PIN_LAMP_LINK, LOW);
}

void setup()
{
    pinMode(PIN_SPEEDOMETER, OUTPUT);
    pinMode(PIN_PIPE_GAUGE, OUTPUT);
    pinMode(PIN_HV_GAUGE, OUTPUT);
    pinMode(PIN_LAMP_SHP, OUTPUT);
    pinMode(PIN_LAMP_ALERTER, OUTPUT);
    pinMode(PIN_LAMP_SLIP, OUTPUT);
    pinMode(PIN_LAMP_LINK, OUTPUT);

    MHP_PORT.begin(500000);

    /* smooth readings: periodic refresh plus an immediate update on change */
    symVelocity = mhp.subscribeState("state.velocity", MHP_PERIODIC_OR_CHANGE, 50, 0.2f);
    symPipe = mhp.subscribeState("state.pipe_pressure", MHP_PERIODIC_OR_CHANGE, 100, 0.01f);
    symHvVoltage = mhp.subscribeState("state.hv_voltage", MHP_PERIODIC_OR_CHANGE, 200, 20.0f);
    /* lamps only need to hear about changes */
    symShp = mhp.subscribeState("state.shp", MHP_ON_CHANGE);
    symAlerter = mhp.subscribeState("state.alerter", MHP_ON_CHANGE);
    symWheelslip = mhp.subscribeState("state.wheelslip", MHP_ON_CHANGE);

    mhp.setCapabilities(MHP_CAP_RECEIVE_STATE | MHP_CAP_DIAGNOSTICS);
    mhp.onReady(onReady);
    mhp.onDisconnect(onDisconnect);

    mhp.begin("Indicator Panel", "cab.indicators");
}

void loop()
{
    mhp.poll();

    /* output watchdog: two seconds of silence park everything */
    bool const live = mhp.ready() && (mhp.silenceMs() < 2000);

    if (!live) {
        analogWrite(PIN_SPEEDOMETER, 0);
        analogWrite(PIN_PIPE_GAUGE, 0);
        analogWrite(PIN_HV_GAUGE, 0);
        digitalWrite(PIN_LAMP_SHP, LOW);
        digitalWrite(PIN_LAMP_ALERTER, LOW);
        digitalWrite(PIN_LAMP_SLIP, LOW);
        return;
    }

    analogWrite(PIN_SPEEDOMETER, (int)mhpScale((long)mhp.getFloat(symVelocity), 0, 160, 0.0f, 255.0f));
    analogWrite(PIN_PIPE_GAUGE, (int)mhpScale((long)(mhp.getFloat(symPipe) * 100.0f), 0, 1000, 0.0f, 255.0f));

    /* a symbol which does not apply to this vehicle parks its gauge */
    if (mhp.isValid(symHvVoltage)) {
        analogWrite(PIN_HV_GAUGE, (int)mhpScale((long)mhp.getFloat(symHvVoltage), 0, 4000, 0.0f, 255.0f));
    } else {
        analogWrite(PIN_HV_GAUGE, 0);
    }

    digitalWrite(PIN_LAMP_SHP, mhp.getBool(symShp) ? HIGH : LOW);
    digitalWrite(PIN_LAMP_ALERTER, mhp.getBool(symAlerter) ? HIGH : LOW);
    digitalWrite(PIN_LAMP_SLIP, mhp.getBool(symWheelslip) ? HIGH : LOW);
}
