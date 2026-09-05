/*
    MHPv2 - complete driving desk

    Master controller on a potentiometer, train and independent brake, a three
    position reverser, horn, line breaker buttons and a few lamps. Also reports
    supply voltage back to the simulator, where it shows up in the debug panel.

    The master controller uses command.mastercontrollersetpercent, the protocol
    level alias which takes a 0...1 fraction of the controller range of whatever
    vehicle is being driven. A desk with a notched controller would use
    command.mastercontrollerset and send the position directly instead.

    eu07.ini:
        uart2 COM4 1000000
*/

#include <MHPv2.h>

#define MHP_PORT Serial1

const uint8_t PIN_MASTER = A0;
const uint8_t PIN_TRAIN_BRAKE = A1;
const uint8_t PIN_INDEPENDENT_BRAKE = A2;
const uint8_t PIN_SUPPLY = A3;

const uint8_t PIN_REVERSER_FORWARD = 2;
const uint8_t PIN_REVERSER_BACKWARD = 3;
const uint8_t PIN_HORN = 4;
const uint8_t PIN_LINE_BREAKER = 5;
const uint8_t PIN_DOORS_LEFT = 6;

const uint8_t PIN_LAMP_LINE_BREAKER = 22;
const uint8_t PIN_LAMP_RESISTORS = 23;
const uint8_t PIN_LAMP_SLIP = 24;

MHPClient mhp(MHP_PORT);

/* inputs */
uint8_t cmdMaster, cmdTrainBrake, cmdIndependentBrake;
uint8_t cmdForward, cmdNeutral, cmdBackward;
uint8_t cmdHorn, cmdLineBreakerClose, cmdLineBreakerOpen, cmdDoorLeft;
/* outputs */
uint8_t stLineBreaker, stResistors, stWheelslip, stVelocity;

int reverserPosition = 0;   /* -1, 0, +1 */
uint32_t lastDiagnostics = 0;

void onError(uint16_t message, uint16_t error)
{
    /* handy while bringing a desk up; the simulator debug panel shows the same */
    (void)message;
    (void)error;
}

void setup()
{
    pinMode(PIN_REVERSER_FORWARD, INPUT_PULLUP);
    pinMode(PIN_REVERSER_BACKWARD, INPUT_PULLUP);
    pinMode(PIN_HORN, INPUT_PULLUP);
    pinMode(PIN_LINE_BREAKER, INPUT_PULLUP);
    pinMode(PIN_DOORS_LEFT, INPUT_PULLUP);
    pinMode(PIN_LAMP_LINE_BREAKER, OUTPUT);
    pinMode(PIN_LAMP_RESISTORS, OUTPUT);
    pinMode(PIN_LAMP_SLIP, OUTPUT);

    MHP_PORT.begin(1000000);

    cmdMaster = mhp.addCommand("command.mastercontrollersetpercent");
    cmdTrainBrake = mhp.addCommand("command.trainbrakeset");
    cmdIndependentBrake = mhp.addCommand("command.independentbrakeset");
    cmdForward = mhp.addCommand("command.reverserforward");
    cmdNeutral = mhp.addCommand("command.reverserneutral");
    cmdBackward = mhp.addCommand("command.reverserbackward");
    cmdHorn = mhp.addCommand("command.horn");
    cmdLineBreakerClose = mhp.addCommand("command.linebreakerclose");
    cmdLineBreakerOpen = mhp.addCommand("command.linebreakeropen");
    cmdDoorLeft = mhp.addCommand("command.doortoggleleft");

    stLineBreaker = mhp.subscribeState("state.line_breaker", MHP_ON_CHANGE);
    stResistors = mhp.subscribeState("state.motor_resistors", MHP_ON_CHANGE);
    stWheelslip = mhp.subscribeState("state.wheelslip", MHP_ON_CHANGE);
    stVelocity = mhp.subscribeState("state.velocity", MHP_PERIODIC_OR_CHANGE, 50, 0.2f);

    mhp.setDeviceId("left-desk");
    mhp.setFirmwareVersion("1.0.0");
    mhp.onError(onError);

    mhp.begin("EU07 Main Desk", "cab.main");
}

void pollReverser()
{
    int position = 0;
    if (digitalRead(PIN_REVERSER_FORWARD) == LOW) {
        position = 1;
    } else if (digitalRead(PIN_REVERSER_BACKWARD) == LOW) {
        position = -1;
    }
    if (position == reverserPosition) {
        return;
    }
    /* one command per position, sent once on the transition */
    uint8_t const command = (position > 0 ? cmdForward : (position < 0 ? cmdBackward : cmdNeutral));
    if (mhp.sendCommand(command, MHP_PRESS)) {
        reverserPosition = position;
    }
}

void loop()
{
    mhp.poll();

    if (mhp.ready()) {
        mhp.control(cmdMaster, mhpScale(analogRead(PIN_MASTER), 20, 1000, 0.0f, 1.0f), 0.005f, 20);
        mhp.control(cmdTrainBrake, mhpScale(analogRead(PIN_TRAIN_BRAKE), 20, 1000, 0.0f, 1.0f), 0.005f, 20);
        mhp.control(cmdIndependentBrake, mhpScale(analogRead(PIN_INDEPENDENT_BRAKE), 20, 1000, 0.0f, 1.0f), 0.005f, 20);

        pollReverser();

        mhp.button(cmdHorn, digitalRead(PIN_HORN) == LOW);
        /* a two position switch driving two different commands */
        mhp.button(cmdLineBreakerClose, cmdLineBreakerOpen, digitalRead(PIN_LINE_BREAKER) == LOW);
        mhp.button(cmdDoorLeft, digitalRead(PIN_DOORS_LEFT) == LOW);

        uint32_t const now = millis();
        if ((now - lastDiagnostics) > 5000) {
            lastDiagnostics = now;
            float const supply = mhpScale(analogRead(PIN_SUPPLY), 0, 1023, 0.0f, 5.0f) * 3.0f;
            mhp.sendDiagnostics(supply, 0.0f, 0, 0, 0, "desk-1.0.0");
        }
    }

    bool const live = mhp.ready() && (mhp.silenceMs() < 2000);
    digitalWrite(PIN_LAMP_LINE_BREAKER, (live && mhp.getBool(stLineBreaker)) ? HIGH : LOW);
    digitalWrite(PIN_LAMP_RESISTORS, (live && mhp.getBool(stResistors)) ? HIGH : LOW);
    digitalWrite(PIN_LAMP_SLIP, (live && mhp.getBool(stWheelslip)) ? HIGH : LOW);
}
