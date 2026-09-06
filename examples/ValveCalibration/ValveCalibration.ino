/*
    MHPv2 - diagnostic routines: brake valve calibration and a lamp test

    Shows the whole diagnostic mechanism from the device side.

    The controller tells the simulator which routines it offers. They appear in
    the simulator debug panel, in the drop down next to this controller, and the
    operator starts one with a button. While a routine runs the controller can
    ask the simulator to put a message box on the screen and gets back the button
    the user pressed - which is exactly what a calibration needs: "move the lever
    to the first end position", read the sensor, "now the other one", read again,
    store both in EEPROM.

    Nothing here blocks. A routine is a small state machine ticked from loop(),
    so heartbeats keep flowing and the link stays alive while the user takes his
    time. That is also why the calibration reads the ADC in the loop rather than
    inside the callback.

    Wiring:
        Serial1 -> USB serial adapter -> the PC running MaSzyna
        A1      -> train brake valve potentiometer
        D3, D4  -> two lamps, used by the lamp test

    eu07.ini:
        uart2 COM4 115200

    Note: on ESP32 and RP2040 the EEPROM library needs EEPROM.begin(size) in
    setup() and EEPROM.commit() after writing.
*/

#include <MHPv2.h>
#include <EEPROM.h>

#define MHP_PORT Serial1

const uint8_t PIN_TRAIN_BRAKE = A1;
const uint8_t PIN_LAMP_A = 3;
const uint8_t PIN_LAMP_B = 4;

const int EEPROM_ADDRESS = 0;
const uint32_t CALIBRATION_MAGIC = 0x4D485032UL; /* "MHP2" */
/* the two end positions must be at least this far apart to be believable */
const int CALIBRATION_MIN_SPAN = 100;

struct calibration_t {
    uint32_t magic;
    int16_t released;
    int16_t emergency;
};

calibration_t calibration = { CALIBRATION_MAGIC, 0, 1023 };

MHPClient mhp(MHP_PORT);

uint8_t cmdTrainBrake;
uint8_t stLineBreaker;
uint8_t fnCalibrate;
uint8_t fnLampTest;

/* calibration state machine */
enum {
    CAL_IDLE = 0,
    CAL_ASK_RELEASED,
    CAL_WAIT_RELEASED,
    CAL_ASK_EMERGENCY,
    CAL_WAIT_EMERGENCY,
    CAL_STORE
};
uint8_t calibrationStep = CAL_IDLE;

/* lamp test state */
uint32_t lampTestStarted = 0;
bool lampTestRunning = false;

int readValve()
{
    /* a short average, so a noisy pot does not end up in the eeprom */
    long total = 0;
    for (uint8_t sample = 0; sample < 16; ++sample) {
        total += analogRead(PIN_TRAIN_BRAKE);
    }
    return (int)(total / 16);
}

void onDiagnosticRun(uint8_t function)
{
    /* the callback only arms the routine; the work happens in loop() */
    if (function == fnCalibrate) {
        calibrationStep = CAL_ASK_RELEASED;
        mhp.logInfo("kalibracja zaworu: start");
    }
    else if (function == fnLampTest) {
        lampTestRunning = true;
        lampTestStarted = millis();
    }
}

void onDiagnosticCancel(uint8_t function)
{
    /* the operator pressed Cancel, or the link died mid routine */
    if (function == fnCalibrate) {
        calibrationStep = CAL_IDLE;
    }
    else if (function == fnLampTest) {
        lampTestRunning = false;
        digitalWrite(PIN_LAMP_A, LOW);
        digitalWrite(PIN_LAMP_B, LOW);
    }
}

void updateCalibration()
{
    switch (calibrationStep) {

    case CAL_ASK_RELEASED:
        if (mhp.prompt("Ustaw zawor hamulca maszynisty w pozycji odciecie", "Gotowe", "Przerwij")) {
            calibrationStep = CAL_WAIT_RELEASED;
        }
        break;

    case CAL_WAIT_RELEASED:
        if (mhp.promptAnswered()) {
            if (mhp.promptResult() != 0) {
                calibrationStep = CAL_IDLE;
                mhp.diagnosticFinished(false, "przerwane przez uzytkownika");
                break;
            }
            calibration.released = (int16_t)readValve();
            mhp.log(MHP_LOG_INFO, "pozycja odciecia", calibration.released);
            mhp.diagnosticProgress(50, "zapisano pozycje odciecia");
            calibrationStep = CAL_ASK_EMERGENCY;
        }
        break;

    case CAL_ASK_EMERGENCY:
        if (mhp.prompt("Ustaw zawor w pozycji hamowanie nagle", "Gotowe", "Przerwij")) {
            calibrationStep = CAL_WAIT_EMERGENCY;
        }
        break;

    case CAL_WAIT_EMERGENCY:
        if (mhp.promptAnswered()) {
            if (mhp.promptResult() != 0) {
                calibrationStep = CAL_IDLE;
                mhp.diagnosticFinished(false, "przerwane przez uzytkownika");
                break;
            }
            calibration.emergency = (int16_t)readValve();
            mhp.log(MHP_LOG_INFO, "pozycja hamowania naglego", calibration.emergency);
            calibrationStep = CAL_STORE;
        }
        break;

    case CAL_STORE: {
        int const span = (int)calibration.emergency - (int)calibration.released;
        if ((span < CALIBRATION_MIN_SPAN) && (span > -CALIBRATION_MIN_SPAN)) {
            calibrationStep = CAL_IDLE;
            mhp.diagnosticFinished(false, "polozenia skrajne za blisko siebie");
            break;
        }
        calibration.magic = CALIBRATION_MAGIC;
        EEPROM.put(EEPROM_ADDRESS, calibration);
        calibrationStep = CAL_IDLE;
        mhp.diagnosticFinished(true, "kalibracja zapisana w eeprom");
        break;
    }

    default:
        break;
    }
}

void updateLampTest()
{
    if (!lampTestRunning) {
        return;
    }

    uint32_t const elapsed = millis() - lampTestStarted;
    if (elapsed >= 3000) {
        lampTestRunning = false;
        digitalWrite(PIN_LAMP_A, LOW);
        digitalWrite(PIN_LAMP_B, LOW);
        mhp.diagnosticFinished(true, "lampki przetestowane");
        return;
    }

    bool const phase = ((elapsed / 250) % 2) != 0;
    digitalWrite(PIN_LAMP_A, phase ? HIGH : LOW);
    digitalWrite(PIN_LAMP_B, phase ? LOW : HIGH);
    mhp.diagnosticProgress((uint8_t)(elapsed / 30), "miganie");
}

void setup()
{
    pinMode(PIN_LAMP_A, OUTPUT);
    pinMode(PIN_LAMP_B, OUTPUT);

    MHP_PORT.begin(115200);

    EEPROM.get(EEPROM_ADDRESS, calibration);
    if (calibration.magic != CALIBRATION_MAGIC) {
        /* never calibrated: fall back to the full ADC range */
        calibration.magic = CALIBRATION_MAGIC;
        calibration.released = 0;
        calibration.emergency = 1023;
    }

    cmdTrainBrake = mhp.addCommand("command.trainbrakeset");
    stLineBreaker = mhp.subscribeState("state.line_breaker", MHP_ON_CHANGE);

    /* the names below are what the operator sees in the simulator debug panel */
    fnCalibrate = mhp.addDiagnostic("kalibruj zawory analogowe");
    fnLampTest = mhp.addDiagnostic("test lampek");

    mhp.onDiagnosticRun(onDiagnosticRun);
    mhp.onDiagnosticCancel(onDiagnosticCancel);

    mhp.begin("EU07 Main Desk", "cab.main");
}

void loop()
{
    mhp.poll();

    updateCalibration();
    updateLampTest();

    /* the desk keeps working while a routine runs, except for the lever being
       calibrated, whose readings are meaningless until the user is done */
    if (mhp.ready() && (calibrationStep == CAL_IDLE)) {
        mhp.control(cmdTrainBrake, mhpScale(readValve(), calibration.released, calibration.emergency, 0.0f, 1.0f));
    }

    digitalWrite(PIN_LAMP_A, (!lampTestRunning && mhp.getBool(stLineBreaker)) ? HIGH : LOW);
}
