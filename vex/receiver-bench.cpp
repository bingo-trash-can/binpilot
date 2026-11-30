// BINPILOT BENCH RECEIVER — NOT A VALIDATED CATCHING DRIVETRAIN
// Assumed order: front-left=20, front-right=11, rear-left=1, rear-right=10.
// Available motors may run without all four. Missing-motor chassis feedback is null.
// Pi must enable its existing missing-feedback compatibility option.
// Limits: 0.15 m/s and 15 deg/s. Bumper stays latched until the program restarts.
// Based on the team-provided VEXcode source; compile/upload with VEXcode.
// Motor reversal, wheel assignment and the smaller motor still need bench verification.


#pragma region VEXcode Generated Robot Configuration
// Make sure all required headers are included.
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#include "vex.h"

using namespace vex;

// Brain should be defined by default
brain Brain;

// START V5 MACROS
#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)
// END V5 MACROS

// Robot configuration code.

// generating and setting random seed
void initializeRandomSeed(){
  int systemTime = Brain.Timer.systemHighResolution();
  double batteryCurrent = Brain.Battery.current();
  double batteryVoltage = Brain.Battery.voltage(voltageUnits::mV);

  // Combine these values into a single integer
  int seed = int(batteryVoltage + batteryCurrent * 100) + systemTime;

  // Set the seed
  srand(seed);
}

void vexcodeInit() {
  // Initializing random seed.
  initializeRandomSeed(); 
}

// Helper to make playing sounds from the V5 in VEXcode easier and
// keeps the code cleaner by making it clear what is happening.
void playVexcodeSound(const char *soundName) {
  printf("VEXPlaySound:%s\n", soundName);
  wait(5, msec);
}

#pragma endregion VEXcode Generated Robot Configuration

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace vex;
using namespace std;

// ==========================================
// 1. HARDWARE
// ==========================================

// Brain is already defined in VEXcode Generated Robot Configuration above.

motor FL(PORT20, ratio18_1);
motor FR(PORT11, ratio18_1);
motor RL(PORT1, ratio18_1);
motor RR(PORT10, ratio18_1);

bumper stopButton(Brain.ThreeWirePort.A);

// ==========================================
// 2. ROBOT DIMENSIONS
// ==========================================

const double PI = 3.14159265;
const double SQRT2 = 1.41421356;

const double WHEEL_DIAMETER = 0.08255;
const double WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER;

const double ROBOT_WIDTH = 0.35;
const double ROBOT_LENGTH = 0.35;

const double ROTATION_RADIUS =
    (ROBOT_WIDTH + ROBOT_LENGTH) / 2.0;

// Local safety limits. Adjust after testing.
const double MAX_SPEED = 0.15;       // m/s
const double MAX_OMEGA = 15.0;       // degrees/second
const double MAX_MOTOR_RPM = 200.0;

// ==========================================
// 3. MOTOR DIRECTION CALIBRATION
// ==========================================

// Change these to -1 if a motor spins
// in the wrong direction during testing.

const double FL_SIGN = 1.0;
const double FR_SIGN = 1.0;
const double RL_SIGN = 1.0;
const double RR_SIGN = 1.0;

// ==========================================
// 4. MOVEMENT TARGETS
// ==========================================

volatile double targetVX = 0.0;
volatile double targetVY = 0.0;
volatile double targetOmega = 0.0;

volatile double lastDriveTime = 0.0;

volatile bool emergencyStop = false;

// ==========================================
// 5. MOTOR CONTROL
// ==========================================

void setMotorSpeed(
    motor &M,
    double wheelSpeed,
    double sign
) {
    if (!M.installed()) return; // Bench mode drives available motors only.

    // Convert wheel speed into motor RPM.
    double targetRpm =
        wheelSpeed / WHEEL_CIRCUMFERENCE * 60.0;

    targetRpm *= sign;

    if (fabs(targetRpm) < 0.5) {
        M.stop(brake);
    }
    else {
        directionType direction =
            (targetRpm > 0) ? vex::forward : vex::reverse;

        M.spin(direction, fabs(targetRpm), velocityUnits::rpm);
    }
}

void stopAllMotors() {
    FL.stop(brake);
    FR.stop(brake);
    RL.stop(brake);
    RR.stop(brake);

    targetVX = 0;
    targetVY = 0;
    targetOmega = 0;
}

// ==========================================
// 6. CONVERT CHASSIS SPEED TO WHEEL SPEEDS
// ==========================================

void updateMotors() {

    double vx = targetVX;
    double vy = targetVY;

    double omega = targetOmega * PI / 180.0;

    // Limit requested planar speed.
    double planarSpeed = sqrt(vx * vx + vy * vy);

    if (planarSpeed > MAX_SPEED) {
        double scale = MAX_SPEED / planarSpeed;

        vx *= scale;
        vy *= scale;
    }

    // Limit turning speed.
    if (fabs(omega) > MAX_OMEGA * PI / 180.0) {
        omega =
            (omega > 0 ? 1 : -1) *
            MAX_OMEGA * PI / 180.0;
    }

    // X-drive wheel calculations.
    double wheelFL =
        SQRT2 * (vy + vx - ROTATION_RADIUS * omega);

    double wheelFR =
        SQRT2 * (vy - vx + ROTATION_RADIUS * omega);

    double wheelRL =
        SQRT2 * (vy - vx - ROTATION_RADIUS * omega);

    double wheelRR =
        SQRT2 * (vy + vx + ROTATION_RADIUS * omega);

    // Limit motor RPM while preserving movement ratios.
    double maxWheelSpeed =
        MAX_MOTOR_RPM * WHEEL_CIRCUMFERENCE / 60.0;

    double largest = fabs(wheelFL);

    if (fabs(wheelFR) > largest) largest = fabs(wheelFR);
    if (fabs(wheelRL) > largest) largest = fabs(wheelRL);
    if (fabs(wheelRR) > largest) largest = fabs(wheelRR);

    if (largest > maxWheelSpeed) {
        double scale = maxWheelSpeed / largest;

        wheelFL *= scale;
        wheelFR *= scale;
        wheelRL *= scale;
        wheelRR *= scale;
    }

    setMotorSpeed(FL, wheelFL, FL_SIGN);
    setMotorSpeed(FR, wheelFR, FR_SIGN);
    setMotorSpeed(RL, wheelRL, RL_SIGN);
    setMotorSpeed(RR, wheelRR, RR_SIGN);
}

// ==========================================
// 7. MEASURE ACTUAL ROBOT MOVEMENT
// ==========================================

double motorWheelSpeed(motor &M, double sign) {

    double measuredRpm = M.velocity(velocityUnits::rpm) * sign;

    return measuredRpm * WHEEL_CIRCUMFERENCE / 60.0;
}

void getFeedback(
    double &vx,
    double &vy,
    double &omega
) {
    double fl = motorWheelSpeed(FL, FL_SIGN);
    double fr = motorWheelSpeed(FR, FR_SIGN);
    double rl = motorWheelSpeed(RL, RL_SIGN);
    double rr = motorWheelSpeed(RR, RR_SIGN);

    // Convert wheel measurements into chassis velocity.
    vx = (fl - fr - rl + rr) / (4.0 * SQRT2);

    vy = (fl + fr + rl + rr) / (4.0 * SQRT2);

    // Estimate turning speed (omega in degrees/sec) from wheel encoders
    // instead of an IMU (left-positive).
    double omegaRad =
        (-fl + fr - rl + rr) / (4.0 * SQRT2 * ROTATION_RADIUS);
    omega = omegaRad * 180.0 / PI;
}

// ==========================================
// 8. SIMPLE JSON MESSAGE PARSER
// ==========================================

// This parser reads JSON objects, checks duplicate
// member names, and skips unknown metadata fields.

class JSONParser {

private:
    string input;
    size_t pos;

    void spaces() {
        while (pos < input.size() &&
               (input[pos] == ' ' ||
                input[pos] == '\t' ||
                input[pos] == '\r')) {
            pos++;
        }
    }

    bool parseString(string &out) {

        spaces();

        if (pos >= input.size() || input[pos] != '"')
            return false;

        pos++;

        out = "";

        while (pos < input.size()) {

            char c = input[pos++];

            if (c == '"')
                return true;

            if (c == '\\') {
                if (pos >= input.size()) return false;

                char e = input[pos++];

                if (e == '"' || e == '\\' || e == '/')
                    out += e;
                else if (e == 'n')
                    out += '\n';
                else if (e == 't')
                    out += '\t';
                else if (e == 'r')
                    out += '\r';
                else if (e == 'b')
                    out += '\b';
                else if (e == 'f')
                    out += '\f';
                else
                    return false;
            }
            else {
                if ((unsigned char)c < 32) return false;
                out += c;
            }
        }

        return false;
    }

    bool skipValue() {

        spaces();

        if (pos >= input.size()) return false;

        if (input[pos] == '"') {
            string temp;
            return parseString(temp);
        }

        if (input[pos] == '{' || input[pos] == '[') {

            char open = input[pos++];
            char close = (open == '{') ? '}' : ']';

            spaces();

            if (pos < input.size() && input[pos] == close) {
                pos++;
                return true;
            }

            while (pos < input.size()) {

                if (open == '{') {
                    string key;
                    if (!parseString(key)) return false;

                    spaces();
                    if (pos >= input.size() || input[pos++] != ':')
                        return false;
                }

                if (!skipValue()) return false;

                spaces();

                if (pos >= input.size()) return false;

                if (input[pos] == close) {
                    pos++;
                    return true;
                }

                if (input[pos++] != ',') return false;
            }

            return false;
        }

        size_t start = pos;

        while (pos < input.size() &&
               input[pos] != ',' &&
               input[pos] != '}' &&
               input[pos] != ']' &&
               input[pos] != ' ' &&
               input[pos] != '\r' &&
               input[pos] != '\t') {
            pos++;
        }

        if (start == pos) return false;

        string token = input.substr(start, pos - start);

        if (token == "true" || token == "false" || token == "null")
            return true;

        char *end;
        strtod(token.c_str(), &end);

        return end == token.c_str() + token.size();
    }

public:

    vector<pair<string, string>> fields;

    JSONParser(string text) {
        input = text;
        pos = 0;
    }

    bool parse() {

        spaces();

        if (pos >= input.size() || input[pos++] != '{')
            return false;

        spaces();

        if (pos < input.size() && input[pos] == '}') {
            pos++;
            return pos == input.size();
        }

        while (pos < input.size()) {

            string key;
            if (!parseString(key)) return false;

            // Reject duplicate member names.
            for (auto &field : fields) {
                if (field.first == key) return false;
            }

            spaces();

            if (pos >= input.size() || input[pos++] != ':')
                return false;

            spaces();

            string value;

            if (pos < input.size() && input[pos] == '"') {
                if (!parseString(value)) return false;
            }
            else {
                size_t start = pos;

                if (!skipValue()) return false;

                value = input.substr(start, pos - start);
            }

            fields.push_back(make_pair(key, value));

            spaces();

            if (pos >= input.size()) return false;

            if (input[pos] == '}') {
                pos++;
                spaces();
                return pos == input.size();
            }

            if (input[pos++] != ',') return false;

            spaces();
        }

        return false;
    }

    bool get(string key, string &value) {

        for (auto &field : fields) {
            if (field.first == key) {
                value = field.second;
                return true;
            }
        }

        return false;
    }
};

// ==========================================
// 9. JSON VALUE VALIDATION
// ==========================================

bool getNumber(
    JSONParser &parser,
    string key,
    double &value
) {
    string text;

    if (!parser.get(key, text))
        return false;

    if (text.empty())
        return false;

    char *end;
    value = strtod(text.c_str(), &end);

    return end == text.c_str() + text.size()
           && isfinite(value);
}

// ==========================================
// 10. SEND REPLY TO BINPILOT
// ==========================================

void sendSuccess() {
    bool fl = FL.installed(), fr = FR.installed();
    bool rl = RL.installed(), rr = RR.installed();
    bool complete = fl && fr && rl && rr;
    double vx = 0, vy = 0, omega = 0;
    if (complete) getFeedback(vx, vy, omega);
    printf("{\"version\":1,\"ok\":true,\"body_velocity\":");
    if (complete) printf("[%.5f,%.5f]", vx, vy);
    else printf("null");
    printf(",\"omega\":");
    if (complete) printf("%.3f", omega);
    else printf("null");
    printf(",\"bench_mode\":true,\"feedback_valid\":%s,"
           "\"motor_ports\":[20,11,1,10],\"motors_installed\":[%s,%s,%s,%s]}\n",
           complete ? "true" : "false",
           fl ? "true" : "false", fr ? "true" : "false",
           rl ? "true" : "false", rr ? "true" : "false");
    fflush(stdout);
}


void sendError(
    const char *code,
    const char *message
) {
    printf(
        "{\"version\":1,\"ok\":false,"
        "\"error_code\":\"%s\","
        "\"error\":\"%s\"}\n",
        code, message
    );

    fflush(stdout);
}

// ==========================================
// 11. PROCESS REQUESTS FROM BINPILOT
// ==========================================

void processMessage(string line) {

    JSONParser parser(line);

    if (!parser.parse()) {
        sendError("INVALID_REQUEST", "Invalid JSON");
        return;
    }

    string version;
    string type;

    // Version must be the integer token 1.
    if (!parser.get("version", version) ||
        version != "1") {

        sendError(
            "VERSION_MISMATCH",
            "Expected integer version 1"
        );

        return;
    }

    if (!parser.get("type", type)) {
        sendError("INVALID_REQUEST", "Missing type");
        return;
    }

    // STATE REQUEST
    if (type == "state") {
        sendSuccess();
        return;
    }

    // STOP REQUEST
    if (type == "stop") {

        stopAllMotors();
        sendSuccess();

        return;
    }

    // DRIVE REQUEST
    if (type == "drive") {

        string frame;
        double vx, vy, omega = 0.0;

        if (!parser.get("frame", frame) || frame != "body") {
            sendError("INVALID_REQUEST", "Invalid frame");
            return;
        }

        if (!getNumber(parser, "vx", vx) ||
            vx < -100 || vx > 100) {

            sendError("INVALID_REQUEST", "Invalid vx");
            return;
        }

        if (!getNumber(parser, "vy", vy) ||
            vy < -100 || vy > 100) {

            sendError("INVALID_REQUEST", "Invalid vy");
            return;
        }

        // Omega is optional and defaults to zero.
        string omegaText;

        if (parser.get("omega", omegaText)) {

            if (!getNumber(parser, "omega", omega) ||
                omega < -1440 || omega > 1440) {

                sendError("INVALID_REQUEST", "Invalid omega");
                return;
            }
        }

        // Do not accept movement if the bumper is pressed.
        if (emergencyStop || stopButton.pressing()) {
            stopAllMotors();
            sendError("COMMAND_REJECTED", "Bumper pressed");
            return;
        }

        // BENCH MODE: require at least one motor, not all four.
        if (!FL.installed() && !FR.installed() &&
            !RL.installed() && !RR.installed()) {
            sendError("COMMAND_REJECTED", "No motors detected on ports 20,11,1,10");
            return;
        }

        // Atomically replace movement targets.
        targetVX = vx;
        targetVY = vy;
        targetOmega = omega;

        lastDriveTime = Brain.timer(msec);

        // Apply motor commands immediately.
        updateMotors();

        sendSuccess();

        return;
    }

    sendError("INVALID_REQUEST", "Unknown request type");
}

// ==========================================
// 12. USB SERIAL INPUT TASK
// ==========================================

// Reads complete JSON Lines from the VEX USB User port.
// The task is separate so the safety watchdog can run
// even while serial input is waiting.

int serialReader() {

    string line;
    bool oversized = false;

    while (true) {

        int c = getchar();

        if (c == '\n') {

            if (!oversized && line.size() > 0) {

                if (line.size() > 0 &&
                    line[line.size() - 1] == '\r') {
                    line.pop_back();
                }

                processMessage(line);
            }

            line.clear();
            oversized = false;
        }
        else if (c == EOF) {
            clearerr(stdin);
            wait(5, msec); // Avoid a busy loop if the USB input is temporarily empty.
        }
        else {

            if (line.size() < 4095 && !oversized) {
                line += (char)c;
            }
            else {
                // Discard the entire oversized line.
                line.clear();
                oversized = true;
            }
        }
    }

    return 0;
}

// ==========================================
// 13. MAIN PROGRAM AND SAFETY WATCHDOG
// ==========================================

int main() {

    vexcodeInit();

    stopAllMotors();

    // Start the independent USB reader immediately (no IMU calibration wait).
    task serialTask(serialReader);

    while (true) {

        // Physical emergency stop.
        if (stopButton.pressing()) {

            emergencyStop = true;
            stopAllMotors();
        }

        // Communication-loss watchdog.
        double now = Brain.timer(msec);

        if ((targetVX != 0 ||
             targetVY != 0 ||
             targetOmega != 0) &&
            (now - lastDriveTime >= 500)) {

            stopAllMotors();
        }

        // Continuously update wheel speeds.
        if (!emergencyStop && !stopButton.pressing()) {
            updateMotors();
        }

        wait(10, msec);
    }

    return 0;
}

