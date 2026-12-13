/**
 * @file main.cpp
 * @brief 2-Axis Pan-Tilt Laser Targeting Gimbal Controller for TEKNOFEST UGV
 *
 * Receives relative pixel/step error packets (<dx,dy,fire>) from an NVIDIA
 * Jetson Orin over UART (115200 baud) and drives two NEMA 17 stepper motors
 * via TMC2209 drivers (1/64 microstepping, STEP/DIR mode).
 *
 * Key Design Decisions:
 * - Hardware Holding Torque Lock: MOTORS_EN_PIN is held permanently LOW to
 *   prevent gimbal drift on 45% incline ramps.
 * - Non-Blocking FSM: Separates active visual tracking from the firing
 *   sequence (250 ms vibration settling + 1100 ms continuous laser hold).
 */

#include <Arduino.h>
#include <AccelStepper.h>

// =========================================================================
// Pin Definitions
// =========================================================================
constexpr uint8_t PAN_STEP_PIN  = 12;
constexpr uint8_t PAN_DIR_PIN   = 14;
constexpr uint8_t TILT_STEP_PIN = 27;
constexpr uint8_t TILT_DIR_PIN  = 26;

constexpr uint8_t MOTORS_EN_PIN = 25;  // Shared active-LOW enable for both TMC2209s
constexpr uint8_t LASER_PIN     = 33;  // Relay control pin for laser module

// =========================================================================
// Motion & Timing Parameters
// =========================================================================
constexpr float MAX_SPEED_STEPS_PER_SEC    = 2000.0f;
constexpr float ACCELERATION_STEPS_PER_SEC = 1000.0f;

constexpr uint32_t SETTLE_DELAY_MS  = 250;   // Vibration damping window before firing
constexpr uint32_t FIRE_DURATION_MS = 1100;  // Exceeds 1.0 s competition hold rule

constexpr uint32_t UART_BAUD_RATE = 115200;
constexpr size_t   MAX_BUFFER_SIZE = 32;

// =========================================================================
// State Machine & Global Objects
// =========================================================================
enum class SystemState {
    TRACKING_STATE,
    FIRE_STATE
};

SystemState currentState = SystemState::TRACKING_STATE;

AccelStepper panStepper(AccelStepper::DRIVER, PAN_STEP_PIN, PAN_DIR_PIN);
AccelStepper tiltStepper(AccelStepper::DRIVER, TILT_STEP_PIN, TILT_DIR_PIN);

uint32_t fireSequenceStartTime = 0;

char serialBuffer[MAX_BUFFER_SIZE];
bool newData = false;

// =========================================================================
// Helper Functions
// =========================================================================

/**
 * @brief Asynchronously reads '<dx,dy,fire>' framed packets from Jetson Orin.
 */
void receiveJetsonData() {
    static bool recvInProgress = false;
    static size_t ndx = 0;
    constexpr char START_MARKER = '<';
    constexpr char END_MARKER   = '>';

    while (Serial.available() > 0 && !newData) {
        char rc = Serial.read();

        if (recvInProgress) {
            if (rc != END_MARKER) {
                serialBuffer[ndx++] = rc;
                if (ndx >= MAX_BUFFER_SIZE) {
                    ndx = MAX_BUFFER_SIZE - 1;
                }
            } else {
                serialBuffer[ndx] = '\0';
                recvInProgress = false;
                ndx = 0;
                newData = true;
            }
        } else if (rc == START_MARKER) {
            recvInProgress = true;
        }
    }
}

/**
 * @brief Parses the buffered packet and updates stepper targets or FSM state.
 *        Commands are ignored while FIRE_STATE is active to guarantee zero motion.
 */
void processCommand() {
    if (!newData) {
        return;
    }

    int panError  = 0;  // dx -> Pan axis
    int tiltError = 0;  // dy -> Tilt axis
    int fireCmd   = 0;

    if (sscanf(serialBuffer, "%d,%d,%d", &panError, &tiltError, &fireCmd) == 3) {
        if (fireCmd == 1 && currentState == SystemState::TRACKING_STATE) {
            currentState = SystemState::FIRE_STATE;
            fireSequenceStartTime = millis();
            Serial.println("[FSM] Fire command received -> FIRE_STATE");
        } else if (currentState == SystemState::TRACKING_STATE) {
            long newPanTarget  = panStepper.currentPosition() + panError;
            long newTiltTarget = tiltStepper.currentPosition() + tiltError;

            panStepper.moveTo(newPanTarget);
            tiltStepper.moveTo(newTiltTarget);
        }
    }

    newData = false;
}

/**
 * @brief Executes the non-blocking finite state machine.
 */
void runStateMachine() {
    switch (currentState) {
        case SystemState::TRACKING_STATE:
            panStepper.run();
            tiltStepper.run();
            break;

        case SystemState::FIRE_STATE: {
            uint32_t elapsedTime = millis() - fireSequenceStartTime;

            // Phase 1 (0 - 250 ms): Motors locked (run() not called), damp vibrations
            if (elapsedTime < SETTLE_DELAY_MS) {
                // Holding torque active via MOTORS_EN_PIN = LOW
            }
            // Phase 2 (250 - 1350 ms): Activate laser for >= 1.0 s continuous hold
            else if (elapsedTime < (SETTLE_DELAY_MS + FIRE_DURATION_MS)) {
                digitalWrite(LASER_PIN, HIGH);
            }
            // Phase 3 (> 1350 ms): Deactivate laser and return to tracking
            else {
                digitalWrite(LASER_PIN, LOW);
                currentState = SystemState::TRACKING_STATE;
                Serial.println("[FSM] Fire sequence complete -> TRACKING_STATE");
            }
            break;
        }
    }
}

// =========================================================================
// Arduino Entry Points
// =========================================================================
void setup() {
    Serial.begin(UART_BAUD_RATE);

    pinMode(MOTORS_EN_PIN, OUTPUT);
    pinMode(LASER_PIN, OUTPUT);

    // Ensure laser starts OFF
    digitalWrite(LASER_PIN, LOW);

    // CRITICAL: Keep MOTORS_EN_PIN permanently LOW for continuous holding torque
    // on 45% incline ramps. AccelStepper::setEnablePin() is intentionally omitted
    // so the library never disables motor coils upon reaching a target.
    digitalWrite(MOTORS_EN_PIN, LOW);

    panStepper.setMaxSpeed(MAX_SPEED_STEPS_PER_SEC);
    panStepper.setAcceleration(ACCELERATION_STEPS_PER_SEC);

    tiltStepper.setMaxSpeed(MAX_SPEED_STEPS_PER_SEC);
    tiltStepper.setAcceleration(ACCELERATION_STEPS_PER_SEC);

    Serial.println("[INIT] Gimbal controller ready. Active state: TRACKING_STATE");
}

void loop() {
    receiveJetsonData();
    processCommand();
    runStateMachine();
}