#include <Arduino.h>
#include <elapsedMillis.h>

// --- Constants ---
const int LED_PHASE_MS = 35;

// --- Motor Pins ---
const int dirY = 6;
const int pulY = 7;
const int dirX = 12;
const int pulX = 8;

// --- Laser Pins ---
const int ledPin = 13;
const int laserPin = 9;

// --- Motion / Fire State ---
float speed = 0;
int direction = 0; // 0=left, 1=right, 2=up, 3=down
float moveDuration = 0;
float fireDuration = 0;

bool executing = false;
bool ledPhase = false;
bool laserPhase = false;

elapsedMillis moveTimer;
elapsedMillis laserTimer;
elapsedMicros stepTimer;

// --- For Serial Packet ---
union {
    uint8_t b[4];
    float f;
} temp;

// --- Function Prototypes ---
void readSerialPacket();
void startMotors();
void handleMotor();
void handleLaser();

void setup() {
    Serial.begin(115200);

    pinMode(dirX, OUTPUT);
    pinMode(pulX, OUTPUT);
    pinMode(dirY, OUTPUT);
    pinMode(pulY, OUTPUT);

    pinMode(ledPin, OUTPUT);
    pinMode(laserPin, OUTPUT);

    digitalWrite(ledPin, LOW);
    digitalWrite(laserPin, LOW);
}

void loop() {
    if (!executing && Serial.available() >= 20) {
        readSerialPacket();

        executing = moveDuration > 0 || fireDuration > 0;

        if (fireDuration > 0) {
            digitalWrite(ledPin, HIGH);
            ledPhase = true;
            laserTimer = 0;
        }

        if (moveDuration > 0) {
            startMotors();
            moveTimer = 0;
            stepTimer = 0;
        }
    }

    if (executing) {
        handleMotor();
        handleLaser();

        if ((moveDuration == 0 || moveTimer > moveDuration) && (fireDuration == 0 || (!ledPhase && !laserPhase))) {
            digitalWrite(pulX, LOW);
            digitalWrite(pulY, LOW);
            executing = false;
        }
    }
}

void readSerialPacket() {
    uint8_t packet[20];
    Serial.readBytes(packet, 20);

    for (int i = 0; i < 4; ++i) { temp.b[i] = packet[i]; }
    if (temp.f != -1.0f) {
        return; // discard malformed packet
    }

    for (int i = 0; i < 4; ++i) { temp.b[i] = packet[4 * 1 + i]; }
    speed = temp.f;

    for (int i = 0; i < 4; ++i) { temp.b[i] = packet[4 * 2 + i]; }
    direction = int(temp.f + 0.5); // round to int

    for (int i = 0; i < 4; ++i) { temp.b[i] = packet[4 * 3 + i]; }
    moveDuration = temp.f;

    for (int i = 0; i < 4; ++i) { temp.b[i] = packet[4 * 4 + i]; }
    fireDuration = temp.f;
}

void startMotors() {
    // Set direction pins based on 0 = left, 1 = right, 2 = up, 3 = down
    switch (direction) {
        case 0 : // left
            digitalWrite(dirX, HIGH);
            break;
        case 1 : // right
            digitalWrite(dirX, LOW);
            break;
        case 2 : // up
            digitalWrite(dirY, HIGH);
            break;
        case 3 : // down
            digitalWrite(dirY, LOW);
            break;
    }
}

void handleMotor() {
    if (moveDuration == 0 || moveTimer > moveDuration || speed == 0) { return; }

    unsigned long stepDelay = (unsigned long) (1000000.0 / abs(speed));

    if (stepTimer > stepDelay) {
        // Alternate stepping X and Y
        if (direction == 0 || direction == 1) {
            digitalWrite(pulX, LOW);
            digitalWrite(pulX, HIGH);
        } else if (direction == 2 || direction == 3) {
            digitalWrite(pulY, LOW);
            digitalWrite(pulY, HIGH);
        }

        stepTimer = 0;
    }
}

void handleLaser() {
    if (fireDuration == 0) { return; }

    if (ledPhase && laserTimer > LED_PHASE_MS) {
        digitalWrite(ledPin, LOW);
        digitalWrite(laserPin, HIGH);
        ledPhase = false;
        laserPhase = true;
        laserTimer = 0;
    }

    if (!ledPhase && laserPhase && laserTimer > fireDuration) {
        digitalWrite(laserPin, LOW);
        laserPhase = false;
    }
}
