#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <LittleFS.h>

// ============================================================
// HARDWARE CONFIGURATION
// ============================================================
#define PCA9685_ADDR      0x40
#define I2C_SDA_PIN       8
#define I2C_SCL_PIN       9
#define PCA_OE_PIN        10
#define TOTAL_SERVOS      16   // Ch 0-11: Legs | Ch 12-15: Shoulders

#define SERVO_MIN_US      500
#define SERVO_MAX_US      2500
#define SERVO_FREQ        50
#define FRAME_MS          20

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA9685_ADDR);

const char* jointNames[TOTAL_SERVOS] = {
    "Left Hip Yaw (Ch 0)", "Left Hip Roll (Ch 1)", "Left Hip Pitch (Ch 2)",
    "Left Knee Pitch (Ch 3)", "Left Ankle Pitch (Ch 4)", "Left Ankle Roll (Ch 5)",
    "Right Hip Yaw (Ch 6)", "Right Hip Roll (Ch 7)", "Right Hip Pitch (Ch 8)",
    "Right Knee Pitch (Ch 9)", "Right Ankle Pitch (Ch 10)", "Right Ankle Roll (Ch 11)",
    "Left Shoulder Pitch (Ch 12)", "Left Shoulder Roll (Ch 13)",
    "Right Shoulder Pitch (Ch 14)", "Right Shoulder Roll (Ch 15)"
};

int standingAngles[TOTAL_SERVOS] = {
    15,  100, 165, 120, 60,  155,   // Left Leg  (m0 - m5)
    180, 75,  80,  130, 110, 75,    // Right Leg (m6 - m11)
    110, 0,   55,  0                // Shoulders (m12 - m15)
};

const float LIM_MIN[TOTAL_SERVOS] = {
    0, 0, 0, 112, 0, 0,
    0, 0, 0, 0,   0, 0,
    0, 0, 0, 0
};
const float LIM_MAX[TOTAL_SERVOS] = {
    180, 180, 180, 180, 180, 180,
    180, 180, 180, 134, 180, 180,
    180, 180, 180, 180
};

float currentAngles[TOTAL_SERVOS];

// ============================================================
// TIMING PARAMETERS
// ============================================================
int tiltTime      = 2500;
int settleDelay   = 1000;
int liftStageTime = 1200;
int plantTime     = 1500;
int actionSpeed   = 700;   // Default speed (ms) for gestures & actions

// ============================================================
// STANCE TARGETS (tunable live)
// ============================================================
// Left stance:  M1 hip roll, M2 hip pitch, M5 ankle roll
int leftTilt_M1 = 75;
int leftTilt_M2 = 180;
int leftTilt_M5 = 168;   // try 172-180 if the foot still rolls on its edge

// Right stance: M7 hip roll, M8 hip pitch, M11 ankle roll
int rightTilt_M7  = 100;
int rightTilt_M8  = 60;
int rightTilt_M11 = 62;  // mirror equivalent of a larger left value, try 55-50

// Pitch trims applied ONLY to the stance leg (fix forward/backward lean)
int rTrimAnkle = 0;   // added to M10 (right ankle pitch) while on right leg
int rTrimHip   = 0;   // added to M8  (right hip pitch)   while on right leg
int lTrimAnkle = 0;   // added to M4  (left ankle pitch)  while on left leg
int lTrimHip   = 0;   // added to M2  (left hip pitch)    while on left leg

int  stanceSide    = 0;    // -1 = Left foot, +1 = Right foot, 0 = Center
bool lifted        = false;
int  liftStage     = 0;    // 0 = tilt only, 1 = half lift, 2 = full lift
int  activeChannel = -1;

// ============================================================
// SERVO OUTPUT & INTERPOLATION
// ============================================================
void writeServo(uint8_t ch, float angle) {
    angle = constrain(angle, LIM_MIN[ch], LIM_MAX[ch]);
    uint16_t us;
    if (ch == 13) {
        us = map((long)(angle * 10.0f), 0, 1800, SERVO_MAX_US, SERVO_MIN_US);
    } else {
        us = map((long)(angle * 10.0f), 0, 1800, SERVO_MIN_US, SERVO_MAX_US);
    }
    pca.writeMicroseconds(ch, us);
}

void writeAll() {
    for (int i = 0; i < TOTAL_SERVOS; i++) writeServo(i, currentAngles[i]);
}

void enableServos() {
    writeAll();
    delay(50);
    digitalWrite(PCA_OE_PIN, LOW);
}

// Smoothstep eased movement; ALL joints move in sync (keeps the foot flat)
void moveTo(int ms, const float target[TOTAL_SERVOS]) {
    float start[TOTAL_SERVOS];
    float clampedTarget[TOTAL_SERVOS];
    for (int i = 0; i < TOTAL_SERVOS; i++) {
        start[i] = currentAngles[i];
        clampedTarget[i] = constrain(target[i], LIM_MIN[i], LIM_MAX[i]);
    }

    int steps = max(1, ms / FRAME_MS);
    for (int s = 1; s <= steps; s++) {
        float t = (float)s / steps;
        float e = t * t * (3.0f - 2.0f * t);
        for (int i = 0; i < TOTAL_SERVOS; i++) {
            currentAngles[i] = start[i] + (clampedTarget[i] - start[i]) * e;
            writeServo(i, currentAngles[i]);
        }
        delay(FRAME_MS);
    }
    for (int i = 0; i < TOTAL_SERVOS; i++) {
        currentAngles[i] = clampedTarget[i];
        writeServo(i, currentAngles[i]);
    }
}

void copyStanding(float pose[TOTAL_SERVOS]) {
    for (int i = 0; i < TOTAL_SERVOS; i++) pose[i] = (float)standingAngles[i];
}

// ============================================================
// FLASH STORAGE
// ============================================================
#define POSE_FILE "/pose16_v5.txt"

void savePose() {
    File f = LittleFS.open(POSE_FILE, FILE_WRITE);
    if (!f) { Serial.println("[ERR] Failed to save pose!"); return; }
    for (int i = 0; i < TOTAL_SERVOS; i++) { f.print(standingAngles[i]); f.print(","); }
    f.println();
    f.close();
    Serial.println("[OK] Saved 16 standing angles to flash.");
}

void loadPose() {
    if (!LittleFS.exists(POSE_FILE)) { savePose(); return; }
    File f = LittleFS.open(POSE_FILE, FILE_READ);
    if (!f) return;
    String line = f.readStringUntil('\n');
    f.close();
    int r = 0, t = 0;
    for (int i = 0; i < (int)line.length() && t < TOTAL_SERVOS; i++) {
        if (line.charAt(i) == ',') {
            standingAngles[t] = constrain(line.substring(r, i).toInt(), 0, 180);
            r = i + 1;
            t++;
        }
    }
    Serial.println("[BOOT] Loaded saved standing pose from flash.");
}

// ============================================================
// POSE BUILDER (single source of truth for every stance pose)
//   side  : -1 Left stance, +1 Right stance, 0 standing
//   stage : 0 tilt only, 1 half lift, 2 full lift
// ============================================================
void buildPose(int side, int stage, float pose[TOTAL_SERVOS]) {
    copyStanding(pose);
    if (side == 0) return;

    if (side < 0) {
        // ---- LEFT STANCE ----
        pose[1] = leftTilt_M1;
        pose[2] = leftTilt_M2 + lTrimHip;
        pose[4] = standingAngles[4] + lTrimAnkle;
        pose[5] = leftTilt_M5;
        if (stage == 1) { pose[8] = 100; pose[9] = 108; }   // lift Right leg
        if (stage == 2) { pose[8] = 130; pose[9] = 78;  }
    } else {
        // ---- RIGHT STANCE ----
        pose[7]  = rightTilt_M7;
        pose[8]  = rightTilt_M8 + rTrimHip;
        pose[10] = standingAngles[10] + rTrimAnkle;
        pose[11] = rightTilt_M11;
        if (stage == 1) { pose[2] = 138; pose[4] = 32; }    // lift Left leg
        if (stage == 2) { pose[2] = 110; pose[4] = 3;  }
    }
}

// Re-apply current stance pose (used when you change trims live)
void reapplyStance() {
    if (stanceSide == 0) return;
    float p[TOTAL_SERVOS];
    buildPose(stanceSide, liftStage, p);
    moveTo(600, p);
}

// ============================================================
// TILT (hip + ankle move TOGETHER so the sole stays flat)
// ============================================================
void executeLeftTilt() {
    float p[TOTAL_SERVOS];
    buildPose(-1, 0, p);
    Serial.printf("[TILT LEFT] %d ms | M1:%d->%d M2:%d->%d M5:%d->%d (synchronized)\n",
                  tiltTime, standingAngles[1], leftTilt_M1,
                  standingAngles[2], leftTilt_M2 + lTrimHip,
                  standingAngles[5], leftTilt_M5);
    moveTo(tiltTime, p);
    stanceSide = -1; lifted = false; liftStage = 0;
}

void executeRightTilt() {
    float p[TOTAL_SERVOS];
    buildPose(+1, 0, p);
    Serial.printf("[TILT RIGHT] %d ms | M7:%d->%d M8:%d->%d M11:%d->%d (synchronized)\n",
                  tiltTime, standingAngles[7], rightTilt_M7,
                  standingAngles[8], rightTilt_M8 + rTrimHip,
                  standingAngles[11], rightTilt_M11);
    moveTo(tiltTime, p);
    stanceSide = +1; lifted = false; liftStage = 0;
}

// ============================================================
// BALANCE (Tilt -> Settle -> Gradual Lift)
// ============================================================
void balanceOnSide(int side) {
    if (side < 0) executeLeftTilt(); else executeRightTilt();

    Serial.printf("[SETTLE] Holding stance for %d ms...\n", settleDelay);
    delay(settleDelay);

    float p[TOTAL_SERVOS];

    Serial.println("[LIFT] Stage 1...");
    buildPose(side, 1, p);
    moveTo(liftStageTime, p);
    liftStage = 1;
    delay(250);

    Serial.println("[LIFT] Stage 2 (full)...");
    buildPose(side, 2, p);
    moveTo(liftStageTime, p);
    liftStage = 2;
    lifted = true;
}

void balanceOnLeftLeg()  { balanceOnSide(-1); }
void balanceOnRightLeg() { balanceOnSide(+1); }

// Lower lifted foot first, settle, then un-tilt
void toStand() {
    float p[TOTAL_SERVOS];

    if (lifted && stanceSide != 0) {
        buildPose(stanceSide, 0, p);
        Serial.println("[PLANT] Lowering lifted foot...");
        moveTo(plantTime, p);
        liftStage = 0;
        delay(settleDelay / 2);
    }

    Serial.println("[CENTER] Returning to standing pose...");
    copyStanding(p);
    moveTo(tiltTime, p);
    stanceSide = 0; lifted = false; liftStage = 0;
}

// Ensure the robot is standing on both feet before starting any gesture/action
void ensureStanding() {
    if (stanceSide != 0 || lifted) {
        toStand();
    }
}

// ============================================================
// WALKING
// ============================================================
void walkGait(int cycles) {
    if (cycles <= 0) return;

    float pStand[TOTAL_SERVOS];
    copyStanding(pStand);
    moveTo(tiltTime / 2, pStand);
    delay(settleDelay / 2);

    for (int c = 0; c < cycles; c++) {
        Serial.printf("\n--- WALK CYCLE %d of %d ---\n", c + 1, cycles);
        balanceOnLeftLeg();  delay(settleDelay / 2);
        toStand();           delay(settleDelay / 2);
        balanceOnRightLeg(); delay(settleDelay / 2);
        toStand();           delay(settleDelay / 2);
    }
}

// ============================================================
// ARM, LEG & FULL-BODY ACTIONS (Adapted from hash_v3.cpp)
//   Shoulder directions from your notes:
//   m12 (L Shoulder Pitch, stand 110): 0 = Front, 180 = Back
//   m13 (L Shoulder Roll,  stand 0)  : 0 = Down, 90 = Horizontal, 180 = Up
//   m14 (R Shoulder Pitch, stand 55) : 180 = Front, 0 = Back
//   m15 (R Shoulder Roll,  stand 0)  : 0 = Down, 90 = Horizontal, 180 = Up
// ============================================================

/* 1. SAY HI (Waves Right Arm) */
void sayHi(int count = 2, int speed = 600) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    copyStanding(p);

    p[14] = 180; // Right Shoulder Pitch to Front
    p[15] = 60;  // Right Shoulder Roll up
    moveTo(speed, p);

    for (int i = 0; i < count; i++) {
        p[15] = 25; moveTo(speed * 3 / 4, p);
        p[15] = 95; moveTo(speed * 3 / 4, p);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 2. HANDS UP (Raises both arms overhead/front) */
void handsUp(int count = 1, int speed = 1000) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[12] = 0;   // Left Shoulder Pitch Front
        p[13] = 20;  // Left Shoulder Roll slight flare
        p[14] = 180; // Right Shoulder Pitch Front
        p[15] = 20;  // Right Shoulder Roll slight flare
        moveTo(speed, p);
        delay(2000);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 3. CLAP (Brings arms forward and claps inward/outward) */
void clap(int count = 3, int speed = 500) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    copyStanding(p);

    // Raise both arms forward and slightly wide
    p[12] = 15;  p[13] = 45;
    p[14] = 165; p[15] = 45;
    moveTo(speed, p);

    for (int i = 0; i < count; i++) {
        // Clap inward
        p[13] = 0;  p[15] = 0;
        moveTo(speed / 2, p);
        // Open wide
        p[13] = 55; p[15] = 55;
        moveTo(speed / 2, p);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 4. FLYING ACTION (Flaps both arms up and down) */
void flyingAction(int count = 3, int speed = 700) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    copyStanding(p);

    p[13] = 60; p[15] = 60;
    moveTo(speed, p);

    for (int i = 0; i < count; i++) {
        p[12] = 80;  p[13] = 130;
        p[14] = 85;  p[15] = 130;
        moveTo(speed / 2, p);

        p[12] = 130; p[13] = 20;
        p[14] = 35;  p[15] = 20;
        moveTo(speed / 2, p);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 5. HIP POSE (Arms akimbo / resting out at sides) */
void hipPose(int count = 1, int speed = 1000) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[12] = 135; p[13] = 50;
        p[14] = 30;  p[15] = 50;
        moveTo(speed, p);
        delay(2000);
        copyStanding(p);
        moveTo(speed, p);
    }
}

/* 6. APE MOVE (Slight crouch with alternating arm swings) */
void apeMove(int count = 3, int speed = 600) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    copyStanding(p);

    // Slight crouch within knee safety bounds + arms out
    p[2]  = standingAngles[2] - 15;
    p[3]  = standingAngles[3] + 18;
    p[4]  = standingAngles[4] - 10;
    p[8]  = standingAngles[8] + 15;
    p[9]  = standingAngles[9] - 18;
    p[10] = standingAngles[10] + 10;
    p[12] = 45; p[13] = 45;
    p[14] = 120; p[15] = 45;
    moveTo(speed, p);

    for (int i = 0; i < count; i++) {
        p[12] = 20;  p[13] = 75;
        p[14] = 90;  p[15] = 20;
        moveTo(speed / 2, p);

        p[12] = 80;  p[13] = 20;
        p[14] = 155; p[15] = 75;
        moveTo(speed / 2, p);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 7. MAX SIT (Deep squat with forward arm counterbalance) */
void maxSit(int count = 1, int speed = 1200) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        // Flex hips, knees (M3 increases, M9 decreases), and dorsiflex ankles
        p[2]  = standingAngles[2] - 40;  // L Hip Pitch (165 -> 125)
        p[3]  = standingAngles[3] + 35;  // L Knee Pitch (120 -> 155, > 112 safe)
        p[4]  = standingAngles[4] - 25;  // L Ankle Pitch (60 -> 35)
        p[8]  = standingAngles[8] + 40;  // R Hip Pitch (80 -> 120)
        p[9]  = standingAngles[9] - 35;  // R Knee Pitch (130 -> 95, < 134 safe)
        p[10] = standingAngles[10] + 25; // R Ankle Pitch (110 -> 135)
        // Counterbalance arms forward
        p[12] = 25;  p[13] = 30;
        p[14] = 140; p[15] = 30;

        moveTo(speed, p);
        delay(2000);
        copyStanding(p);
        moveTo(speed, p);
    }
}

/* 8. HAND SIT ZIGZAK (Half squat with alternating arm swings) */
void handSitZigzak(int count = 3, int speed = 700) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    copyStanding(p);

    // Half squat
    p[2]  = standingAngles[2] - 25;
    p[3]  = standingAngles[3] + 22;
    p[4]  = standingAngles[4] - 15;
    p[8]  = standingAngles[8] + 25;
    p[9]  = standingAngles[9] - 22;
    p[10] = standingAngles[10] + 15;
    p[13] = 35; p[15] = 35;
    moveTo(speed, p);

    for (int i = 0; i < count; i++) {
        p[12] = 20;  p[14] = 40;
        moveTo(speed / 2, p);
        p[12] = 130; p[14] = 160;
        moveTo(speed / 2, p);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 9. BOW (Formal forward torso bow) */
void bow(int count = 1, int speed = 1000) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[12] = 90; p[13] = 25;
        p[14] = 75; p[15] = 25;
        moveTo(speed / 2, p);

        // Pitch torso forward at hips while bracing ankles slightly
        p[2]  = standingAngles[2] - 35;  // L Hip Pitch forward
        p[4]  = standingAngles[4] + 10;  // L Ankle brace
        p[8]  = standingAngles[8] + 35;  // R Hip Pitch forward
        p[10] = standingAngles[10] - 10; // R Ankle brace
        moveTo(speed, p);
        delay(1800);

        copyStanding(p);
        moveTo(speed, p);
    }
}

/* 10. RIGHT BOW & LEFT BOW */
void rightBow(int count = 1, int speed = 1000) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[12] = 50;  p[13] = 15; // Left arm across front
        p[14] = 55;  p[15] = 75; // Right arm out to side
        moveTo(speed / 2, p);

        p[2]  = standingAngles[2] - 35;
        p[4]  = standingAngles[4] + 10;
        p[8]  = standingAngles[8] + 35;
        p[10] = standingAngles[10] - 10;
        moveTo(speed, p);
        delay(1500);

        copyStanding(p);
        moveTo(speed, p);
    }
}

void leftBow(int count = 1, int speed = 1000) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[12] = 110; p[13] = 75; // Left arm out to side
        p[14] = 115; p[15] = 15; // Right arm across front
        moveTo(speed / 2, p);

        p[2]  = standingAngles[2] - 35;
        p[4]  = standingAngles[4] + 10;
        p[8]  = standingAngles[8] + 35;
        p[10] = standingAngles[10] - 10;
        moveTo(speed, p);
        delay(1500);

        copyStanding(p);
        moveTo(speed, p);
    }
}

/* 11. SIDE SHAKE (Rocks smoothly between Left Stance Tilt and Right Stance Tilt) */
void sideShake(int count = 3, int speed = 900) {
    ensureStanding();
    float pL[TOTAL_SERVOS], pR[TOTAL_SERVOS], pStand[TOTAL_SERVOS];
    buildPose(-1, 0, pL);
    pL[13] = 45; pL[15] = 15;

    buildPose(+1, 0, pR);
    pR[13] = 15; pR[15] = 45;

    for (int i = 0; i < count; i++) {
        moveTo(speed, pL);
        moveTo(speed, pR);
    }
    copyStanding(pStand);
    moveTo(speed, pStand);
}

/* 12. HIP SHAKE (Twists Hip Yaw left/right with arm counter-swing) */
void hipShake(int count = 3, int speed = 700) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[0]  = standingAngles[0]  + 20; // L Hip Yaw inward
        p[6]  = standingAngles[6]  - 20; // R Hip Yaw inward
        p[12] = 80; p[14] = 25;
        p[13] = 20; p[15] = 20;
        moveTo(speed, p);

        copyStanding(p);
        p[0]  = constrain(standingAngles[0] - 15, 0, 180);
        p[6]  = constrain(standingAngles[6] - 35, 0, 180);
        p[12] = 140; p[14] = 85;
        p[13] = 20;  p[15] = 20;
        moveTo(speed, p);
    }
    copyStanding(p);
    moveTo(speed, p);
}

/* 13. RIGHT LEG UP & LEFT LEG UP (Tilts first, settles, then pumps lifted leg & arms) */
void rightLegUp(int count = 2, int speed = 800) {
    executeLeftTilt();
    delay(settleDelay);

    float pMid[TOTAL_SERVOS], pFull[TOTAL_SERVOS];
    buildPose(-1, 1, pMid);
    pMid[13] = 40; pMid[15] = 40;

    buildPose(-1, 2, pFull);
    pFull[13] = 100; pFull[15] = 100;

    for (int i = 0; i < count; i++) {
        moveTo(speed, pFull);
        moveTo(speed, pMid);
    }
    lifted = true; liftStage = 1;
    toStand();
}

void leftLegUp(int count = 2, int speed = 800) {
    executeRightTilt();
    delay(settleDelay);

    float pMid[TOTAL_SERVOS], pFull[TOTAL_SERVOS];
    buildPose(+1, 1, pMid);
    pMid[13] = 40; pMid[15] = 40;

    buildPose(+1, 2, pFull);
    pFull[13] = 100; pFull[15] = 100;

    for (int i = 0; i < count; i++) {
        moveTo(speed, pFull);
        moveTo(speed, pMid);
    }
    lifted = true; liftStage = 1;
    toStand();
}

/* 14. BALL KICK RIGHT & BALL KICK LEFT (Stance tilt -> Lift -> Kick -> Plant) */
void ballKickRight(int count = 1, int speed = 700) {
    for (int i = 0; i < count; i++) {
        executeLeftTilt();
        delay(settleDelay);

        float pPrep[TOTAL_SERVOS], pKick[TOTAL_SERVOS];
        buildPose(-1, 1, pPrep); // Lift Right leg halfway (M8=100, M9=108)
        pPrep[12] = 80; pPrep[13] = 35; pPrep[15] = 35;
        moveTo(speed, pPrep);
        delay(200);

        // Kick Right leg forward (M8=135 forward hip pitch, M9=130 straight knee)
        buildPose(-1, 1, pKick);
        pKick[8]  = 135;
        pKick[9]  = 130;
        pKick[12] = 50; pKick[13] = 45; pKick[15] = 45;
        moveTo(speed / 2, pKick);
        delay(250);

        // Retract to lifted pose before planting
        moveTo(speed * 3 / 4, pPrep);
        lifted = true; liftStage = 1;
        toStand();
    }
}

void ballKickLeft(int count = 1, int speed = 700) {
    for (int i = 0; i < count; i++) {
        executeRightTilt();
        delay(settleDelay);

        float pPrep[TOTAL_SERVOS], pKick[TOTAL_SERVOS];
        buildPose(+1, 1, pPrep); // Lift Left leg halfway (M2=138, M4=32)
        pPrep[14] = 85; pPrep[13] = 35; pPrep[15] = 35;
        moveTo(speed, pPrep);
        delay(200);

        // Kick Left leg forward (M2=105 forward hip pitch, M3=120 straight knee, M4=45)
        buildPose(+1, 1, pKick);
        pKick[2]  = 105;
        pKick[3]  = 120;
        pKick[4]  = 45;
        pKick[14] = 115; pKick[13] = 45; pKick[15] = 45;
        moveTo(speed / 2, pKick);
        delay(250);

        moveTo(speed * 3 / 4, pPrep);
        lifted = true; liftStage = 1;
        toStand();
    }
}

/* 15. TURN RIGHT & TURN LEFT (Stance-first tilt + Hip Yaw rotation) */
void turnRight(int steps = 3, int speed = 800) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < steps; i++) {
        // 1. Tilt onto Left Leg
        executeLeftTilt();
        delay(settleDelay / 2);

        // 2. Lift Right Leg halfway & twist Right Hip Yaw (M6)
        buildPose(-1, 1, p);
        p[6] = standingAngles[6] - 20;
        moveTo(speed, p);

        // 3. Lower Right Leg while holding Yaw twist
        buildPose(-1, 0, p);
        p[6] = standingAngles[6] - 20;
        moveTo(speed, p);

        // 4. Return to standing center (untwists Yaw)
        copyStanding(p);
        moveTo(speed, p);
        stanceSide = 0; lifted = false; liftStage = 0;
    }
}

void turnLeft(int steps = 3, int speed = 800) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < steps; i++) {
        // 1. Tilt onto Right Leg
        executeRightTilt();
        delay(settleDelay / 2);

        // 2. Lift Left Leg halfway & twist Left Hip Yaw (M0)
        buildPose(+1, 1, p);
        p[0] = standingAngles[0] + 20;
        moveTo(speed, p);

        // 3. Lower Left Leg while holding Yaw twist
        buildPose(+1, 0, p);
        p[0] = standingAngles[0] + 20;
        moveTo(speed, p);

        // 4. Return to standing center (untwists Yaw)
        copyStanding(p);
        moveTo(speed, p);
        stanceSide = 0; lifted = false; liftStage = 0;
    }
}

/* 16. MOVE RIGHT & MOVE LEFT (Side-step using synced tilts) */
void moveRight(int steps = 3, int speed = 800) {
    ensureStanding();
    float pL[TOTAL_SERVOS], pR[TOTAL_SERVOS], pStand[TOTAL_SERVOS];
    for (int i = 0; i < steps; i++) {
        // Tilt onto Left Leg and abduct Right Leg slightly
        buildPose(-1, 0, pL);
        pL[7]  = standingAngles[7] - 12;
        pL[12] = 80; pL[15] = 35;
        moveTo(speed, pL);

        // Shift onto Right Leg to pull Left Leg over
        buildPose(+1, 0, pR);
        pR[12] = 80; pR[15] = 35;
        moveTo(speed, pR);

        copyStanding(pStand);
        moveTo(speed, pStand);
    }
    stanceSide = 0; lifted = false; liftStage = 0;
}

void moveLeft(int steps = 3, int speed = 800) {
    ensureStanding();
    float pR[TOTAL_SERVOS], pL[TOTAL_SERVOS], pStand[TOTAL_SERVOS];
    for (int i = 0; i < steps; i++) {
        // Tilt onto Right Leg and abduct Left Leg slightly
        buildPose(+1, 0, pR);
        pR[1]  = standingAngles[1] + 12;
        pR[13] = 35; pR[14] = 85;
        moveTo(speed, pR);

        // Shift onto Left Leg to pull Right Leg over
        buildPose(-1, 0, pL);
        pL[13] = 35; pL[14] = 85;
        moveTo(speed, pL);

        copyStanding(pStand);
        moveTo(speed, pStand);
    }
    stanceSide = 0; lifted = false; liftStage = 0;
}

/* 17. BEND UP & PUSH UP (Safe range within knee limits M3>=112, M9<=134) */
void bendUp(int count = 1, int speed = 1000) {
    ensureStanding();
    float p[TOTAL_SERVOS];
    for (int i = 0; i < count; i++) {
        copyStanding(p);
        p[2]  = standingAngles[2] - 45;
        p[3]  = standingAngles[3] + 30;
        p[4]  = standingAngles[4] - 20;
        p[8]  = standingAngles[8] + 45;
        p[9]  = standingAngles[9] - 30;
        p[10] = standingAngles[10] + 20;
        p[12] = 30; p[14] = 135;
        moveTo(speed, p);

        p[2]  = standingAngles[2] - 60;
        p[8]  = standingAngles[8] + 60;
        p[12] = 10; p[14] = 160;
        moveTo(speed, p);

        copyStanding(p);
        moveTo(speed, p);
    }
}

void pushUp(int count = 3, int speed = 900) {
    ensureStanding();
    float pPrep[TOTAL_SERVOS], pDown[TOTAL_SERVOS], pStand[TOTAL_SERVOS];
    copyStanding(pPrep);
    // Crouch and extend arms straight forward
    pPrep[2]  = standingAngles[2] - 40;
    pPrep[3]  = standingAngles[3] + 35;
    pPrep[4]  = standingAngles[4] - 25;
    pPrep[8]  = standingAngles[8] + 40;
    pPrep[9]  = standingAngles[9] - 35;
    pPrep[10] = standingAngles[10] + 25;
    pPrep[12] = 10; pPrep[13] = 15;
    pPrep[14] = 165; pPrep[15] = 15;
    moveTo(speed, pPrep);

    copyStanding(pDown);
    for (int j = 0; j < TOTAL_SERVOS; j++) pDown[j] = pPrep[j];
    pDown[13] = 75; pDown[15] = 75; // Flare shoulder rolls for push-up pump

    for (int i = 0; i < count; i++) {
        moveTo(speed * 3 / 4, pDown);
        moveTo(speed * 3 / 4, pPrep);
    }
    copyStanding(pStand);
    moveTo(speed, pStand);
}

// ============================================================
// MENU, SETUP & LOOP
// ============================================================
void printMenu() {
    Serial.println("\n=======================================================");
    Serial.println("   HASH V3 SYNCED-TILT, TRIM & FULL ACTION ENGINE      ");
    Serial.println("=======================================================");
    Serial.println("  [BALANCE & WALK]");
    Serial.println("  stand | tiltl | tiltr | leftbal | rightbal | walk [n]");
    Serial.println("  tilttime/settle/lifttime/planttime/speed <ms>");
    Serial.println("  [LIVE STANCE TRIMS (re-applies instantly)]");
    Serial.println("  lroll <deg>   -> Left ankle roll M5 target  (default 168)");
    Serial.println("  rroll <deg>   -> Right ankle roll M11 target (default 62)");
    Serial.println("  ltrim / rtrim <deg> -> Left(M4) / Right(M10) ankle pitch trim");
    Serial.println("  lhip  / rhip  <deg> -> Left(M2) / Right(M8)  hip pitch trim");
    Serial.println("  [ARMS, GESTURES & BODY ACTIONS]");
    Serial.println("  sayhi | handsup | clap | fly | hippose | ape");
    Serial.println("  sit   | zigzag  | bow  | rbow | lbow | bendup | pushup");
    Serial.println("  sideshake | hipshake | legupr | legupl | kickr | kickl");
    Serial.println("  turnr [n] | turnl [n] | mover [n] | movel [n]");
    Serial.println("  [CALIBRATION]");
    Serial.println("  resetstand, relax, status, m0-m15, rot<angle>, save");
    Serial.println("-------------------------------------------------------");
}

void setup() {
    pinMode(PCA_OE_PIN, OUTPUT);
    digitalWrite(PCA_OE_PIN, HIGH);

    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== ESP32-S3 16-CHANNEL PCA9685 READY ===");

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(100000);
    pca.begin();
    pca.setPWMFreq(SERVO_FREQ);

    LittleFS.begin(true);
    loadPose();

    for (int i = 0; i < TOTAL_SERVOS; i++) currentAngles[i] = standingAngles[i];
    enableServos();
    printMenu();
}

void loop() {
    if (!Serial.available()) return;

    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    Serial.print(">> ["); Serial.print(cmd); Serial.println("]");

    if (cmd == "status") {
        Serial.println("\n--- Standing Angles & Live Positions ---");
        for (int i = 0; i < TOTAL_SERVOS; i++) {
            Serial.printf("m%d [%s]: stand=%d | current=%.1f\n",
                          i, jointNames[i], standingAngles[i], currentAngles[i]);
        }
        Serial.printf("Timing: tilt=%d settle=%d liftStage=%d plant=%d actionSpeed=%d\n",
                      tiltTime, settleDelay, liftStageTime, plantTime, actionSpeed);
        Serial.printf("Left  stance: M1=%d M2=%d M5=%d | trims ankle=%d hip=%d\n",
                      leftTilt_M1, leftTilt_M2, leftTilt_M5, lTrimAnkle, lTrimHip);
        Serial.printf("Right stance: M7=%d M8=%d M11=%d | trims ankle=%d hip=%d\n",
                      rightTilt_M7, rightTilt_M8, rightTilt_M11, rTrimAnkle, rTrimHip);
    }
    else if (cmd == "menu" || cmd == "help") {
        printMenu();
    }
    else if (cmd == "stand") {
        enableServos(); toStand();
        Serial.println("[CMD] Standing.");
    }
    else if (cmd == "tiltl") {
        enableServos(); executeLeftTilt();
        Serial.println("[CMD] Left tilt complete.");
    }
    else if (cmd == "tiltr") {
        enableServos(); executeRightTilt();
        Serial.println("[CMD] Right tilt complete.");
    }
    else if (cmd == "leftbal" || cmd == "onelegl" || cmd == "balancel") {
        enableServos(); balanceOnLeftLeg();
        Serial.println("[CMD] Balancing on LEFT foot. 'stand' to return.");
    }
    else if (cmd == "rightbal" || cmd == "oneleg" || cmd == "onelegr" || cmd == "balancer") {
        enableServos(); balanceOnRightLeg();
        Serial.println("[CMD] Balancing on RIGHT foot. 'stand' to return.");
    }
    else if (cmd.startsWith("walk")) {
        int n = cmd.substring(4).toInt();
        if (n <= 0) n = 2;
        enableServos(); walkGait(n);
        Serial.println("[CMD] Walk complete.");
    }
    // ---------- ARM & BODY ACTIONS ----------
    else if (cmd == "sayhi") {
        enableServos(); sayHi(2, actionSpeed);
        Serial.println("[CMD] Say Hi complete.");
    }
    else if (cmd == "handsup") {
        enableServos(); handsUp(1, actionSpeed);
        Serial.println("[CMD] Hands Up complete.");
    }
    else if (cmd == "clap") {
        enableServos(); clap(3, actionSpeed);
        Serial.println("[CMD] Clap complete.");
    }
    else if (cmd == "fly" || cmd == "flying") {
        enableServos(); flyingAction(3, actionSpeed);
        Serial.println("[CMD] Flying Action complete.");
    }
    else if (cmd == "hippose") {
        enableServos(); hipPose(1, actionSpeed);
        Serial.println("[CMD] Hip Pose complete.");
    }
    else if (cmd == "ape") {
        enableServos(); apeMove(3, actionSpeed);
        Serial.println("[CMD] Ape Move complete.");
    }
    else if (cmd == "sit" || cmd == "maxsit") {
        enableServos(); maxSit(1, actionSpeed + 300);
        Serial.println("[CMD] Sit complete.");
    }
    else if (cmd == "zigzag") {
        enableServos(); handSitZigzak(3, actionSpeed);
        Serial.println("[CMD] Hand Sit Zigzak complete.");
    }
    else if (cmd == "bow") {
        enableServos(); bow(1, actionSpeed + 200);
        Serial.println("[CMD] Bow complete.");
    }
    else if (cmd == "rbow" || cmd == "rightbow") {
        enableServos(); rightBow(1, actionSpeed + 200);
        Serial.println("[CMD] Right Bow complete.");
    }
    else if (cmd == "lbow" || cmd == "leftbow") {
        enableServos(); leftBow(1, actionSpeed + 200);
        Serial.println("[CMD] Left Bow complete.");
    }
    else if (cmd == "sideshake") {
        enableServos(); sideShake(3, actionSpeed + 200);
        Serial.println("[CMD] Side Shake complete.");
    }
    else if (cmd == "hipshake") {
        enableServos(); hipShake(3, actionSpeed);
        Serial.println("[CMD] Hip Shake complete.");
    }
    else if (cmd == "legupr") {
        enableServos(); rightLegUp(2, actionSpeed);
        Serial.println("[CMD] Right Leg Up complete.");
    }
    else if (cmd == "legupl") {
        enableServos(); leftLegUp(2, actionSpeed);
        Serial.println("[CMD] Left Leg Up complete.");
    }
    else if (cmd == "kickr") {
        enableServos(); ballKickRight(1, actionSpeed);
        Serial.println("[CMD] Ball Kick Right complete.");
    }
    else if (cmd == "kickl") {
        enableServos(); ballKickLeft(1, actionSpeed);
        Serial.println("[CMD] Ball Kick Left complete.");
    }
    else if (cmd.startsWith("turnr")) {
        int n = cmd.substring(5).toInt();
        if (n <= 0) n = 3;
        enableServos(); turnRight(n, actionSpeed);
        Serial.println("[CMD] Turn Right complete.");
    }
    else if (cmd.startsWith("turnl")) {
        int n = cmd.substring(5).toInt();
        if (n <= 0) n = 3;
        enableServos(); turnLeft(n, actionSpeed);
        Serial.println("[CMD] Turn Left complete.");
    }
    else if (cmd.startsWith("mover")) {
        int n = cmd.substring(5).toInt();
        if (n <= 0) n = 3;
        enableServos(); moveRight(n, actionSpeed);
        Serial.println("[CMD] Move Right complete.");
    }
    else if (cmd.startsWith("movel")) {
        int n = cmd.substring(5).toInt();
        if (n <= 0) n = 3;
        enableServos(); moveLeft(n, actionSpeed);
        Serial.println("[CMD] Move Left complete.");
    }
    else if (cmd == "bendup") {
        enableServos(); bendUp(1, actionSpeed + 200);
        Serial.println("[CMD] Bend Up complete.");
    }
    else if (cmd == "pushup") {
        enableServos(); pushUp(3, actionSpeed + 200);
        Serial.println("[CMD] Push Up complete.");
    }
    // ---------- TIMING TUNING ----------
    else if (cmd.startsWith("tilttime ")) {
        tiltTime = constrain(cmd.substring(9).toInt(), 500, 8000);
        Serial.printf("[CFG] tiltTime = %d ms\n", tiltTime);
    }
    else if (cmd.startsWith("settle ")) {
        settleDelay = constrain(cmd.substring(7).toInt(), 100, 5000);
        Serial.printf("[CFG] settleDelay = %d ms\n", settleDelay);
    }
    else if (cmd.startsWith("lifttime ")) {
        liftStageTime = constrain(cmd.substring(9).toInt(), 300, 5000);
        Serial.printf("[CFG] liftStageTime = %d ms\n", liftStageTime);
    }
    else if (cmd.startsWith("planttime ")) {
        plantTime = constrain(cmd.substring(10).toInt(), 300, 5000);
        Serial.printf("[CFG] plantTime = %d ms\n", plantTime);
    }
    else if (cmd.startsWith("speed ")) {
        actionSpeed = constrain(cmd.substring(6).toInt(), 250, 3000);
        Serial.printf("[CFG] actionSpeed = %d ms\n", actionSpeed);
    }
    // ---------- LIVE STANCE TUNING ----------
    else if (cmd.startsWith("lroll ")) {
        leftTilt_M5 = constrain(cmd.substring(6).toInt(), 0, 180);
        Serial.printf("[CFG] Left ankle roll M5 = %d\n", leftTilt_M5);
        reapplyStance();
    }
    else if (cmd.startsWith("rroll ")) {
        rightTilt_M11 = constrain(cmd.substring(6).toInt(), 0, 180);
        Serial.printf("[CFG] Right ankle roll M11 = %d\n", rightTilt_M11);
        reapplyStance();
    }
    else if (cmd.startsWith("ltrim ")) {
        lTrimAnkle = constrain(cmd.substring(6).toInt(), -30, 30);
        Serial.printf("[CFG] Left stance ankle pitch trim = %d\n", lTrimAnkle);
        reapplyStance();
    }
    else if (cmd.startsWith("rtrim ")) {
        rTrimAnkle = constrain(cmd.substring(6).toInt(), -30, 30);
        Serial.printf("[CFG] Right stance ankle pitch trim = %d\n", rTrimAnkle);
        reapplyStance();
    }
    else if (cmd.startsWith("lhip ")) {
        lTrimHip = constrain(cmd.substring(5).toInt(), -30, 30);
        Serial.printf("[CFG] Left stance hip pitch trim = %d\n", lTrimHip);
        reapplyStance();
    }
    else if (cmd.startsWith("rhip ")) {
        rTrimHip = constrain(cmd.substring(5).toInt(), -30, 30);
        Serial.printf("[CFG] Right stance hip pitch trim = %d\n", rTrimHip);
        reapplyStance();
    }
    // ---------- CALIBRATION & UTILITIES ----------
    else if (cmd == "resetstand") {
        int defaults[TOTAL_SERVOS] = {
            15,  100, 165, 120, 60,  155,
            180, 75,  80,  130, 110, 75,
            110, 0,   55,  0
        };
        for (int i = 0; i < TOTAL_SERVOS; i++) standingAngles[i] = defaults[i];
        savePose();
        enableServos();
        toStand();
        Serial.println("[CFG] Default standing angles restored.");
    }
    else if (cmd == "relax") {
        digitalWrite(PCA_OE_PIN, HIGH);
        Serial.println("[CMD] Relaxed. Hold the robot before the next command.");
    }
    else if (cmd.length() >= 2 && cmd.charAt(0) == 'm' && isDigit(cmd.charAt(1))) {
        int ch = cmd.substring(1).toInt();
        if (ch >= 0 && ch < TOTAL_SERVOS) {
            activeChannel = ch;
            Serial.printf("[SELECTED] m%d: %s (standing=%d, current=%.1f)\n",
                          ch, jointNames[ch], standingAngles[ch], currentAngles[ch]);
        } else Serial.println("[ERR] Use m0 to m15.");
    }
    else if (cmd.startsWith("rot")) {
        if (activeChannel >= 0) {
            int a = constrain(cmd.substring(3).toInt(), 0, 180);
            writeServo(activeChannel, a);
            standingAngles[activeChannel] = a;
            currentAngles[activeChannel] = a;
            Serial.printf("[MOVE] %s -> %d deg\n", jointNames[activeChannel], a);
        } else Serial.println("[ERR] Select a motor first (m0 to m15).");
    }
    else if (cmd == "save") {
        savePose();
    }
    else {
        Serial.println("[UNKNOWN] Type 'menu' to see all commands.");
    }
}