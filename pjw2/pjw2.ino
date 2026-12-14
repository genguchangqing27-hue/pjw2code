#include <Arduino.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <stdio.h>

/* ================= 1. Motor Direction & Speed Config ================= */
#define LEFT_FORWARD           (-1)   /* Channel 1 forward direction */
#define RIGHT_FORWARD          (-1)   /* Channel 2 forward direction */

#define FWD_LEFT_SPEED         50U    /* Straight speed Ch1 (physical right wheel) */
#define FWD_RIGHT_SPEED        55U    /* Straight speed Ch2 (physical left wheel, +5 offset) */
#define TURN_OUTER_SPEED       50U    /* Normal turn outer wheel forward speed */
#define TURN_INNER_SPEED       80U    /* Normal turn inner wheel reverse speed */
#define BACK_SPEED             60U    /* Short reverse brake speed on double-black corner */
#define CORNER_TURN_SPEED      50U    /* 90-degree corner turn speed */

/* ================= 2. Curve, U-Turn & Corner Timing ================= */
/* (A) Normal & U-Turn Parameters */
#define CROSS_SETTLE_MS        100UL  /* Centering settle delay after crossing line */
#define UTURN_SETTLE_MS        45UL   /* Deep recovery delay during U-turn */
#define UTURN_CHAIN_MS         850UL  /* Max interval between same-dir turns to detect U-turn */
#define UTURN_LOST_MAX_MS      220UL  /* Max lost-line straight time in U-turn before inward search */

/* (B) 90-Degree Corner Parameters */
#define DIRECT_TO_CORNER_MS    250UL  /* Switch to 90-deg turn if single-side turn exceeds 250ms */
#define BB_BACK_MS             150UL  /* Short reverse duration on double-black (BB) hit */
#define BB_CORNER_MIN_MS       400UL  /* Min 90-deg turn duration after BB reverse */
#define BB_CORNER_MAX_MS       550UL  /* Max 90-deg turn duration after BB reverse */
#define FOLLOW_CORNER_MIN_MS   200UL  /* Min 90-deg turn duration from single-side transition */
#define FOLLOW_CORNER_MAX_MS   400UL  /* Max 90-deg turn duration from single-side transition */

/* (C) Finish Line Detection & Multi-Stage Brake */
#define MIN_FINISH_DIST_CM     52UL   /* Min distance (cm) before enabling finish detection */
#define POST_CORNER_SAFE_MS    450UL  /* Lockout time (ms) after corner action to prevent false stop */
#define BB_DETECT_MS           25UL   /* BB hold time (ms) to confirm corner line */
#define FINISH_BB_UNIT_MS      8UL    /* Single BB sample unit duration (ms) at finish */
#define FINISH_BB_TARGET       3U     /* Required cumulative BB hits within finish window */
#define FINISH_BB_WINDOW_MS    800UL  /* Time window (ms) for cumulative BB confirmation */
#define FINISH_BACK1_MS        105UL  /* Finish brake stage 1 reverse duration (ms) */
#define FINISH_PAUSE_MS        75UL   /* Pause duration (ms) between reverse stages */
#define FINISH_BACK2_MS        60UL   /* Finish brake stage 2 reverse duration (ms) */
#define FINISH_BACK1_SPEED     60U    /* Finish brake stage 1 reverse speed */
#define FINISH_BACK2_SPEED     45U    /* Finish brake stage 2 reverse speed */

/* (D) Encoder Debounce & Calibration */
#define PULSE_MIN_INTERVAL_US  15000UL /* 15ms debounce to filter 500Hz PWM noise */
#define UM_PER_PULSE           9425UL  /* Micrometers per encoder pulse (9425um = 0.9425cm) */
                                       /* If 70cm reads as X cm, set to: 9425 * 70 / X */

/* ================= 3. Analog Sensor Thresholds ================= */
#define LEFT_THRESHOLD         400
#define RIGHT_THRESHOLD        400

/* ================= 4. Enums & Global State Variables ================= */
enum {
  STOP = 0,
  FORWARD,
  LEFT,
  RIGHT
};

enum {
  STATE_FORWARD = 0,   /* Normal straight / U-turn arc cruise */
  STATE_DIRECT_TURN,   /* Differential turn (line tracking, obtuse, U-turn) */
  STATE_BACK_UP,       /* Short reverse on double-black (BB) corner */
  STATE_CORNER_TURN,   /* 90-degree corner sweep turn */
  STATE_FINISH_BRAKE,  /* Finish line multi-stage reverse braking */
  STATE_FINISHED       /* Stopped and locked at finish line */
};

static volatile unsigned long pulses = 0;
static volatile uint8_t leftEnabled = 0;
static volatile uint8_t rightEnabled = 0;
static volatile uint8_t curLeftSpeed = FWD_LEFT_SPEED;
static volatile uint8_t curRightSpeed = FWD_RIGHT_SPEED;
static volatile int carState = STATE_FORWARD;

static int turnDir = LEFT;
static int lastTurn = LEFT;

static int turnStreak = 0;                    /* Consecutive same-direction turns (>=2 indicates U-turn) */
static unsigned long lastTurnEndTime = 0;     /* Timestamp when last turn ended */
static unsigned long forwardStartTime = 0;    /* Timestamp when current forward state started */

static int fromDoubleBlack = 0;               /* 1 = entered corner from BB, 0 = from single-side turn */
static int sawBlack = 0;
static unsigned long crossConfirmStart = 0;

static unsigned long lastCornerActionTime = 0;/* Timestamp of last corner reverse/turn action */
static unsigned long bbHoldStart = 0;         /* Start timestamp of continuous BB detection */
static uint8_t finishBBHits = 0;              /* Cumulative BB hits within finish time window */
static unsigned long finishBBWindowStart = 0; /* Start timestamp of finish BB time window */
static unsigned long finishBBTickStart = 0;   /* Start timestamp of single BB sample tick */
static uint8_t brakeStage = 0;                /* Finish multi-stage brake step */

static int rawSensors = 0;
static int sensors = 0;
static int ready = 0;
static int lastValL = 0;
static int lastValR = 0;
static unsigned long changedAt = 0;
static unsigned long stateStart = 0;
static unsigned long lastDisplay = 0;
static unsigned long runStartTime = 0;        /* Run start timestamp */
static unsigned long finishTime = 0;          /* Finish timestamp */

/* ================= 5. Low-Level Drivers & ISR ================= */
static void countPulse(void) {
  static unsigned long lastPulseUs = 0;
  unsigned long nowUs = micros();

  if (nowUs - lastPulseUs >= PULSE_MIN_INTERVAL_US) {
    lastPulseUs = nowUs;
    /* Count distance only when moving forward/tracking, subtract on reverse */
    if (carState == STATE_FORWARD || carState == STATE_DIRECT_TURN) {
      pulses++;
    } else if (carState == STATE_BACK_UP && pulses > 0) {
      pulses--;
    }
  }
}

static void outputLow(int pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
}

/* Timer1 ISR every 100us, 20 steps = 500Hz PWM */
ISR(TIMER1_COMPA_vect) {
  static uint8_t phase = 0;
  uint8_t leftLimit = curLeftSpeed / 5U;
  uint8_t rightLimit = curRightSpeed / 5U;

  if (phase == 0) {
    digitalWrite(11, (leftEnabled && leftLimit > 0) ? HIGH : LOW);
    digitalWrite(3, (rightEnabled && rightLimit > 0) ? HIGH : LOW);
  }
  if (phase >= leftLimit) {
    digitalWrite(11, LOW);
  }
  if (phase >= rightLimit) {
    digitalWrite(3, LOW);
  }

  phase++;
  if (phase >= 20U) {
    phase = 0;
  }
}

static void startSpeedTimer(void) {
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = F_CPU / 8 / 10000 - 1;
  TIFR1 = _BV(OCF1A);
  TIMSK1 = _BV(OCIE1A);
  TCCR1B = _BV(WGM12) | _BV(CS11);
}

static void motor(int enable, int pinA, int pinB, int direction,
                  volatile uint8_t *enabled) {
  *enabled = 0;
  digitalWrite(enable, LOW);
  digitalWrite(pinA, direction > 0 ? HIGH : LOW);
  digitalWrite(pinB, direction < 0 ? HIGH : LOW);
  *enabled = (uint8_t)(direction != 0);
}

static void setCarMotion(int leftMotor, int rightMotor, uint8_t leftSpd, uint8_t rightSpd) {
  curLeftSpeed = leftSpd;
  curRightSpeed = rightSpd;
  motor(11, 12, 13, leftMotor * LEFT_FORWARD, &leftEnabled);
  motor(3, A1, A2, rightMotor * RIGHT_FORWARD, &rightEnabled);
}

static unsigned long getTenthsCm(void) {
  unsigned long count = 0;
  noInterrupts();
  count = pulses;
  interrupts();
  return (unsigned long)(((uint64_t)count * UM_PER_PULSE + 500ULL) / 1000ULL);
}

static int readSensors(void) {
  int valL = analogRead(A3);
  int valR = analogRead(A4);
  int left = 0;
  int right = 0;

  lastValL = valL;
  lastValR = valR;

  /* Normalize output: Black line (B) = 1, White surface (W) = 0 */
  left  = (valL > LEFT_THRESHOLD)  ? 1 : 0;  /* Left sensor: higher reading = black */
  right = (valR < RIGHT_THRESHOLD) ? 1 : 0;  /* Right sensor: lower reading = black */

  return 2 * left + right;
}

/* ================= 6. 1602 LCD Driver ================= */
static void lcdNibble(uint8_t value) {
  int i;
  for (i = 0; i < 4; i++) {
    digitalWrite(4 + i, (value >> i) & 1U);
  }
  digitalWrite(9, HIGH);
  delayMicroseconds(1);
  digitalWrite(9, LOW);
}

static void lcdSend(uint8_t value, int isData) {
  digitalWrite(8, isData);
  lcdNibble(value >> 4);
  lcdNibble(value & 15U);
  delayMicroseconds(60);
}

static void lcdStart(void) {
  int pin;
  for (pin = 4; pin <= 9; pin++) {
    outputLow(pin);
  }
  pinMode(10, INPUT);

  delay(50);
  lcdNibble(3);
  delayMicroseconds(4500);
  lcdNibble(3);
  delayMicroseconds(4500);
  lcdNibble(3);
  delayMicroseconds(150);
  lcdNibble(2);
  delayMicroseconds(60);

  lcdSend(0x28, LOW);
  lcdSend(0x08, LOW);
  lcdSend(0x01, LOW);
  delayMicroseconds(2000);
  lcdSend(0x06, LOW);
  lcdSend(0x0C, LOW);
}

static void lcdLine(int row, const char *text) {
  int i;
  lcdSend(row == 0 ? 0x80 : 0xC0, LOW);

  for (i = 0; i < 16; i++) {
    if (*text != '\0') {
      lcdSend((uint8_t)(*text), HIGH);
      text++;
    } else {
      lcdSend(' ', HIGH);
    }
  }
}

static void showLCD(int left, int right, unsigned long now) {
  char line[28];
  const char *action = "FWD";
  unsigned long tenthsCm = getTenthsCm();
  unsigned long elapsedMs = 0;
  unsigned long hundredthsSec = 0;

  if (carState == STATE_FINISHED) {
    action = "STOP";
  } else if (carState == STATE_FINISH_BRAKE) {
    action = (brakeStage == 2) ? "BRK2" : "BRK1";
  } else if (carState == STATE_FORWARD && turnStreak >= 2) {
    action = "U-FW";
  } else if (carState == STATE_DIRECT_TURN) {
    action = (turnDir == LEFT) ? "LEFT" : "RGHT";
  } else if (carState == STATE_BACK_UP) {
    action = "BACK";
  } else if (carState == STATE_CORNER_TURN) {
    action = (turnDir == LEFT) ? "90-L" : "90-R";
  }

  snprintf(line, sizeof(line), "%c%c %-4s %lu.%lucm",
           left ? 'B' : 'W', right ? 'B' : 'W', action,
           tenthsCm / 10UL, tenthsCm % 10UL);
  lcdLine(0, line);

  elapsedMs = (carState == STATE_FINISHED) ? (finishTime - runStartTime) : (now - runStartTime);
  hundredthsSec = elapsedMs / 10UL;
  snprintf(line, sizeof(line), "Time: %lu.%02lus",
           hundredthsSec / 100UL, hundredthsSec % 100UL);
  lcdLine(1, line);
}

/* ================= 7. State Machine Action Helpers ================= */
static void startForward(unsigned long now, int recordTurn) {
  if (recordTurn) {
    if (lastTurn == turnDir && (now - lastTurnEndTime) <= UTURN_CHAIN_MS) {
      turnStreak++;
    } else {
      turnStreak = 1;
    }
    lastTurn = turnDir;
    lastTurnEndTime = now;
  }

  carState = STATE_FORWARD;
  forwardStartTime = now;

  if (turnStreak >= 2) {
    if (lastTurn == LEFT) {
      setCarMotion(1, 1, FWD_LEFT_SPEED, FWD_RIGHT_SPEED - 15U);
    } else {
      setCarMotion(1, 1, FWD_LEFT_SPEED - 15U, FWD_RIGHT_SPEED);
    }
  } else {
    setCarMotion(1, 1, FWD_LEFT_SPEED, FWD_RIGHT_SPEED);
  }
}

static void startDirectTurn(int targetDir, unsigned long now) {
  turnDir = targetDir;
  carState = STATE_DIRECT_TURN;
  stateStart = now;
  sawBlack = 1;
  crossConfirmStart = 0;

  if (turnDir == LEFT) {
    setCarMotion(1, -1, TURN_OUTER_SPEED, TURN_INNER_SPEED);
  } else {
    setCarMotion(-1, 1, TURN_INNER_SPEED, TURN_OUTER_SPEED);
  }
}

static void startBBBackUp(int targetDir, unsigned long now) {
  turnDir = targetDir;
  turnStreak = 0;
  fromDoubleBlack = 1;
  lastCornerActionTime = now;
  carState = STATE_BACK_UP;
  stateStart = now;
  setCarMotion(-1, -1, BACK_SPEED, BACK_SPEED);
}

static void startCornerTurn(int fromBB, unsigned long now) {
  fromDoubleBlack = fromBB;
  turnStreak = 0;
  lastCornerActionTime = now;
  carState = STATE_CORNER_TURN;
  stateStart = now;
  sawBlack = 0;
  crossConfirmStart = 0;

  if (turnDir == LEFT) {
    setCarMotion(1, -1, CORNER_TURN_SPEED, CORNER_TURN_SPEED);
  } else {
    setCarMotion(-1, 1, CORNER_TURN_SPEED, CORNER_TURN_SPEED);
  }
}

static void startFinishBrake(unsigned long now) {
  carState = STATE_FINISH_BRAKE;
  brakeStage = 0;
  stateStart = now;
  setCarMotion(-1, -1, FINISH_BACK1_SPEED, FINISH_BACK1_SPEED);
}

/* ================= 8. Setup & Main Loop ================= */
void setup(void) {
  outputLow(11);
  outputLow(3);
  outputLow(12);
  outputLow(13);
  outputLow(A1);
  outputLow(A2);

  pinMode(A3, INPUT);
  pinMode(A4, INPUT);
  pinMode(2, INPUT);
  attachInterrupt(digitalPinToInterrupt(2), countPulse, RISING);

  lcdStart();
  rawSensors = readSensors();
  sensors = rawSensors;
  changedAt = millis();
  runStartTime = changedAt;
  lastDisplay = changedAt - 100UL;
  startSpeedTimer();

  noInterrupts();
  pulses = 0;
  interrupts();

  startForward(changedAt, 0);
}

void loop(void) {
  unsigned long now = millis();
  int reading = readSensors();
  int left = 0;
  int right = 0;

  if (reading != rawSensors) {
    rawSensors = reading;
    changedAt = now;
  }
  if (now - changedAt >= 4UL) {
    sensors = rawSensors;
    ready = 1;
  }

  left = sensors / 2;
  right = sensors % 2;

  if (ready) {
    int inFinishZone = 0;
    int crossingFinishBB = 0;

    /* 1. Finish locked stop state */
    if (carState == STATE_FINISHED) {
      if (now - lastDisplay >= 100UL) {
        lastDisplay = now;
        showLCD(left, right, now);
      }
      return;
    }

    /* 2. Finish two-stage reverse brake: hard reverse -> pause -> soft reverse -> stop */
    if (carState == STATE_FINISH_BRAKE) {
      unsigned long elapsed = now - stateStart;
      if (brakeStage == 0 && elapsed >= FINISH_BACK1_MS) {
        brakeStage = 1;
        stateStart = now;
        setCarMotion(0, 0, 0, 0);
      } else if (brakeStage == 1 && elapsed >= FINISH_PAUSE_MS) {
        brakeStage = 2;
        stateStart = now;
        setCarMotion(-1, -1, FINISH_BACK2_SPEED, FINISH_BACK2_SPEED);
      } else if (brakeStage == 2 && elapsed >= FINISH_BACK2_MS) {
        setCarMotion(0, 0, 0, 0);
        carState = STATE_FINISHED;
        finishTime = now;
        showLCD(left, right, now);
        return;
      }

      if (now - lastDisplay >= 100UL) {
        lastDisplay = now;
        showLCD(left, right, now);
      }
      return;
    }

    /* Reset finish BB counter if time window expires */
    if (finishBBHits > 0 && (now - finishBBWindowStart) > FINISH_BB_WINDOW_MS) {
      finishBBHits = 0;
      finishBBWindowStart = 0;
      finishBBTickStart = 0;
    }

    /* 3. Double-black (BB) detection: stop after cumulative BB hits in finish zone */
    inFinishZone = (getTenthsCm() >= (MIN_FINISH_DIST_CM * 10UL) &&
                    (now - lastCornerActionTime) >= POST_CORNER_SAFE_MS);

    if ((carState == STATE_FORWARD || carState == STATE_DIRECT_TURN) && left && right) {
      if (inFinishZone) {
        crossingFinishBB = 1;
        if (carState != STATE_FORWARD) {
          carState = STATE_FORWARD;
          setCarMotion(1, 1, FWD_LEFT_SPEED, FWD_RIGHT_SPEED);
        }
        if (finishBBWindowStart == 0) {
          finishBBWindowStart = now;
        }
        if (finishBBTickStart == 0) {
          finishBBTickStart = now;
        } else if (now - finishBBTickStart >= FINISH_BB_UNIT_MS) {
          finishBBTickStart = now;
          finishBBHits++;
          if (finishBBHits >= FINISH_BB_TARGET) {
            finishBBHits = 0;
            finishBBWindowStart = 0;
            finishBBTickStart = 0;
            startFinishBrake(now);
            showLCD(left, right, now);
            return;
          }
        }
      } else {
        finishBBTickStart = 0;
        if (bbHoldStart == 0) {
          bbHoldStart = now;
        } else if (now - bbHoldStart >= BB_DETECT_MS) {
          bbHoldStart = 0;
          /* Still on track or in corner: execute corner reverse and turn */
          startBBBackUp(lastTurn, now);
        }
      }
    } else {
      bbHoldStart = 0;
      finishBBTickStart = 0;
    }

    /* 4. Normal line-following and corner state machine */
    if (!crossingFinishBB) {
      switch (carState) {
        case STATE_FORWARD: {
          if (left && !right) {
            startDirectTurn(LEFT, now);
          } else if (!left && right) {
            startDirectTurn(RIGHT, now);
          } else if (turnStreak >= 2 && (now - forwardStartTime) >= UTURN_LOST_MAX_MS) {
            startDirectTurn(lastTurn, now);
          }
          break;
        }

        case STATE_DIRECT_TURN: {
          unsigned long elapsed = now - stateStart;
          int activeSensor = (turnDir == LEFT) ? left : right;
          int otherSensor  = (turnDir == LEFT) ? right : left;
          unsigned long settleNeed = (turnStreak >= 2) ? UTURN_SETTLE_MS : CROSS_SETTLE_MS;

          /* Other sensor hits black during turn: transition to 90-deg corner turn */
          if (otherSensor == 1) {
            startCornerTurn(0, now);
            break;
          }

          if (activeSensor == 1) {
            sawBlack = 1;
            crossConfirmStart = 0;
          } else if (sawBlack == 1) {
            if (crossConfirmStart == 0) {
              crossConfirmStart = now;
            } else if (now - crossConfirmStart >= settleNeed) {
              startForward(now, 1);
              break;
            }
          }

          if (elapsed >= DIRECT_TO_CORNER_MS) {
            startCornerTurn(0, now);
          }
          break;
        }

        case STATE_BACK_UP: {
          if (now - stateStart >= BB_BACK_MS) {
            startCornerTurn(1, now);
          }
          break;
        }

        case STATE_CORNER_TURN: {
          unsigned long elapsed = now - stateStart;
          int activeSensor = (turnDir == LEFT) ? left : right;
          int otherSensor  = (turnDir == LEFT) ? right : left;
          unsigned long minTurn = fromDoubleBlack ? BB_CORNER_MIN_MS : FOLLOW_CORNER_MIN_MS;
          unsigned long maxTurn = fromDoubleBlack ? BB_CORNER_MAX_MS : FOLLOW_CORNER_MAX_MS;

          if (elapsed >= minTurn) {
            if (otherSensor == 1) {
              startForward(now, 1);
              break;
            }
            if (activeSensor == 1) {
              sawBlack = 1;
              crossConfirmStart = 0;
            } else if (sawBlack == 1) {
              if (crossConfirmStart == 0) {
                crossConfirmStart = now;
              } else if (now - crossConfirmStart >= CROSS_SETTLE_MS) {
                startForward(now, 1);
                break;
              }
            }
          }

          if (elapsed >= maxTurn) {
            startForward(now, 1);
          }
          break;
        }

        default:
          break;
      }
    }
  }

  if (now - lastDisplay >= 100UL) {
    lastDisplay = now;
    showLCD(left, right, now);
  }
}