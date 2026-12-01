// LINE FOLLOWER - 5 IR sensors + PID + L298N + Arduino Uno
// Black line on white banner.
// MODE 0 = motor test, MODE 1 = sensor view, MODE 2 = follow the line
const byte MODE = 2;

// ---- pins (left to right: far-left, left, center, right, far-right) ----
const byte PIN_FL = 2, PIN_L = 12, PIN_C = 4, PIN_R = 11, PIN_FR = 3;
const byte ENA = 6, IN1 = 7, IN2 = 8;     // RIGHT motor
const byte ENB = 5, IN3 = 9, IN4 = 10;    // LEFT motor

// ---- switches (change only if something is backwards) ----
const bool LINE_IS_HIGH = true;    // false if sensors read the opposite way
const bool SWAP_SIDES   = false;   // true if left and right sensors are swapped
const bool INVERT_LEFT  = false;   // true if the left wheel spins backwards
const bool INVERT_RIGHT = false;   // true if the right wheel spins backwards
const bool DEBUG        = false;   // true = print values in MODE 2

// ---- speeds (0-255) ----
const int BASE_SPEED   = 200;  // cruising speed on straight line
const int MAX_SPEED    = 230;  // no wheel goes above this (forward or backward)
const int START_SPEED  = 150;  // soft start: begins here, then climbs to BASE
const int SLOW_PER_ERR = 10;   // slow down this much per unit of error (curves)
const int SEARCH_SPEED = 130;  // spin speed when the line is lost
const int TEST_SPEED   = 150;

// ---- line lost behaviour (real milliseconds) ----
const unsigned long HOLD_MS   = 150;   // ignore short dropouts (bumps): keep last speeds
const unsigned long SEARCH_MS = 2000;  // then search this long before stopping

// ---- PID gains (TUNE THESE) ----
float Kp = 30.0;   // how hard to steer
float Ki = 0.0;    // keep 0 at first
float Kd = 15.0;   // damps the wobble

const float I_DECAY = 0.98;
const float D_DECAY = 0.90;
const float I_LIMIT = 100.0;

// The PWM trick in setup() makes delay()/millis()/micros() run 8x too fast.
// TIMER_SCALE fixes our timing. Do not use plain delay() in this sketch.
const unsigned long TIMER_SCALE = 8;
const unsigned long LOOP_US = 5000UL * TIMER_SCALE;   // one PID step = 5 ms real time

const byte pins[5] = {PIN_FL, PIN_L, PIN_C, PIN_R, PIN_FR};
bool s[5];                       // s[0]=far-left ... s[4]=far-right (true = sees black)

float integral = 0;
float dTerm = 0;
float lastError = 0;
int lastSide = 0;                // -1 = line was on left, +1 = on right
int lastL = 0, lastR = 0;        // last wheel speeds sent
bool lost = false;
unsigned long lostSince = 0;
unsigned long lastLoop = 0;
unsigned long lastPrint = 0;
int baseNow = START_SPEED;
byte printCount = 0;

void realDelay(unsigned long ms) {
  delay(ms * TIMER_SCALE);
}

void drive(byte en, byte inA, byte inB, int spd, bool invert) {
  if (invert) spd = -spd;
  spd = constrain(spd, -255, 255);
  if (spd > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else if (spd < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW); }
  analogWrite(en, abs(spd));
}

void move(int leftSpd, int rightSpd) {
  lastL = leftSpd; lastR = rightSpd;
  drive(ENB, IN3, IN4, leftSpd,  INVERT_LEFT);
  drive(ENA, IN1, IN2, rightSpd, INVERT_RIGHT);
}

void stopRobot() {
  move(0, 0);
  integral = 0; dTerm = 0; lastError = 0;
  baseNow = START_SPEED;
}

bool isBlack(byte pin) {
  bool v = digitalRead(pin);
  return LINE_IS_HIGH ? v : !v;
}

void readSensors() {
  for (byte i = 0; i < 5; i++) {
    byte idx = SWAP_SIDES ? (4 - i) : i;
    s[i] = isBlack(pins[idx]);
  }
}

void motorTest() {
  Serial.println(F("LEFT wheel forward"));  move(TEST_SPEED, 0);            realDelay(1500); move(0, 0); realDelay(800);
  Serial.println(F("RIGHT wheel forward")); move(0, TEST_SPEED);            realDelay(1500); move(0, 0); realDelay(800);
  Serial.println(F("BOTH forward"));        move(TEST_SPEED, TEST_SPEED);   realDelay(1500); move(0, 0); realDelay(800);
  Serial.println(F("BOTH backward"));       move(-TEST_SPEED, -TEST_SPEED); realDelay(1500); move(0, 0); realDelay(800);
  Serial.println(F("---- test finished ----"));
}

void sensorView() {
  if ((millis() - lastPrint) < 200UL * TIMER_SCALE) return;
  lastPrint = millis();
  readSensors();
  for (byte i = 0; i < 5; i++) Serial.print(s[i] ? 'X' : '.');
  Serial.println(F("   (X = sees black)  FAR-LEFT LEFT CENTER RIGHT FAR-RIGHT"));
}

void followLine() {
  // run one PID step every 5 ms
  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  lastLoop = now;

  readSensors();
  bool fl = s[0], l = s[1], c = s[2], r = s[3], fr = s[4];
  int count = fl + l + c + r + fr;
  digitalWrite(13, count > 0);

  // all 5 black = lifted in the air -> STOP
  if (count == 5) {
    lost = false; lastSide = 0;
    stopRobot();
    return;
  }

  // no sensor sees black
  if (count == 0) {
    if (!lost) { lost = true; lostSince = millis(); }
    unsigned long lostFor = (millis() - lostSince) / TIMER_SCALE;

    if (lostFor < HOLD_MS) {
      move(lastL, lastR);                       // short dropout (bump): keep going
    } else if (lostFor < HOLD_MS + SEARCH_MS) {
      if (lastSide > 0)      move(SEARCH_SPEED, -SEARCH_SPEED);   // spin right
      else if (lastSide < 0) move(-SEARCH_SPEED, SEARCH_SPEED);   // spin left
      else                   move(lastL, lastR);                  // no side known: keep going
    } else {
      stopRobot();
    }
    return;
  }
  lost = false;

  // position of the line: -4 (far left) ... 0 (center) ... +4 (far right)
  int sum = -4 * fl - 2 * l + 2 * r + 4 * fr;
  float error = (float)sum / count;

  if (error < 0)      lastSide = -1;
  else if (error > 0) lastSide = 1;

  // PID
  integral = integral * I_DECAY + error;
  integral = constrain(integral, -I_LIMIT, I_LIMIT);
  dTerm = dTerm * D_DECAY + (error - lastError);
  lastError = error;

  float correction = Kp * error + Ki * integral + Kd * dTerm;

  // soft start: speed climbs from START_SPEED to BASE_SPEED
  if (baseNow < BASE_SPEED) baseNow++;

  // slow down on big errors (sharp curves)
  int speedNow = baseNow - (int)(SLOW_PER_ERR * abs(error));

  // inside wheel is allowed to go backwards for sharp turns
  int leftSpeed  = constrain((int)(speedNow + correction), -MAX_SPEED, MAX_SPEED);
  int rightSpeed = constrain((int)(speedNow - correction), -MAX_SPEED, MAX_SPEED);

  move(leftSpeed, rightSpeed);

  if (DEBUG && ++printCount >= 10) {
    printCount = 0;
    for (byte i = 0; i < 5; i++) Serial.print(s[i] ? 'X' : '.');
    Serial.print("  err "); Serial.print(error);
    Serial.print("  corr "); Serial.print(correction);
    Serial.print("  L "); Serial.print(leftSpeed);
    Serial.print("  R "); Serial.println(rightSpeed);
  }
}

void setup() {
  // Faster PWM on pins 5 and 6 so TT motors run smoothly at low speed
  TCCR0B = (TCCR0B & B11111000) | B00000010;

  byte outs[6] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (byte i = 0; i < 6; i++) pinMode(outs[i], OUTPUT);
  for (byte i = 0; i < 5; i++) pinMode(pins[i], INPUT);
  pinMode(13, OUTPUT);
  move(0, 0);
  Serial.begin(9600);
  Serial.print(F("MODE ")); Serial.println(MODE);
  realDelay(2000);   // 2 seconds to place the robot on the track
}

void loop() {
  if (MODE == 0)      { motorTest(); realDelay(3000); }
  else if (MODE == 1) sensorView();
  else                followLine();
}
