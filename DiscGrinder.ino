// XIAO RP2040: ESC制御 + RPM計測 + ロック検知 統合スケッチ（個別3色LED版・輝度調整対応・ソフトスタート/ストップ対応）
// モーター: 2204 / 260KV, DC12V-1A
// センサ  : LBR-127HLD（受光側 3.3V-6kΩ-P分岐、テープ通過でLOW）

#include "Servo.h"

// ---------- ピン ----------
const int ESC_PIN = 26;     // GPIO26 ➔ ESC信号線
const int SW_PIN = 27;      // GPIO27 ➔ タクトスイッチ
const int SENSOR_PIN = 28;  // GPIO28 ➔ LBR-127HLD 受光出力

// 個別LEDピン (GPIO番号指定)
const int LED_RED_PIN = 29;   // GPIO29 (D3) ➔ 赤LED
const int LED_BLUE_PIN = 6;   // GPIO6  (D4) ➔ 青LED
const int LED_GREEN_PIN = 7;  // GPIO7  (D5) ➔ 緑LED

// ---------- LED明るさ設定 ----------
const uint8_t LED_BRIGHTNESS = 64;  // 最大輝度 (0:消灯 〜 255:最大)

// ---------- ESC パルス幅 (us) ----------
const int PULSE_OFF = 1000;
const int PULSE_START_MIN = 1180;  // ★追加: 始動時に一気に飛ばす最小パルス幅（不感帯スキップ）
const int PULSE_LOW = 1263;
const int PULSE_MED = 1630;
const int PULSE_HIGH = 2000;

// ---------- スムージング（加減速）設定 ----------
const uint32_t RAMP_INTERVAL_MS = 20;  // ESC更新周期 (20ms = 50Hz)
const int PULSE_STEP_US = 10;          // 通常時の変化量 (弱↔中↔強、減速)
const int PULSE_STEP_LOW_US = 18;      // ★追加: 停止→弱の加速時専用の変化量（少し強めに立ち上げる）

// ---------- 計測・検知パラメータ ----------
const uint32_t MIN_PULSE_US = 2000;     // これより短い間隔のパルスは無視（チャタリング対策）
const uint32_t SPINUP_GRACE_MS = 2000;  // ★変更: 立ち上がりが早くなったので猶予を短縮 (2500→2000)
const uint32_t RUN_STALL_MS = 250;      // 回転中、この時間パルスが来なければロック
const uint32_t MAX_PERIOD_US = 150000;  // 1回転が150ms超（約400RPM未満）ならロック（ガクガク対策）
const uint32_t REPORT_MS = 500;         // RPM算出・表示の周期

Servo esc;

// 状態管理: 0=停止, 1=弱, 2=中, 3=強
int stepState = 0;
bool lastSwState = HIGH;
bool stallLatched = false;  // ロック停止中（ボタンで再開）
uint32_t stateChangedMs = 0;

// ESCパルス管理
int currentPulse = PULSE_OFF;
int targetPulse = PULSE_OFF;
uint32_t lastRampMs = 0;

// ISRで更新する変数
volatile uint32_t pulseCnt = 0;
volatile uint32_t firstUs = 0;
volatile uint32_t lastUs = 0;
volatile uint32_t lastPeriodUs = 0;
volatile uint32_t lastPulseMs = 0;

uint32_t lastReportMs = 0;
float rpm = 0;

// ---------- LED ----------
uint32_t lastColor = 0xFFFFFFFF;
void setColor(byte r, byte g, byte b) {
  uint32_t c = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (c == lastColor) return;
  lastColor = c;

  analogWrite(LED_RED_PIN, (r * LED_BRIGHTNESS) / 255);
  analogWrite(LED_GREEN_PIN, (g * LED_BRIGHTNESS * 0.5) / 255);
  analogWrite(LED_BLUE_PIN, (b * LED_BRIGHTNESS) / 255);
}

// ---------- センサ割り込み ----------
void sensorIsr() {
  uint32_t now = micros();
  uint32_t period = now - lastUs;
  if (period < MIN_PULSE_US) return;
  lastPeriodUs = period;
  lastUs = now;
  if (pulseCnt == 0) firstUs = now;
  pulseCnt++;
  lastPulseMs = millis();
}

// ---------- RPM算出（パルス間隔ベース） ----------
void updateRpm() {
  noInterrupts();
  uint32_t cnt = pulseCnt;
  uint32_t t0 = firstUs;
  uint32_t t1 = lastUs;
  uint32_t lp = lastPulseMs;
  pulseCnt = 0;
  interrupts();

  if (cnt >= 2 && t1 != t0) {
    rpm = (float)(cnt - 1) * 60000000.0f / (float)(t1 - t0);
  } else if (millis() - lp > RUN_STALL_MS) {
    rpm = 0;
  }
}

// ---------- ロック判定 ----------
bool isStalled() {
  if (stepState == 0) return false;
  if (millis() - stateChangedMs < SPINUP_GRACE_MS) return false;
  noInterrupts();
  uint32_t lp = lastPulseMs;
  uint32_t period = lastPeriodUs;
  interrupts();
  if (millis() - lp > RUN_STALL_MS) return true;
  if (period > MAX_PERIOD_US) return true;
  return false;
}

// ---------- 目標パルス幅の設定 ----------
void applyStateChange(bool immediate = false) {
  switch (stepState) {
    case 0: targetPulse = PULSE_OFF; break;
    case 1: targetPulse = PULSE_LOW; break;
    case 2: targetPulse = PULSE_MED; break;
    case 3: targetPulse = PULSE_HIGH; break;
  }
  stateChangedMs = millis();

  if (immediate) {
    currentPulse = targetPulse;
    esc.writeMicroseconds(currentPulse);
  } else if (currentPulse < PULSE_START_MIN && targetPulse > PULSE_OFF) {
    // ★追加: 停止状態からの始動時は、回らない不感帯(1000〜1180)を一気にスキップ
    currentPulse = PULSE_START_MIN;
    esc.writeMicroseconds(currentPulse);
  }
}

// ---------- パルス幅を滑らかに追従させる ----------
void updateEscRamp(uint32_t now) {
  if (now - lastRampMs < RAMP_INTERVAL_MS) return;
  lastRampMs = now;

  if (currentPulse == targetPulse) return;

  if (currentPulse < targetPulse) {
    // ★変更: 目標が「弱」のときだけ専用ステップ幅を使う
    int step = (targetPulse == PULSE_LOW) ? PULSE_STEP_LOW_US : PULSE_STEP_US;
    currentPulse += step;
    if (currentPulse > targetPulse) currentPulse = targetPulse;
  } else {
    currentPulse -= PULSE_STEP_US;
    if (currentPulse < targetPulse) currentPulse = targetPulse;
  }
  esc.writeMicroseconds(currentPulse);
}

void setup() {
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_BLUE_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  setColor(0, 0, 0);

  pinMode(SW_PIN, INPUT_PULLUP);
  pinMode(SENSOR_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), sensorIsr, FALLING);

  esc.attach(ESC_PIN, 900, 2000);

  for (int i = 0; i < 4; i++) {
    setColor(255, 0, 0);
    esc.writeMicroseconds(PULSE_OFF);
    delay(250);
    setColor(0, 0, 0);
    delay(250);
  }

  lastPulseMs = millis();
  applyStateChange(true);
}

void loop() {
  uint32_t now = millis();

  // --- スイッチ入力 ---
  bool currentSwState = digitalRead(SW_PIN);
  if (lastSwState == HIGH && currentSwState == LOW) {
    if (stallLatched) {
      stallLatched = false;
      stepState = 0;
    } else {
      stepState = (stepState + 1) % 4;
    }
    applyStateChange(false);
    delay(50);
  }
  lastSwState = currentSwState;

  // --- ロック検知：ESC停止を最優先し、即座に赤表示 ---
  if (!stallLatched && isStalled()) {
    stepState = 0;
    applyStateChange(true);
    stallLatched = true;
    setColor(255, 0, 0);
  }

  // --- ESC出力のスムージング更新 ---
  updateEscRamp(now);

  // --- RPM算出・表示 ---
  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    updateRpm();
  }

  // --- LEDアニメーション ---
  if (stallLatched) {
    if ((now / 150) % 2 == 0) setColor(255, 0, 0);
    else setColor(0, 0, 0);
  } else {
    switch (stepState) {
      case 0:
        setColor(0, 255, 0);
        break;
      case 1:
        if ((now % 1000) < 100) setColor(0, 0, 255);
        else setColor(0, 0, 0);
        break;
      case 2:
        {
          uint32_t t = now % 1000;
          if (t < 80 || (t >= 160 && t < 240)) setColor(0, 0, 255);
          else setColor(0, 0, 0);
          break;
        }
      case 3:
        setColor(0, 0, 255);
        break;
    }
  }

  delay(5);
}
