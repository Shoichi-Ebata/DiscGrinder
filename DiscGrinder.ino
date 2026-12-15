// XIAO RP2040: ESC制御 + RPM計測 + ロック検知 統合スケッチ
// 操作仕様: 案3（安全最優先型：長押し1.0秒ON / 短押し速度ループ / 長押し0.8秒即OFF）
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
const int PULSE_START_MIN = 1180;  // 始動時に一気に飛ばす最小パルス幅（不感帯スキップ）
const int PULSE_LOW = 1263;
const int PULSE_MED = 1630;
const int PULSE_HIGH = 2000;

// ---------- スムージング（加減速）設定 ----------
const uint32_t RAMP_INTERVAL_MS = 20;  // ESC更新周期 (20ms = 50Hz)
const int PULSE_STEP_US = 10;          // 通常時の変化量 (弱↔中↔強、減速)
const int PULSE_STEP_LOW_US = 18;      // 停止→弱の加速時専用の変化量

// ---------- ボタン操作・長押し判定パラメータ ----------
const uint32_t DEBOUNCE_MS = 30;         // チャタリング除去時間
const uint32_t LONG_PRESS_ON_MS = 1000;  // 停止中：始動に必要な長押し時間 (1.0秒)
const uint32_t LONG_PRESS_OFF_MS = 800;  // 運転中：停止に必要な長押し時間 (0.8秒)

// ---------- 計測・検知パラメータ ----------
const uint32_t MIN_PULSE_US = 2000;     // これより短い間隔のパルスは無視（チャタリング対策）
const uint32_t SPINUP_GRACE_MS = 2000;  // 始動直後のロック検知猶予時間
const uint32_t RUN_STALL_MS = 250;      // 回転中、この時間パルスが来なければロック
const uint32_t MAX_PERIOD_US = 150000;  // 1回転が150ms超（約400RPM未満）ならロック
const uint32_t REPORT_MS = 500;         // RPM算出・表示の周期

Servo esc;

// 状態管理: 0=停止, 1=弱, 2=中, 3=強
int stepState = 0;
bool stallLatched = false;  // ロック停止中
uint32_t stateChangedMs = 0;

// ボタン管理（ノンブロッキング）
bool swStableState = HIGH;
bool swLastRawState = HIGH;
uint32_t swLastDebounceMs = 0;
uint32_t swPressStartMs = 0;
bool isPressing = false;
bool longPressHandled = false;  // 長押し確定後の離し誤爆防止フラグ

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
    // 停止状態からの始動時は、回らない不感帯(1000〜1180)を一気にスキップ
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
    int step = (targetPulse == PULSE_LOW) ? PULSE_STEP_LOW_US : PULSE_STEP_US;
    currentPulse += step;
    if (currentPulse > targetPulse) currentPulse = targetPulse;
  } else {
    currentPulse -= PULSE_STEP_US;
    if (currentPulse < targetPulse) currentPulse = targetPulse;
  }
  esc.writeMicroseconds(currentPulse);
}

// ---------- ボタン入力処理（長押しON / 短押し切替 / 長押し即OFF） ----------
void handleButton(uint32_t now) {
  bool rawState = digitalRead(SW_PIN);

  // チャタリング除去
  if (rawState != swLastRawState) {
    swLastDebounceMs = now;
  }
  swLastRawState = rawState;

  if ((now - swLastDebounceMs) < DEBOUNCE_MS) {
    return;
  }

  // 状態変化の検出（エッジ判定）
  if (rawState != swStableState) {
    swStableState = rawState;

    if (swStableState == LOW) {
      // 【押下開始】
      isPressing = true;
      swPressStartMs = now;
      longPressHandled = false;
    } else {
      // 【ボタンを離した】
      isPressing = false;

      // 長押しが既に成立していた場合は、離した時の短押し処理をスキップ
      if (!longPressHandled) {
        if (stallLatched) {
          // ロック異常中：短押しで安全に解除（停止状態へ戻る）
          stallLatched = false;
          stepState = 0;
          applyStateChange(true);
        } else if (stepState > 0) {
          // 運転中：短押しで速度ループ (1:弱 → 2:中 → 3:強 → 1:弱)
          stepState = (stepState % 3) + 1;
          applyStateChange(false);
        }
        // ※停止中(stepState == 0)の短押しは無視（誤作動防止）
      }
    }
  }

  // 【長押し継続中の判定】（押したまま規定時間に達した瞬間に発火）
  if (isPressing && !longPressHandled && !stallLatched) {
    uint32_t pressDuration = now - swPressStartMs;

    if (stepState == 0 && pressDuration >= LONG_PRESS_ON_MS) {
      // 停止中に1.0秒長押し ➔ 「弱」で始動
      longPressHandled = true;
      stepState = 1;
      applyStateChange(false);  // ソフトスタート有効
    } else if (stepState > 0 && pressDuration >= LONG_PRESS_OFF_MS) {
      // 運転中に0.8秒長押し ➔ 「停止」へ即移行
      longPressHandled = true;
      stepState = 0;
      applyStateChange(true);  // 安全のため即時停止
    }
  }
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

  // 起動時ESC初期化待機＆赤LED点滅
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

  // --- スイッチ入力（案3ロジック） ---
  handleButton(now);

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
    // ロック異常：赤高速点滅
    if ((now / 150) % 2 == 0) setColor(255, 0, 0);
    else setColor(0, 0, 0);
  } else if (isPressing && !longPressHandled) {
    // 長押し受付中フィードバック（白点灯で操作中を通知）
    setColor(255, 255, 255);
  } else {
    switch (stepState) {
      case 0:
        // 停止待機：緑点灯
        setColor(0, 255, 0);
        break;
      case 1:
        // 弱：青 1回点滅
        if ((now % 1000) < 100) setColor(0, 0, 255);
        else setColor(0, 0, 0);
        break;
      case 2:
        // 中：青 2回点滅
        {
          uint32_t t = now % 1000;
          if (t < 80 || (t >= 160 && t < 240)) setColor(0, 0, 255);
          else setColor(0, 0, 0);
          break;
        }
      case 3:
        // 強：青 常時点灯
        setColor(0, 0, 255);
        break;
    }
  }

  delay(2);
}
