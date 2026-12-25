#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

// =========================================================================
// KART SECIMI: Pico 2 W / Pico W icin 1, Bluetooth olmayan duz Pico icin 0
// Arduino IDE -> Tools -> IP/Bluetooth Stack -> "IPv4 + Bluetooth" secin!
// (arduino-pico 6.0.0 FQBN: rp2040:rp2040:rpipico2w:ipbtstack=ipv4btcble)
// =========================================================================
#define USE_BLE 1

#if USE_BLE
  #include <BTstackLib.h>
  #include <btstack.h>
  #if __has_include(<BluetoothLock.h>)
    #include <BluetoothLock.h>
    #define HAS_BT_LOCK 1
  #else
    #define HAS_BT_LOCK 0
  #endif
#endif

// =========================================================================
// 1. DONANIM PINLERI VE SABITLER
// =========================================================================
#define PIN_BUZZER        8
#define PIN_STATUS_LED    13
#define EEPROM_MAGIC      0x4D545395 // V5 Saf BLE + USB (config yapisi korundu)

// Nordic UART Service (NUS) Standart UUID'leri
#define NUS_SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_CHAR_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E" // Telefon/PC -> Pico (Write)
#define NUS_TX_CHAR_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" // Pico -> Telefon/PC (Notify)

#define CHAR_ID_RX 1
#define CHAR_ID_TX 2

// =========================================================================
// 2. FILTRE MOTORU (MEDYAN + KALMAN)
// =========================================================================
template <size_t N>
class RunningMedian {
public:
  void add(float val) {
    buf[idx] = val;
    idx = (idx + 1) % N;
    if (count < N) count++;
  }
  float getMedian() {
    if (count == 0) return 0.0f;
    float temp[N];
    for (size_t i = 0; i < count; i++) temp[i] = buf[i];
    for (size_t i = 1; i < count; i++) {
      float key = temp[i];
      int j = (int)i - 1;
      while (j >= 0 && temp[j] > key) {
        temp[j + 1] = temp[j];
        j--;
      }
      temp[j + 1] = key;
    }
    return temp[count / 2];
  }
  void reset() { idx = 0; count = 0; }
private:
  float buf[N] = {0};
  size_t idx = 0;
  size_t count = 0;
};

class KalmanFilter {
public:
  KalmanFilter(float r, float q) : _r(r), _q(q), _x(0), _p(1), _k(0) {}
  float update(float m) {
    _p += _q;
    _k = _p / (_p + _r);
    _x += _k * (m - _x);
    _p *= (1.0f - _k);
    return _x;
  }
  void reset(float val = 0.0f) { _x = val; _p = 1.0f; }
private:
  float _r, _q, _x, _p, _k;
};

RunningMedian<5> medThrust;
RunningMedian<5> medVolt;
RunningMedian<5> medCurr;

KalmanFilter kfVolt(0.15f, 0.010f);
KalmanFilter kfCurr(0.06f, 0.020f);
KalmanFilter kfThrust(3.00f, 0.250f);

// =========================================================================
// 3. CORE 0 BUZZER & LED MOTORU
// =========================================================================
struct Note { uint16_t freq; uint16_t dur; };
const Note marioMelody[] = { {659,100},{0,30},{659,100},{0,100},{659,100},{0,100},{523,100},{0,30},{659,100},{0,100},{784,150},{0,200},{392,180},{0,50} };
const Note beepDone[]    = { {1800,100}, {0,80}, {2400,150}, {0,50} };
const Note beepAlert[]   = { {2600,80}, {0,40}, {2600,80}, {0,40}, {2600,120}, {0,50} };

const Note* activeTrack = nullptr;
int trackLen = 0, trackIdx = 0;
unsigned long noteTimer = 0;

volatile int  buzzerReq = 0;
volatile bool failsafeTriggered = false;
volatile bool isTestRunning = false;
volatile bool isManualMode = false;
volatile bool core0Ready = false;

volatile bool eepromSaveReq = false;
unsigned long eepromSaveTimer = 0;
volatile bool pauseCore1 = false;
volatile bool core1PausedAck = false;

void triggerBuzzer(int type) {
  buzzerReq = type;
}

void updateBuzzer() {
  if (buzzerReq != 0) {
    int req = buzzerReq;
    buzzerReq = 0;
    if (req == 1) { activeTrack = marioMelody; trackLen = sizeof(marioMelody) / sizeof(Note); }
    else if (req == 2) { activeTrack = beepDone; trackLen = sizeof(beepDone) / sizeof(Note); }
    else if (req == 3) { activeTrack = beepAlert; trackLen = sizeof(beepAlert) / sizeof(Note); }
    trackIdx = 0;
    noteTimer = 0;
  }

  if (!activeTrack) return;
  if (millis() >= noteTimer) {
    if (trackIdx >= trackLen) {
      noTone(PIN_BUZZER);
      activeTrack = nullptr;
      return;
    }
    Note n = activeTrack[trackIdx++];
    if (n.freq > 0) tone(PIN_BUZZER, n.freq, n.dur);
    else noTone(PIN_BUZZER);
    noteTimer = millis() + n.dur;
  }
}

void updateLed() {
  static unsigned long lastLedUpdate = 0;
  static int patternIdx = 0;
  static int lastState = -1;
  unsigned long now = millis();

  int currentState = failsafeTriggered ? 2 : ((isTestRunning || isManualMode) ? 1 : 0);

  if (currentState != lastState) {
    lastState = currentState;
    patternIdx = 0;
    lastLedUpdate = now;
    digitalWrite(PIN_STATUS_LED, (currentState == 1) ? HIGH : LOW);
  }

  if (currentState == 2) {
    static const uint16_t sos[] = {
      150,150, 150,150, 150,400,
      400,150, 400,150, 400,400,
      150,150, 150,150, 150,1500
    };
    if (now - lastLedUpdate >= sos[patternIdx]) {
      lastLedUpdate = now;
      patternIdx = (patternIdx + 1) % 18;
      digitalWrite(PIN_STATUS_LED, (patternIdx % 2 == 0) ? HIGH : LOW);
    }
  } else if (currentState == 0) {
    static const uint16_t hb[] = { 60, 140, 60, 1500 };
    if (now - lastLedUpdate >= hb[patternIdx]) {
      lastLedUpdate = now;
      patternIdx = (patternIdx + 1) % 4;
      digitalWrite(PIN_STATUS_LED, (patternIdx % 2 == 0) ? HIGH : LOW);
    }
  }
}

// =========================================================================
// 4. HAFIZA & VERI YAPILARI (EEPROM)
// =========================================================================
struct Config {
  uint32_t magic;
  long  hx_offset;
  float hx_scale;
  float bat_mult;
  float curr_mult;
  float curr_zero_v;
  int   esc_pin;
  int   esc_type;
  int   hx_sck;
  int   hx_dout;
  int   pin_volt;
  int   pin_curr;
  float max_curr;
  float max_thrust;
  float min_volt;
  int   ramp_speed;
  bool  snd_mario;
  bool  snd_beeps;
  char  master_pin[8];
  char  device_name[20]; // BLE Cihaz Adi (Web Bluetooth filtresi icin "Dyno" ile baslamali)
} cfg;

struct TestParams {
  char testName[32] = "Motor Testi";
  int startPwm = 1500, stopPwm = 1900, step = 20, delayMs = 500;
  int settlePauseMs = 3000;
  bool autoZero = true;
} testParams;

#define MAX_TESTS 5
#define MAX_STEPS 250
struct StepRecord { uint16_t pwm; float v, a, w, g, eff; bool isRev; };
struct TestSession {
  int id;
  char name[32];
  int stepCount;
  float peakThrust, peakCurrent, startVolt, minVolt;
  StepRecord steps[MAX_STEPS];
};

TestSession testHistory[MAX_TESTS];
int testHistoryCount = 0, activeTestIndex = -1, nextTestId = 1;

volatile float curV = 0, curA = 0, curG = 0, curW = 0, curEff = 0;
volatile float totalMah = 0, totalWh = 0;
volatile bool  isReverseThrust = false;
volatile bool  eStopReq = false;
volatile bool  hwReinitReq = false;
volatile bool  autoTareReq = false;
volatile bool  autoZeroPending = false;

volatile int   currentPwm = 1500;
volatile int   targetManualPwm = 1500;

volatile unsigned long lastHeartbeat = 0;
volatile unsigned long lastHx711Read = 0;
volatile long liveRawHX = 0;
volatile long liveNetHX = 0;
volatile bool hx711_connected = false;
volatile float liveAdcVoltages[3] = {0.0f, 0.0f, 0.0f};

bool serialStreamMode = false;

static bool isValidEscPin(int pin) {
  return (pin == 2 || pin == 3 || pin == 12 || pin == 26);
}

static bool isValidAdcPin(int pin) {
  return (pin >= 26 && pin <= 28);
}

// =========================================================================
// 5. BLE UART (NUS) TAM DUBLEKS KUYRUK & GERI CAGIRMALAR
// =========================================================================
#if USE_BLE
#define BLE_RX_RING_SIZE 1024
#define BLE_TX_MAX_BUF   32768
#define BLE_STATUS_SKIP_THRESHOLD 512

volatile bool     bleEnabled = true;
volatile bool     bleConnected = false;
volatile bool     bleNotifyEnabled = true; // BTstackLib CCCD'yi iceride islerse de calissin diye varsayilan acik
volatile bool     bleAdvRestartReq = false;
volatile uint16_t bleConHandle = 0;
uint16_t          bleRxValueHandle = 0;
uint16_t          bleTxValueHandle = 0;

// Gecikmesiz RX Halka Tamponu (BTstack -> Core 0 Loop)
volatile uint8_t  bleRxRing[BLE_RX_RING_SIZE];
volatile uint16_t bleRxHead = 0;
volatile uint16_t bleRxTail = 0;

// Parcali (Chunked) TX Gonderim Tamponu
String bleTxBuf = "";
size_t bleTxPos = 0;
unsigned long lastBleChunkMs = 0;

void queueBleTx(const String &msg, bool isStatusReply) {
  if (!bleConnected || !bleNotifyEnabled) return;
  if (bleTxPos > 0 && bleTxPos >= bleTxBuf.length()) {
    bleTxBuf = "";
    bleTxPos = 0;
  }
  size_t pending = (bleTxBuf.length() > bleTxPos) ? (bleTxBuf.length() - bleTxPos) : 0;
  // Uzun rapor/gecmis aktarimi surerken periyodik status yanitlari kuyrugu sisirmesin
  if (isStatusReply && pending > BLE_STATUS_SKIP_THRESHOLD) {
    return;
  }
  // Bekleyen tampon ust siniri asarsa eski kismi atip bellegi koru
  if (pending + msg.length() > BLE_TX_MAX_BUF) {
    if (isStatusReply) return;
    bleTxBuf = "";
    bleTxPos = 0;
  }
  // Okunmus oneki temizle ki String += ile gereksiz kopya buyumesin
  if (bleTxPos > 1024) {
    bleTxBuf.remove(0, bleTxPos);
    bleTxPos = 0;
  }
  bleTxBuf += msg;
}

void pumpBleTx() {
  if (!bleConnected || !bleNotifyEnabled || bleTxPos >= bleTxBuf.length()) return;
  if (millis() - lastBleChunkMs < 6) return;

  bool sent = false;
  size_t chunkLen = 0;
  {
#if HAS_BT_LOCK
    BluetoothLock lock;
#endif
    if (!bleConnected) return;
    if (!att_server_can_send_packet_now(bleConHandle)) return;

    uint16_t mtu = att_server_get_mtu(bleConHandle);
    size_t maxPayload = (mtu > 23) ? (size_t)(mtu - 3) : 20;
    if (maxPayload > 244) maxPayload = 244;

    size_t remaining = bleTxBuf.length() - bleTxPos;
    chunkLen = (remaining < maxPayload) ? remaining : maxPayload;

    int err = att_server_notify(
      bleConHandle,
      bleTxValueHandle,
      (const uint8_t *)(bleTxBuf.c_str() + bleTxPos),
      (uint16_t)chunkLen
    );
    sent = (err == 0);
  }

  if (sent) {
    bleTxPos += chunkLen;
    lastBleChunkMs = millis();
    if (bleTxPos >= bleTxBuf.length()) {
      bleTxBuf = "";
      bleTxPos = 0;
    }
  }
}

void bleConnectedCallback(BLEStatus status, BLEDevice *device) {
  if (status == BLE_STATUS_OK && device) {
    bleConnected = true;
    bleNotifyEnabled = true;
    bleConHandle = device->getHandle();
    bleRxHead = 0;
    bleRxTail = 0;
    bleTxBuf = "";
    bleTxPos = 0;
    lastHeartbeat = millis();
  }
}

void bleDisconnectedCallback(BLEDevice *device) {
  (void)device;
  bleConnected = false;
  bleNotifyEnabled = true;
  bleConHandle = 0;
  bleRxHead = 0;
  bleRxTail = 0;
  bleTxBuf = "";
  bleTxPos = 0;

  // ANLIK KOPMA KORUMASI: Motor donuyorsa Bluetooth koptugu an motoru durdur!
  if (isTestRunning || isManualMode) {
    eStopReq = true;
    failsafeTriggered = true;
    if (cfg.snd_beeps) triggerBuzzer(3);
  }
  if (bleEnabled) {
    bleAdvRestartReq = true;
  }
}

uint16_t bleReadCallback(uint16_t characteristic_id, uint8_t *buffer, uint16_t buffer_size) {
  (void)characteristic_id;
  (void)buffer;
  (void)buffer_size;
  return 0;
}

int bleWriteCallback(uint16_t handle, uint8_t *buffer, uint16_t buffer_size) {
  if (!buffer || buffer_size == 0) return 0;

  // BTstackLib CCCD yazma olayini iletirse bildirim aboneligini guncelle
  if (bleTxValueHandle != 0 && handle == (uint16_t)(bleTxValueHandle + 1) && buffer_size >= 2) {
    uint16_t cccd = (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8);
    bleNotifyEnabled = ((cccd & 0x0001) != 0);
    return 0;
  }

  // KRITIK DUZELTME: BTstackLib, CHAR_ID_RX yerine gercek ATT value handle'i (bleRxValueHandle) gecirir.
  // Eski BTstackLib varyantlariyla uyum icin handle == CHAR_ID_RX yalnizca bleRxValueHandle henuz 0 ise degil,
  // dogrudan bleRxValueHandle ile eslesir.
  if (bleRxValueHandle != 0 && (handle == bleRxValueHandle || handle == CHAR_ID_RX)) {
    for (uint16_t i = 0; i < buffer_size; i++) {
      uint16_t nextHead = (bleRxHead + 1) % BLE_RX_RING_SIZE;
      if (nextHead != bleRxTail) {
        bleRxRing[bleRxHead] = buffer[i];
        bleRxHead = nextHead;
      }
    }
  }
  return 0;
}

void setBleState(bool enable) {
  bleEnabled = enable;
  bleAdvRestartReq = false;
#if HAS_BT_LOCK
  BluetoothLock lock;
#endif
  if (enable) {
    if (!bleConnected) BTstack.startAdvertising();
  } else {
    BTstack.stopAdvertising();
  }
}

void serviceBleAdvertising() {
  if (!bleAdvRestartReq) return;
  bleAdvRestartReq = false;
  if (bleEnabled && !bleConnected) {
#if HAS_BT_LOCK
    BluetoothLock lock;
#endif
    BTstack.startAdvertising();
  }
}
#else
void setBleState(bool enable) { (void)enable; }
void serviceBleAdvertising() {}
#endif

int getEscIdlePwm() {
  return (cfg.esc_type == 1) ? 1500 : 1000;
}

// =========================================================================
// 6. DONANIMSAL NATIVE RP2040/RP2350 HARDWARE PWM (Sadece Core 1)
// =========================================================================
int activeHardwarePwmPin = -1;

void initEscHardwarePWM(int pin) {
  if (!isValidEscPin(pin)) pin = 2;

  if (activeHardwarePwmPin >= 0 && activeHardwarePwmPin != pin) {
    uint old_slice = pwm_gpio_to_slice_num(activeHardwarePwmPin);
    pwm_set_enabled(old_slice, false);
    gpio_set_function(activeHardwarePwmPin, GPIO_FUNC_SIO);
    pinMode(activeHardwarePwmPin, INPUT);
  }

  activeHardwarePwmPin = pin;
  gpio_set_function(pin, GPIO_FUNC_PWM);
  uint slice = pwm_gpio_to_slice_num(pin);
  uint chan = pwm_gpio_to_channel(pin);

  float div = (float)clock_get_hz(clk_sys) / 1000000.0f;
  pwm_set_clkdiv(slice, div);
  pwm_set_wrap(slice, 19999);

  int idle = getEscIdlePwm();
  pwm_set_chan_level(slice, chan, idle);
  pwm_set_enabled(slice, true);
}

void writeEscMicroseconds(int pin, int pulse_us) {
  if (!isValidEscPin(pin)) pin = 2;
  if (activeHardwarePwmPin != pin) {
    initEscHardwarePWM(pin);
  }
  pulse_us = constrain(pulse_us, 950, 2050);
  uint slice = pwm_gpio_to_slice_num(pin);
  uint chan = pwm_gpio_to_channel(pin);
  pwm_set_chan_level(slice, chan, pulse_us);
}

// =========================================================================
// 7. HX711 & ADC SENSOR MOTORU
// =========================================================================
bool readHX711Fast(int doutPin, int sckPin, long &outputValue) {
  if (digitalRead(doutPin) == HIGH) return false;

  uint32_t rawData = 0;
  noInterrupts();
  for (int i = 0; i < 24; i++) {
    digitalWrite(sckPin, HIGH);
    delayMicroseconds(2);
    rawData = (rawData << 1) | (digitalRead(doutPin) == HIGH ? 1 : 0);
    digitalWrite(sckPin, LOW);
    delayMicroseconds(2);
  }
  digitalWrite(sckPin, HIGH);
  delayMicroseconds(2);
  digitalWrite(sckPin, LOW);
  interrupts();
  delayMicroseconds(2);

  if (rawData & 0x800000) rawData |= 0xFF000000;
  outputValue = (long)rawData;
  return true;
}

float readDirectAdcClean(int pin) {
  if (!isValidAdcPin(pin)) pin = 26;

  const int SAMPLES = 24;
  int raw[SAMPLES];
  for (int i = 0; i < SAMPLES; i++) {
    raw[i] = analogRead(pin);
  }

  for (int i = 1; i < SAMPLES; i++) {
    int key = raw[i];
    int j = i - 1;
    while (j >= 0 && raw[j] > key) { raw[j + 1] = raw[j]; j--; }
    raw[j + 1] = key;
  }

  uint32_t sum = 0;
  for (int i = 4; i < SAMPLES - 4; i++) {
    sum += raw[i];
  }
  return ((float)sum / 16.0f / 4095.0f) * 3.3f;
}

// Non-blocking otomatik dara/sifir akim durum makinesi (Core 0 BLE/USB'yi bloklamaz)
void serviceAutoZero() {
  static bool active = false;
  static int currSamples = 0;
  static float sumCurrV = 0.0f;
  static int hxSamples = 0;
  static int64_t sumHx = 0;
  static unsigned long startMs = 0;
  static unsigned long lastSampleMs = 0;

  if (autoTareReq) {
    autoTareReq = false;
    active = true;
    currSamples = 0;
    sumCurrV = 0.0f;
    hxSamples = 0;
    sumHx = 0;
    startMs = millis();
    lastSampleMs = 0;
  }

  if (!active) return;

  if (!isTestRunning || eStopReq) {
    active = false;
    autoZeroPending = false;
    __dmb();
    return;
  }

  unsigned long now = millis();
  if (currSamples < 10 && (lastSampleMs == 0 || (now - lastSampleMs >= 15))) {
    lastSampleMs = now;
    sumCurrV += readDirectAdcClean(cfg.pin_curr);
    currSamples++;
  }

  long hxVal = 0;
  if (hxSamples < 5 && readHX711Fast(cfg.hx_dout, cfg.hx_sck, hxVal)) {
    liveRawHX = hxVal;
    lastHx711Read = now;
    hx711_connected = true;
    sumHx += hxVal;
    hxSamples++;
  }

  // En az 10 akim ornegi ve (en az 3 HX ornegi veya 550 ms zaman asimi) tamamlaninca bitir
  bool doneCurr = (currSamples >= 10);
  bool doneHx = (hxSamples >= 3) || ((now - startMs) >= 550);
  if (doneCurr && doneHx) {
    cfg.curr_zero_v = sumCurrV / (float)currSamples;
    // Yalnizca gercekten taze HX711 okumasi alindiysa darayi guncelle
    if (hxSamples > 0) {
      cfg.hx_offset = (long)(sumHx / hxSamples);
      liveNetHX = liveRawHX - cfg.hx_offset;
    }
    medCurr.reset();
    medThrust.reset();
    kfCurr.reset(0.0f);
    kfThrust.reset(0.0f);
    active = false;
    __dmb();
    autoZeroPending = false;
  }
}

void updateSensors() {
  static unsigned long lastUs = micros();
  unsigned long nowUs = micros();
  float dtSec = (nowUs - lastUs) / 1000000.0f;
  lastUs = nowUs;
  if (dtSec <= 0.0f || dtSec > 1.0f) dtSec = 0.01f;

  liveAdcVoltages[0] = readDirectAdcClean(26);
  liveAdcVoltages[1] = readDirectAdcClean(27);
  liveAdcVoltages[2] = readDirectAdcClean(28);

  int vIdx = constrain(cfg.pin_volt - 26, 0, 2);
  int cIdx = constrain(cfg.pin_curr - 26, 0, 2);
  if (vIdx == cIdx) cIdx = (vIdx + 1) % 3;

  // 1. VOLTAJ
  float rawV = liveAdcVoltages[vIdx];
  medVolt.add(rawV);
  curV = kfVolt.update(medVolt.getMedian()) * cfg.bat_mult;
  if (!isfinite(curV) || curV < 0.5f) curV = 0.0f;

  // 2. AKIM
  float rawCurrV = liveAdcVoltages[cIdx];
  float netCurrV = rawCurrV - cfg.curr_zero_v;
  medCurr.add(netCurrV);
  float kfV = kfCurr.update(medCurr.getMedian());
  float calcA = kfV * cfg.curr_mult;

  if (!isfinite(calcA) || calcA < 0.0f) calcA = 0.0f;
  bool isMotorIdle = !isTestRunning && (!isManualMode || abs(currentPwm - getEscIdlePwm()) <= 25);
  if (isMotorIdle && calcA < 0.22f) {
    calcA = 0.0f;
  }
  curA = calcA;

  // 3. ITKI (HX711)
  long newRaw = 0;
  if (readHX711Fast(cfg.hx_dout, cfg.hx_sck, newRaw)) {
    hx711_connected = true;
    lastHx711Read = millis();
    liveRawHX = newRaw;
    liveNetHX = liveRawHX - cfg.hx_offset;

    if (isfinite(cfg.hx_scale) && cfg.hx_scale != 0.0f) {
      float instantG = (float)liveNetHX / cfg.hx_scale;
      medThrust.add(instantG);
      float filteredG = kfThrust.update(medThrust.getMedian());

      if (!isfinite(filteredG)) filteredG = 0.0f;
      isReverseThrust = (filteredG < -3.0f);
      float absG = fabsf(filteredG);
      if (isMotorIdle && absG < 2.5f) absG = 0.0f;
      curG = absG;
    }
  } else {
    if (millis() - lastHx711Read > 600) {
      hx711_connected = false;
    }
  }

  curW = curV * curA;
  curEff = (curW > 1.0f) ? (curG / curW) : 0.0f;

  if (!isMotorIdle && curA > 0.1f) {
    totalMah += (curA * 1000.0f) * (dtSec / 3600.0f);
    totalWh  += curW * (dtSec / 3600.0f);
  }
}

// =========================================================================
// 8. KILITLENMESIZ (ASENKRON) EEPROM YONETIMI
// =========================================================================
void requestSaveEEPROM() {
  if (isTestRunning) return;
  cfg.magic = EEPROM_MAGIC;
  eepromSaveReq = true;
  eepromSaveTimer = millis();
}

bool commitEEPROMNow() {
  if (isTestRunning) return false;
  cfg.magic = EEPROM_MAGIC;

  if (core0Ready) {
    pauseCore1 = true;
    __dmb();
    unsigned long t0 = millis();
    while (!core1PausedAck && (millis() - t0 < 100)) {
      delay(1);
    }
    __dmb();
    if (!core1PausedAck) {
      // Core 1 onaylamadiysa flash yazmaya zorlama; tekrar dene
      pauseCore1 = false;
      __dmb();
      return false;
    }
  }

  EEPROM.put(0, cfg);
  EEPROM.commit();

  if (core0Ready) {
    pauseCore1 = false;
    __dmb();
  }
  return true;
}

void applyHxPins() {
  pinMode(cfg.hx_sck, OUTPUT);
  digitalWrite(cfg.hx_sck, LOW);
  pinMode(cfg.hx_dout, INPUT_PULLUP);
}

bool isValidPinStr(const char* p) {
  int len = strlen(p);
  if (len < 4 || len > 7) return false;
  for (int i = 0; i < len; i++) {
    if (p[i] < '0' || p[i] > '9') return false;
  }
  return true;
}

void loadEEPROM() {
  EEPROM.begin(512);
  EEPROM.get(0, cfg);
  if (cfg.magic != EEPROM_MAGIC) {
    cfg.magic = EEPROM_MAGIC;
    cfg.hx_offset = 0;
    cfg.hx_scale = 215.0f;
    cfg.bat_mult = 15.7f;
    cfg.curr_mult = 13.41f;
    cfg.curr_zero_v = 0.005f;
    cfg.esc_pin = 2;
    cfg.esc_type = 1;
    cfg.hx_sck = 10;
    cfg.hx_dout = 11;
    cfg.pin_volt = 26;
    cfg.pin_curr = 27;
    cfg.max_curr = 95.0f;
    cfg.max_thrust = 19500.0f;
    cfg.min_volt = 0.0f;
    cfg.ramp_speed = 0;
    cfg.snd_mario = true;
    cfg.snd_beeps = true;
    strcpy(cfg.master_pin, "0000");
    strcpy(cfg.device_name, "Dyno-Stand-01");
    commitEEPROMNow();
  }
  if (!isValidEscPin(cfg.esc_pin)) cfg.esc_pin = 2;
  if (cfg.esc_type != 0 && cfg.esc_type != 1) cfg.esc_type = 1;

  if (!isValidAdcPin(cfg.pin_volt)) cfg.pin_volt = 26;
  if (!isValidAdcPin(cfg.pin_curr)) cfg.pin_curr = 27;
  if (cfg.pin_volt == cfg.pin_curr) {
    cfg.pin_volt = 26;
    cfg.pin_curr = 27;
  }
  if (cfg.esc_pin == cfg.pin_volt || cfg.esc_pin == cfg.pin_curr) {
    cfg.esc_pin = 2;
  }

  if (!isfinite(cfg.hx_scale) || cfg.hx_scale == 0.0f) cfg.hx_scale = 215.0f;
  if (!isfinite(cfg.curr_zero_v) || cfg.curr_zero_v < 0.0f || cfg.curr_zero_v > 3.3f) cfg.curr_zero_v = 0.005f;
  if (!isfinite(cfg.curr_mult) || cfg.curr_mult < 0.1f || cfg.curr_mult > 500.0f) cfg.curr_mult = 13.41f;
  if (!isfinite(cfg.bat_mult) || cfg.bat_mult < 0.5f || cfg.bat_mult > 100.0f) cfg.bat_mult = 15.7f;
  if (!isfinite(cfg.max_curr) || cfg.max_curr < 5.0f) cfg.max_curr = 95.0f;
  if (!isfinite(cfg.max_thrust) || cfg.max_thrust < 500.0f) cfg.max_thrust = 19500.0f;
  if (!isfinite(cfg.min_volt) || cfg.min_volt < 0.0f || cfg.min_volt > 60.0f) cfg.min_volt = 0.0f;
  if (cfg.ramp_speed < 0 || cfg.ramp_speed > 2) cfg.ramp_speed = 0;

  cfg.master_pin[7] = '\0';
  if (!isValidPinStr(cfg.master_pin)) strcpy(cfg.master_pin, "0000");

  cfg.device_name[19] = '\0';
  if (strlen(cfg.device_name) < 4 || strncmp(cfg.device_name, "Dyno", 4) != 0) {
    strcpy(cfg.device_name, "Dyno-Stand-01");
  }
}

// =========================================================================
// 9. URL DECODE, GUVENLI JSON KACISI & AYRISTIRMA
// =========================================================================
static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

String urlDecode(const String &src) {
  String out;
  out.reserve(src.length());
  for (size_t i = 0; i < src.length(); i++) {
    char c = src[i];
    if (c == '+') {
      out += ' ';
    } else if (c == '%' && i + 2 < src.length()) {
      int hi = hexVal(src[i + 1]);
      int lo = hexVal(src[i + 2]);
      if (hi >= 0 && lo >= 0) {
        char decoded = (char)((hi << 4) | lo);
        if (decoded != '\r' && decoded != '\n' && decoded != '\0') {
          out += decoded;
        }
        i += 2;
      } else {
        out += c;
      }
    } else if (c != '\r' && c != '\n') {
      out += c;
    }
  }
  return out;
}

String getQueryParam(const String &query, const String &key) {
  String search = key + "=";
  int pos = 0;
  while (pos < (int)query.length()) {
    int idx = query.indexOf(search, pos);
    if (idx == -1) return "";
    // Tam parametre adi siniri kontrolu ("v=" ararken "pin_v=" eslesmesin)
    if (idx == 0 || query[idx - 1] == '&') {
      int start = idx + (int)search.length();
      int end = query.indexOf('&', start);
      String rawVal = (end == -1) ? query.substring(start) : query.substring(start, end);
      return urlDecode(rawVal);
    }
    pos = idx + 1;
  }
  return "";
}

void appendJsonEscaped(String &out, const char *s) {
  for (const char *p = s; *p != '\0'; p++) {
    unsigned char c = (unsigned char)*p;
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\b') out += "\\b";
    else if (c == '\f') out += "\\f";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (c < 0x20) {
      char buf[7];
      snprintf(buf, sizeof(buf), "\\u%04x", c);
      out += buf;
    } else {
      out += (char)c;
    }
  }
}

// Sonsuz dongu riski olmadan {"k1":num,"k2":num} seklinde sira-bagimsiz sayi okuma
bool extractJsonNumber(const String &obj, const char *key, float &outVal) {
  String pattern = String("\"") + key + "\"";
  int idx = 0;
  while ((idx = obj.indexOf(pattern, idx)) != -1) {
    int p = idx + (int)pattern.length();
    while (p < (int)obj.length() && (obj[p] == ' ' || obj[p] == '\t')) p++;
    if (p < (int)obj.length() && obj[p] == ':') {
      p++;
      while (p < (int)obj.length() && (obj[p] == ' ' || obj[p] == '\t')) p++;
      const char *startPtr = obj.c_str() + p;
      char *endPtr = nullptr;
      float v = strtof(startPtr, &endPtr);
      if (endPtr != startPtr && isfinite(v)) {
        outVal = v;
        return true;
      }
      return false;
    }
    idx += (int)pattern.length();
  }
  return false;
}

// =========================================================================
// 10. ORTAK API MOTORU (BLE + USB SERIAL TEK MERKEZ)
// =========================================================================
void buildStatusJson(char *buf, size_t bufSize) {
  int cIdx = constrain(cfg.pin_curr - 26, 0, 2);
  float rawCurrV = liveAdcVoltages[cIdx];
  float netCurrV = rawCurrV - cfg.curr_zero_v;
  if (!isfinite(netCurrV) || netCurrV < 0.0f) netCurrV = 0.0f;

  snprintf(buf, bufSize,
    "{\"voltage\":%.2f,\"current\":%.2f,\"thrust\":%.1f,\"power\":%.1f,\"eff\":%.2f,\"pwm\":%d,\"isRev\":%s,\"hxOk\":%s,\"netAdc\":%ld,\"running\":%s,\"netCurrV\":%.3f,\"mah\":%.1f,\"wh\":%.2f,\"adc\":[%.3f,%.3f,%.3f]}",
    curV, curA, curG, curW, curEff, currentPwm,
    isReverseThrust ? "true" : "false",
    hx711_connected ? "true" : "false",
    liveNetHX,
    isTestRunning ? "true" : "false",
    netCurrV, totalMah, totalWh,
    liveAdcVoltages[0], liveAdcVoltages[1], liveAdcVoltages[2]
  );
}

void buildTestJson(int idx, String &json) {
  if (idx < 0 || idx >= testHistoryCount) {
    json = "{\"steps\":[]}";
    return;
  }
  TestSession &s = testHistory[idx];
  json = "";
  json.reserve(128 + (size_t)s.stepCount * 88);
  json += "{\"id\":";
  json += String(s.id);
  json += ",\"name\":\"";
  appendJsonEscaped(json, s.name);
  json += "\",\"startV\":";
  json += String(s.startVolt, 2);
  json += ",\"minV\":";
  json += String(s.minVolt, 2);
  json += ",\"steps\":[";
  char stepBuf[128];
  for (int i = 0; i < s.stepCount; i++) {
    if (i > 0) json += ",";
    snprintf(stepBuf, sizeof(stepBuf),
      "{\"pwm\":%u,\"v\":%.2f,\"a\":%.2f,\"w\":%.1f,\"g\":%.1f,\"eff\":%.2f,\"isRev\":%s}",
      s.steps[i].pwm, s.steps[i].v, s.steps[i].a, s.steps[i].w,
      s.steps[i].g, s.steps[i].eff, s.steps[i].isRev ? "true" : "false"
    );
    json += stepBuf;
  }
  json += "]}";
}

int dispatchApi(const String &path, const String &query, const String &body, String &outRes, bool viaBle) {
  lastHeartbeat = millis();

  if (path == "/api/status") {
    char buf[380];
    buildStatusJson(buf, sizeof(buf));
    outRes = buf;
    return 200;
  }
  if (path == "/api/stop") {
    eStopReq = true;
    isTestRunning = false;
    isManualMode = false;
    autoZeroPending = false;
    targetManualPwm = getEscIdlePwm();
    if (cfg.snd_beeps) triggerBuzzer(3);
    outRes = "STOPPED";
    return 200;
  }
  if (path == "/api/set_manual_pwm") {
    if (isTestRunning) { outRes = "Test calisiyor"; return 400; }
    String valStr = getQueryParam(query, "val");
    if (valStr.length() > 0) {
      failsafeTriggered = false;
      targetManualPwm = constrain(valStr.toInt(), 1000, 2000);
      isManualMode = true;
    }
    outRes = "OK";
    return 200;
  }
  if (path == "/api/reset_energy") {
    totalMah = 0.0f; totalWh = 0.0f;
    outRes = "OK";
    return 200;
  }
  if (path == "/api/ble_ctrl") {
    int v = getQueryParam(query, "val").toInt();
    if (viaBle && v == 0) {
      outRes = "Guvenlik: BLE kapatma yalnizca USB uzerinden yapilabilir";
      return 403;
    }
    setBleState(v == 1);
    outRes = "OK";
    return 200;
  }
  if (path == "/api/start") {
    if (isTestRunning) { outRes = "Test zaten calisiyor"; return 400; }
    String name = getQueryParam(query, "name");
    name.trim();
    if (name.length() > 0) {
      strncpy(testParams.testName, name.c_str(), sizeof(testParams.testName) - 1);
      testParams.testName[sizeof(testParams.testName) - 1] = '\0';
    } else {
      snprintf(testParams.testName, sizeof(testParams.testName), "Test #%d", nextTestId);
    }
    String sStart = getQueryParam(query, "start");
    String sStop  = getQueryParam(query, "stop");
    String sStep  = getQueryParam(query, "step");
    String sDelay = getQueryParam(query, "delay");
    String sAz    = getQueryParam(query, "az");

    if (sStart.length()) testParams.startPwm = constrain(sStart.toInt(), 1000, 2000);
    if (sStop.length())  testParams.stopPwm  = constrain(sStop.toInt(), 1000, 2000);
    if (sStep.length())  testParams.step     = max(5, (int)sStep.toInt());
    if (sDelay.length()) testParams.delayMs  = max(400, (int)sDelay.toInt());
    testParams.autoZero = (sAz != "0");

    activeTestIndex = (activeTestIndex + 1) % MAX_TESTS;
    TestSession &s = testHistory[activeTestIndex];
    s.id = nextTestId++;
    strncpy(s.name, testParams.testName, sizeof(s.name) - 1);
    s.name[sizeof(s.name) - 1] = '\0';
    s.stepCount = 0;
    s.peakThrust = 0;
    s.peakCurrent = 0;
    s.startVolt = curV;
    s.minVolt = curV;
    if (testHistoryCount < MAX_TESTS) testHistoryCount++;

    failsafeTriggered = false;
    isManualMode = false;
    targetManualPwm = getEscIdlePwm();
    eStopReq = false;
    if (testParams.autoZero) {
      autoZeroPending = true;
      autoTareReq = true;
    } else {
      autoZeroPending = false;
    }
    __dmb();
    if (cfg.snd_mario) triggerBuzzer(1);
    isTestRunning = true;
    outRes = "OK";
    return 200;
  }
  if (path == "/api/get_latest_test") {
    buildTestJson(activeTestIndex, outRes);
    return 200;
  }
  if (path == "/api/history_list") {
    outRes = "[";
    for (int i = 0; i < testHistoryCount; i++) {
      if (i > 0) outRes += ",";
      outRes += "{\"id\":" + String(testHistory[i].id) + ",\"name\":\"";
      appendJsonEscaped(outRes, testHistory[i].name);
      outRes += "\",\"steps\":" + String(testHistory[i].stepCount) +
                ",\"maxG\":" + String(testHistory[i].peakThrust, 0) +
                ",\"maxA\":" + String(testHistory[i].peakCurrent, 1) + "}";
    }
    outRes += "]";
    return 200;
  }
  if (path == "/api/get_history") {
    int id = getQueryParam(query, "id").toInt();
    for (int i = 0; i < testHistoryCount; i++) {
      if (testHistory[i].id == id) {
        buildTestJson(i, outRes);
        return 200;
      }
    }
    outRes = "Not Found";
    return 404;
  }
  if (path == "/api/verify_pin") {
    if (getQueryParam(query, "pin") == String(cfg.master_pin)) { outRes = "OK"; return 200; }
    outRes = "FAIL"; return 401;
  }
  if (path == "/api/read_net_curr_v") {
    int cIdx = constrain(cfg.pin_curr - 26, 0, 2);
    float rawCurrV = liveAdcVoltages[cIdx];
    float netCurrV = max(0.0f, rawCurrV - cfg.curr_zero_v);
    char buf[48];
    snprintf(buf, sizeof(buf), "{\"v\":%.4f}", netCurrV);
    outRes = buf;
    return 200;
  }
  if (path == "/api/read_raw_v") {
    int vIdx = constrain(cfg.pin_volt - 26, 0, 2);
    float rawV = liveAdcVoltages[vIdx];
    char buf[48];
    snprintf(buf, sizeof(buf), "{\"raw\":%.4f}", rawV);
    outRes = buf;
    return 200;
  }
  if (path == "/api/read_raw") {
    char buf[48];
    snprintf(buf, sizeof(buf), "{\"raw\":%ld}", liveNetHX);
    outRes = buf;
    return 200;
  }
  if (path == "/api/get_hw") {
    String p = (cfg.hx_sck == 16) ? "16-6" : ((cfg.hx_sck == 14) ? "14-15" : "10-11");
    String escDevName;
    appendJsonEscaped(escDevName, cfg.device_name);
    char jsonBuf[460];
    snprintf(jsonBuf, sizeof(jsonBuf),
      "{\"dev_name\":\"%s\",\"pin_v\":%d,\"pin_a\":%d,\"esc\":%d,\"esc_type\":%d,\"hx\":\"%s\",\"mario\":%s,\"beeps\":%s,\"max_a\":%.1f,\"max_g\":%.0f,\"min_v\":%.1f,\"ramp_speed\":%d,\"bat_mult\":%.4f,\"curr_mult\":%.4f,\"curr_zero\":%.5f,\"hx_scale\":%.3f,\"hx_offset\":%ld}",
      escDevName.c_str(), cfg.pin_volt, cfg.pin_curr, cfg.esc_pin, cfg.esc_type, p.c_str(),
      cfg.snd_mario ? "true" : "false", cfg.snd_beeps ? "true" : "false",
      cfg.max_curr, cfg.max_thrust, cfg.min_volt, cfg.ramp_speed,
      cfg.bat_mult, cfg.curr_mult, cfg.curr_zero_v, cfg.hx_scale, cfg.hx_offset
    );
    outRes = jsonBuf;
    return 200;
  }

  // --- MUHENDIS YETKISI GEREKTIREN ISLEMLER ---
  if (getQueryParam(query, "pin") != String(cfg.master_pin)) {
    outRes = "Yetkisiz PIN";
    return 401;
  }

  if (path == "/api/change_pin") {
    String newPin = getQueryParam(query, "new_pin");
    if (isValidPinStr(newPin.c_str())) {
      strncpy(cfg.master_pin, newPin.c_str(), 7);
      cfg.master_pin[7] = '\0';
      requestSaveEEPROM();
      outRes = "OK";
      return 200;
    }
    outRes = "Gecersiz PIN (4-7 rakam giriniz)";
    return 400;
  }
  if (path == "/api/save_cal_manual") {
    String bm = getQueryParam(query, "bat_mult");
    String cm = getQueryParam(query, "curr_mult");
    String cz = getQueryParam(query, "curr_zero");
    String hs = getQueryParam(query, "hx_scale");
    String ho = getQueryParam(query, "hx_offset");

    if (bm.length()) { float v = bm.toFloat(); if (isfinite(v) && v >= 0.5f && v <= 100.0f) cfg.bat_mult = v; }
    if (cm.length()) { float v = cm.toFloat(); if (isfinite(v) && v >= 0.1f && v <= 500.0f) cfg.curr_mult = v; }
    if (cz.length()) { float v = cz.toFloat(); if (isfinite(v) && v >= 0.0f && v < 3.3f) cfg.curr_zero_v = v; }
    if (hs.length()) { float v = hs.toFloat(); if (isfinite(v) && v != 0.0f) cfg.hx_scale = v; }
    if (ho.length()) cfg.hx_offset = ho.toInt();

    medVolt.reset(); medCurr.reset(); medThrust.reset();
    kfCurr.reset(0.0f); kfThrust.reset(0.0f);

    requestSaveEEPROM();
    outRes = "OK";
    return 200;
  }
  if (path == "/api/tare") {
    cfg.hx_offset = liveRawHX;
    liveNetHX = 0;
    medThrust.reset(); kfThrust.reset(0.0f);
    requestSaveEEPROM();
    outRes = "OK";
    return 200;
  }
  if (path == "/api/cal_zero") {
    int cIdx = constrain(cfg.pin_curr - 26, 0, 2);
    cfg.curr_zero_v = liveAdcVoltages[cIdx];
    medCurr.reset(); kfCurr.reset(0.0f);
    requestSaveEEPROM();
    outRes = "OK";
    return 200;
  }
  if (path == "/api/calc_curr_scale") {
    float sumAV = 0.0f, sumV2 = 0.0f;
    int count = 0, pos = 0;
    while (pos < (int)body.length()) {
      int objStart = body.indexOf('{', pos);
      if (objStart == -1) break;
      int objEnd = body.indexOf('}', objStart + 1);
      if (objEnd == -1) break;
      String obj = body.substring(objStart, objEnd + 1);
      float a = 0.0f, v = 0.0f;
      if (extractJsonNumber(obj, "a", a) && extractJsonNumber(obj, "v", v)) {
        if (a > 0.0f && v > 0.001f) { sumAV += (a * v); sumV2 += (v * v); count++; }
      }
      pos = objEnd + 1;
    }
    if (count > 0 && sumV2 > 0.0f) {
      cfg.curr_mult = fabsf(sumAV / sumV2);
      requestSaveEEPROM();
      char msg[96];
      snprintf(msg, sizeof(msg), "Akim Kalibrasyonu Basarili! Yeni Carpan: %.4f A/V", cfg.curr_mult);
      outRes = msg;
      return 200;
    }
    outRes = "HATA: Gecersiz Noktalar!";
    return 400;
  }
  if (path == "/api/calc_volt_scale") {
    float sumVR = 0.0f, sumR2 = 0.0f;
    int count = 0, pos = 0;
    while (pos < (int)body.length()) {
      int objStart = body.indexOf('{', pos);
      if (objStart == -1) break;
      int objEnd = body.indexOf('}', objStart + 1);
      if (objEnd == -1) break;
      String obj = body.substring(objStart, objEnd + 1);
      float v = 0.0f, raw = 0.0f;
      if (extractJsonNumber(obj, "v", v) && extractJsonNumber(obj, "raw", raw)) {
        if (v > 0.0f && raw > 0.001f) { sumVR += (v * raw); sumR2 += (raw * raw); count++; }
      }
      pos = objEnd + 1;
    }
    if (count > 0 && sumR2 > 0.0f) {
      cfg.bat_mult = fabsf(sumVR / sumR2);
      requestSaveEEPROM();
      char msg[96];
      snprintf(msg, sizeof(msg), "Voltaj Kalibrasyonu Basarili! Yeni Carpan: %.4f", cfg.bat_mult);
      outRes = msg;
      return 200;
    }
    outRes = "HATA: Gecersiz Noktalar!";
    return 400;
  }
  if (path == "/api/calc_scale") {
    float sumWR = 0.0f, sumW2 = 0.0f;
    int count = 0, pos = 0;
    while (pos < (int)body.length()) {
      int objStart = body.indexOf('{', pos);
      if (objStart == -1) break;
      int objEnd = body.indexOf('}', objStart + 1);
      if (objEnd == -1) break;
      String obj = body.substring(objStart, objEnd + 1);
      float w = 0.0f, r = 0.0f;
      if (extractJsonNumber(obj, "w", w) && extractJsonNumber(obj, "raw", r)) {
        if (w > 0.0f && r != 0.0f) { sumWR += (w * r); sumW2 += (w * w); count++; }
      }
      pos = objEnd + 1;
    }
    if (count > 0 && sumW2 > 0.0f) {
      cfg.hx_scale = fabsf(sumWR / sumW2);
      requestSaveEEPROM();
      char msg[96];
      snprintf(msg, sizeof(msg), "Loadcell Kalibrasyonu Basarili! Yeni Olcek: %.3f", cfg.hx_scale);
      outRes = msg;
      return 200;
    }
    outRes = "HATA: Gecersiz Noktalar!";
    return 400;
  }
  if (path == "/api/save_failsafe") {
    String ma = getQueryParam(query, "max_a");
    String mg = getQueryParam(query, "max_g");
    String mv = getQueryParam(query, "min_v");
    String rm = getQueryParam(query, "ramp");
    if (ma.length()) { float v = ma.toFloat(); if (isfinite(v) && v >= 5.0f && v <= 500.0f) cfg.max_curr = v; }
    if (mg.length()) { float v = mg.toFloat(); if (isfinite(v) && v >= 500.0f && v <= 200000.0f) cfg.max_thrust = v; }
    if (mv.length()) { float v = mv.toFloat(); if (isfinite(v) && v >= 0.0f && v <= 60.0f) cfg.min_volt = v; }
    if (rm.length()) cfg.ramp_speed = constrain(rm.toInt(), 0, 2);
    requestSaveEEPROM();
    outRes = "OK";
    return 200;
  }
  if (path == "/api/save_hw") {
    int newV = getQueryParam(query, "pin_v").toInt();
    int newA = getQueryParam(query, "pin_a").toInt();
    int newEsc = getQueryParam(query, "esc").toInt();
    int newEscType = getQueryParam(query, "esc_type").toInt();

    if (!isValidAdcPin(newV)) newV = cfg.pin_volt;
    if (!isValidAdcPin(newA)) newA = cfg.pin_curr;
    if (newV == newA) {
      outRes = "HATA: Voltaj ve Akim pinleri ayni olamaz!";
      return 400;
    }
    if (!isValidEscPin(newEsc)) {
      outRes = "HATA: Gecersiz ESC pini!";
      return 400;
    }
    if (newEsc == newV || newEsc == newA) {
      outRes = "HATA: ESC pini voltaj/akim ADC piniyle cakismaktadir!";
      return 400;
    }
    if (newEscType != 0 && newEscType != 1) {
      outRes = "HATA: Gecersiz ESC tipi!";
      return 400;
    }

    String dn = getQueryParam(query, "dev_name");
    dn.trim();
    if (dn.length() >= 1) {
      if (!dn.startsWith("Dyno")) dn = "Dyno-" + dn;
      strncpy(cfg.device_name, dn.c_str(), sizeof(cfg.device_name) - 1);
      cfg.device_name[sizeof(cfg.device_name) - 1] = '\0';
    }

    cfg.pin_volt = newV;
    cfg.pin_curr = newA;
    cfg.esc_pin  = newEsc;
    cfg.esc_type = newEscType;
    String p = getQueryParam(query, "hx");
    if (p == "16-6") { cfg.hx_sck = 16; cfg.hx_dout = 6; }
    else if (p == "14-15") { cfg.hx_sck = 14; cfg.hx_dout = 15; }
    else { cfg.hx_sck = 10; cfg.hx_dout = 11; }
    cfg.snd_mario = (getQueryParam(query, "mario") == "1");
    cfg.snd_beeps = (getQueryParam(query, "beeps") == "1");
    applyHxPins();
    hwReinitReq = true;
    requestSaveEEPROM();
    outRes = "OK";
    return 200;
  }

  outRes = "Not Found";
  return 404;
}

// =========================================================================
// 11. ORTAK SATIR YORUMLAYICI (USB SERIAL & BLE UART)
// =========================================================================
void sendReply(const String &msg, bool viaBle, bool isStatusReply = false) {
#if USE_BLE
  if (viaBle) {
    queueBleTx(msg + "\n", isStatusReply);
    return;
  }
#else
  (void)viaBle;
  (void)isStatusReply;
#endif
  Serial.println(msg);
}

void processCommandLine(String line, bool viaBle) {
  line.trim();
  if (line.length() == 0) return;
  lastHeartbeat = millis();

  // Web Bluetooth / WebSerial @REQ paketi
  if (line.startsWith("@REQ|")) {
    int p1 = line.indexOf('|', 5);
    int p2 = line.indexOf('|', p1 + 1);
    if (p1 == -1 || p2 == -1) return;

    String reqId = line.substring(5, p1);
    String fullUrl = line.substring(p1 + 1, p2);
    String body = line.substring(p2 + 1);

    String path = fullUrl, query = "";
    int qIdx = fullUrl.indexOf('?');
    if (qIdx != -1) {
      path = fullUrl.substring(0, qIdx);
      query = fullUrl.substring(qIdx + 1);
    }

    String res;
    int status = dispatchApi(path, query, body, res, viaBle);
    String packet = "@RES|" + reqId + "|" + String(status) + "|" + res;
    sendReply(packet, viaBle, path == "/api/status");
    return;
  }

  // Insan / Terminal Komutlari (CLI)
  String upper = line;
  upper.toUpperCase();

  if (upper == "STATUS" || upper == "PING") {
    char buf[380];
    buildStatusJson(buf, sizeof(buf));
    sendReply(String(buf), viaBle, true);
  }
  else if (upper == "STOP" || upper == "S") {
    String r; dispatchApi("/api/stop", "", "", r, viaBle);
    sendReply("OK: STOPPED", viaBle);
  }
  else if (upper.startsWith("PWM ")) {
    int val = line.substring(4).toInt();
    String r; dispatchApi("/api/set_manual_pwm", "val=" + String(val), "", r, viaBle);
    sendReply("OK: PWM=" + String(targetManualPwm) + " (3.5 sn heartbeat gerekir)", viaBle);
  }
  else if (upper == "TARE") {
    if (viaBle) { sendReply("ERR: BLE uzerinden PIN'li /api/tare veya USB CLI kullanin", viaBle); return; }
    String r; dispatchApi("/api/tare", "pin=" + String(cfg.master_pin), "", r, false);
    sendReply("OK: TARE_DONE", false);
  }
  else if (upper == "CAL_ZERO") {
    if (viaBle) { sendReply("ERR: BLE uzerinden PIN'li /api/cal_zero veya USB CLI kullanin", viaBle); return; }
    String r; dispatchApi("/api/cal_zero", "pin=" + String(cfg.master_pin), "", r, false);
    sendReply("OK: ZERO_CURRENT_DONE", false);
  }
  else if (upper == "CAL_GET") {
    String r; dispatchApi("/api/get_hw", "", "", r, viaBle);
    sendReply(r, viaBle);
  }
  else if (upper == "RESET_PIN") {
    if (viaBle) { sendReply("ERR: Guvenlik - RESET_PIN yalnizca USB uzerinden calisir", viaBle); return; }
    strcpy(cfg.master_pin, "0000");
    requestSaveEEPROM();
    sendReply("OK: PIN_RESET_TO_0000", false);
  }
  else if (upper.startsWith("SET_PIN ")) {
    if (viaBle) { sendReply("ERR: Guvenlik - SET_PIN yalnizca USB uzerinden calisir", viaBle); return; }
    String np = line.substring(8);
    np.trim();
    if (isValidPinStr(np.c_str())) {
      strncpy(cfg.master_pin, np.c_str(), 7);
      cfg.master_pin[7] = '\0';
      requestSaveEEPROM();
      sendReply("OK: NEW_PIN=" + String(cfg.master_pin), false);
    } else {
      sendReply("ERR: PIN 4-7 rakam olmalidir", false);
    }
  }
  else if (upper.startsWith("BLE ")) {
    int v = line.substring(4).toInt();
    if (viaBle && v == 0) { sendReply("ERR: Guvenlik - BLE 0 yalnizca USB uzerinden calisir", viaBle); return; }
    setBleState(v == 1);
    sendReply(v == 1 ? "OK: BLE_ON" : "OK: BLE_OFF", viaBle);
  }
  else if (upper.startsWith("STREAM ")) {
    if (viaBle) { sendReply("ERR: STREAM yalnizca USB uzerinden desteklenir", viaBle); return; }
    serialStreamMode = (line.substring(7).toInt() == 1);
    sendReply(serialStreamMode ? "OK: STREAM_ON" : "OK: STREAM_OFF", false);
  }
  else if (upper == "GET_LAST") {
    String r; buildTestJson(activeTestIndex, r);
    sendReply(r, viaBle);
  }
  else if (upper.startsWith("START")) {
    int s1 = 1500, s2 = 1900, st = 20, dl = 500;
    sscanf(line.c_str(), "%*s %d %d %d %d", &s1, &s2, &st, &dl);
    String q = "start=" + String(s1) + "&stop=" + String(s2) + "&step=" + String(st) + "&delay=" + String(dl) + "&az=1&name=CLI_Test";
    String r; dispatchApi("/api/start", q, "", r, viaBle);
    sendReply("OK: TEST_STARTED", viaBle);
  }
  else if (upper == "HELP") {
    sendReply("Komutlar: STATUS | STOP | PWM <1000-2000> | START <bas> <bit> <adim> <ms> | CAL_GET | GET_LAST | (Sadece USB: TARE | CAL_ZERO | SET_PIN <pin> | RESET_PIN | BLE <0|1> | STREAM <0|1>)", viaBle);
  }
}

void pollUsbSerial() {
  static char rxBuf[1024];
  static size_t rxIdx = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        processCommandLine(String(rxBuf), false);
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    } else {
      // Satir tasmasi: bozuk komutu islemek yerine sifirla
      rxIdx = 0;
    }
  }
}

#if USE_BLE
void pollBleSerial() {
  static char bleLineBuf[1024];
  static size_t bleLineIdx = 0;
  static bool overflowDrop = false;
  while (bleRxTail != bleRxHead) {
    char c = (char)bleRxRing[bleRxTail];
    bleRxTail = (bleRxTail + 1) % BLE_RX_RING_SIZE;
    if (c == '\n' || c == '\r') {
      if (!overflowDrop && bleLineIdx > 0) {
        bleLineBuf[bleLineIdx] = '\0';
        processCommandLine(String(bleLineBuf), true);
      }
      bleLineIdx = 0;
      overflowDrop = false;
    } else if (!overflowDrop) {
      if (bleLineIdx < sizeof(bleLineBuf) - 1) {
        bleLineBuf[bleLineIdx++] = c;
      } else {
        overflowDrop = true;
      }
    }
  }
}
#endif

// =========================================================================
// 12. SETUP & LOOP (CORE 0: BLE + USB + SENSOR)
// =========================================================================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);

  loadEEPROM();
  applyHxPins();

#if USE_BLE
  BTstack.setBLEDeviceConnectedCallback(bleConnectedCallback);
  BTstack.setBLEDeviceDisconnectedCallback(bleDisconnectedCallback);
  BTstack.setGATTCharacteristicRead(bleReadCallback);
  BTstack.setGATTCharacteristicWrite(bleWriteCallback);

  BTstack.addGATTService(new UUID(NUS_SERVICE_UUID));
  bleRxValueHandle = BTstack.addGATTCharacteristicDynamic(
    new UUID(NUS_RX_CHAR_UUID),
    ATT_PROPERTY_WRITE | ATT_PROPERTY_WRITE_WITHOUT_RESPONSE,
    CHAR_ID_RX
  );
  bleTxValueHandle = BTstack.addGATTCharacteristicDynamic(
    new UUID(NUS_TX_CHAR_UUID),
    ATT_PROPERTY_NOTIFY | ATT_PROPERTY_READ,
    CHAR_ID_TX
  );

  BTstack.setup(cfg.device_name);
  BTstack.startAdvertising();
#endif

  hwReinitReq = true;
  core0Ready = true;
  __dmb();
}

void loop() {
#if USE_BLE
  BTstack.loop();
  serviceBleAdvertising();
  pollBleSerial();
  pumpBleTx();
#endif

  pollUsbSerial();
  serviceAutoZero();

  if (eepromSaveReq && (millis() - eepromSaveTimer >= 150)) {
    if (commitEEPROMNow()) {
      eepromSaveReq = false;
    } else {
      // Core 1 henuz musait degilse bir sure sonra yeniden dene
      eepromSaveTimer = millis();
    }
  }

  updateBuzzer();
  updateLed();

  static unsigned long lastSense = 0;
  if (millis() - lastSense >= 10) {
    lastSense = millis();
    updateSensors();
  }

  static unsigned long lastStream = 0;
  if (serialStreamMode && (millis() - lastStream >= 50)) {
    lastStream = millis();
    char buf[380];
    buildStatusJson(buf, sizeof(buf));
    Serial.println(buf);
  }
}

// =========================================================================
// 13. CORE 1: GERCEK ZAMANLI MOTOR SURUCUSU & MERKEZDEN DISA TEST MOTORU
// =========================================================================
void setup1() {
  while (!core0Ready) {
    delay(5);
  }
  __dmb();
  delay(100);
  initEscHardwarePWM(cfg.esc_pin);
  currentPwm = getEscIdlePwm();
  targetManualPwm = currentPwm;
  writeEscMicroseconds(cfg.esc_pin, currentPwm);
}

static inline void checkCore1Pause() {
  if (pauseCore1) {
    __dmb();
    core1PausedAck = true;
    __dmb();
    while (pauseCore1) delayMicroseconds(100);
    core1PausedAck = false;
    __dmb();
  }
}

bool checkSafetyLimits() {
  if (millis() - lastHeartbeat > 3500) return true;
  if (curA > cfg.max_curr) return true;
  if (curG > cfg.max_thrust) return true;
  if (cfg.min_volt > 1.0f && curV > 3.0f && curV < cfg.min_volt) return true;
  return false;
}

void abortTestSafe() {
  eStopReq = false;
  isTestRunning = false;
  isManualMode = false;
  autoZeroPending = false;
  failsafeTriggered = true;
  currentPwm = getEscIdlePwm();
  targetManualPwm = currentPwm;
  writeEscMicroseconds(cfg.esc_pin, currentPwm);
  if (cfg.snd_beeps) triggerBuzzer(3);
}

bool rampPwmSafelyTo(int targetPwm, int stepUs, bool allowSafetyAbort) {
  while (currentPwm != targetPwm && isTestRunning) {
    checkCore1Pause();
    if (eStopReq) {
      eStopReq = false;
      isTestRunning = false;
      isManualMode = false;
      currentPwm = getEscIdlePwm();
      targetManualPwm = currentPwm;
      writeEscMicroseconds(cfg.esc_pin, currentPwm);
      return false;
    }
    if (allowSafetyAbort && checkSafetyLimits()) {
      abortTestSafe();
      return false;
    }
    if (currentPwm < targetPwm) currentPwm = min(currentPwm + stepUs, targetPwm);
    else currentPwm = max(currentPwm - stepUs, targetPwm);
    writeEscMicroseconds(cfg.esc_pin, currentPwm);
    delay(10);
  }
  return isTestRunning;
}

bool runSingleStepAndRecord(int targetPwm, unsigned long totalStepMs, unsigned long settleMs) {
  currentPwm = targetPwm;
  writeEscMicroseconds(cfg.esc_pin, currentPwm);

  unsigned long stepStart = millis();
  double sumV = 0, sumA = 0, sumG = 0;
  int sampleCnt = 0;
  unsigned long lastSample = 0;

  while (millis() - stepStart < totalStepMs) {
    checkCore1Pause();
    if (eStopReq || !isTestRunning || checkSafetyLimits()) {
      abortTestSafe();
      return false;
    }

    unsigned long elapsed = millis() - stepStart;
    if (elapsed >= settleMs && (millis() - lastSample >= 5)) {
      lastSample = millis();
      sumV += curV;
      sumA += curA;
      sumG += curG;
      sampleCnt++;
    }
    delay(1);
  }

  if (sampleCnt == 0) {
    sumV = curV; sumA = curA; sumG = curG; sampleCnt = 1;
  }

  float avgV = (float)(sumV / sampleCnt);
  float avgA = (float)(sumA / sampleCnt);
  float avgG = (float)(sumG / sampleCnt);
  float avgW = avgV * avgA;
  float avgEff = (avgW > 1.0f) ? (avgG / avgW) : 0.0f;

  if (activeTestIndex >= 0) {
    TestSession &s = testHistory[activeTestIndex];
    if (s.stepCount < MAX_STEPS) {
      bool revFlag = (cfg.esc_type == 1 && currentPwm < 1500) ? true : isReverseThrust;
      s.steps[s.stepCount] = { (uint16_t)currentPwm, avgV, avgA, avgW, avgG, avgEff, revFlag };
      if (avgG > s.peakThrust) s.peakThrust = avgG;
      if (avgA > s.peakCurrent) s.peakCurrent = avgA;
      if (avgV > 1.0f && (s.minVolt == 0.0f || avgV < s.minVolt)) s.minVolt = avgV;
      s.stepCount++;
    }
  }
  return true;
}

void sortTestStepsByPwm(int testIdx) {
  if (testIdx < 0 || testIdx >= testHistoryCount) return;
  TestSession &s = testHistory[testIdx];
  for (int i = 1; i < s.stepCount; i++) {
    StepRecord key = s.steps[i];
    int j = i - 1;
    while (j >= 0 && s.steps[j].pwm > key.pwm) {
      s.steps[j + 1] = s.steps[j];
      j--;
    }
    s.steps[j + 1] = key;
  }
}

void loop1() {
  checkCore1Pause();

  if (hwReinitReq) {
    hwReinitReq = false;
    initEscHardwarePWM(cfg.esc_pin);
    currentPwm = getEscIdlePwm();
    targetManualPwm = currentPwm;
    writeEscMicroseconds(cfg.esc_pin, currentPwm);
  }

  if (eStopReq) {
    eStopReq = false;
    isTestRunning = false;
    isManualMode = false;
    autoZeroPending = false;
    currentPwm = getEscIdlePwm();
    targetManualPwm = currentPwm;
    writeEscMicroseconds(cfg.esc_pin, currentPwm);
  }

  // 1. MANUEL MOD VE BEKLEME DURUMU
  if (!isTestRunning) {
    if (isManualMode && checkSafetyLimits()) {
      isManualMode = false;
      failsafeTriggered = true;
      targetManualPwm = getEscIdlePwm();
      if (cfg.snd_beeps) triggerBuzzer(3);
    }

    int target = isManualMode ? targetManualPwm : getEscIdlePwm();
    if (currentPwm != target) {
      int step = 3;
      if (cfg.ramp_speed == 1) step = 6;
      else if (cfg.ramp_speed == 2) step = 10;

      if (currentPwm < target) currentPwm = min(currentPwm + step, target);
      else currentPwm = max(currentPwm - (step + 3), target);

      writeEscMicroseconds(cfg.esc_pin, currentPwm);
    }
    delay(10);
    return;
  }

  // 2. OTOMATIK TEST MODU
  int idlePwm = getEscIdlePwm();
  currentPwm = idlePwm;
  writeEscMicroseconds(cfg.esc_pin, currentPwm);

  // Otomatik dara/sifir akim tamamlanana kadar motoru dondurme
  while (autoZeroPending && isTestRunning) {
    checkCore1Pause();
    if (eStopReq || !isTestRunning) return;
    delay(5);
  }

  unsigned long prepStart = millis();
  unsigned long prepWait = cfg.snd_mario ? 1200 : 450;
  while (millis() - prepStart < prepWait) {
    checkCore1Pause();
    if (eStopReq || !isTestRunning) return;
    delay(5);
  }

  unsigned long totalStepMs = (unsigned long)max(400, testParams.delayMs);
  unsigned long settleMs = (totalStepMs * 65) / 100;

  int minP = min(testParams.startPwm, testParams.stopPwm);
  int maxP = max(testParams.startPwm, testParams.stopPwm);

  if (cfg.esc_type == 1 && minP < 1500 && maxP > 1500) {
    // Merkezden (1500) minP'ye tarama
    for (int p = 1500; p >= minP && isTestRunning; p -= testParams.step) {
      if (!runSingleStepAndRecord(p, totalStepMs, settleMs)) return;
    }

    // 1500 Notr'e guvenli rampa (eStopReq + safety limit kontrollu)
    if (!rampPwmSafelyTo(1500, 15, true)) return;

    unsigned long pauseStart = millis();
    while (millis() - pauseStart < (unsigned long)testParams.settlePauseMs) {
      checkCore1Pause();
      if (eStopReq || !isTestRunning || checkSafetyLimits()) {
        abortTestSafe();
        return;
      }
      delay(5);
    }

    // Merkezden maxP'ye tarama
    for (int p = 1500 + testParams.step; p <= maxP && isTestRunning; p += testParams.step) {
      if (!runSingleStepAndRecord(p, totalStepMs, settleMs)) return;
    }

    sortTestStepsByPwm(activeTestIndex);
  } else {
    // Ilk adim idle'dan cok uzaksa (orn. 1900->1500 azalan tarama) yumusak rampa yap
    if (abs(testParams.startPwm - idlePwm) > testParams.step) {
      if (!rampPwmSafelyTo(testParams.startPwm, 10, true)) return;
    }

    bool isForwardSweep = (testParams.stopPwm >= testParams.startPwm);
    int targetPwm = testParams.startPwm;
    while (isTestRunning && (isForwardSweep ? (targetPwm <= testParams.stopPwm) : (targetPwm >= testParams.stopPwm))) {
      if (!runSingleStepAndRecord(targetPwm, totalStepMs, settleMs)) return;
      if (isForwardSweep) targetPwm += testParams.step;
      else targetPwm -= testParams.step;
    }
  }

  targetManualPwm = idlePwm;
  if (!rampPwmSafelyTo(idlePwm, 15, false)) return;

  isTestRunning = false;
  if (cfg.snd_beeps) triggerBuzzer(2);
}
