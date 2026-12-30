#include <Joystick.h>
#include <EEPROM.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// Firmware generado por GarruchoControl para Arduino Leonardo / Pro Micro (ATmega32U4).
// Requiere la librería Joystick de Matthew Heironimus.

const int potPin = @@POT_PIN@@;
const char AXIS_OUT[] = @@AXIS_OUT@@;
const uint8_t DEVICE_ID = @@DEVICE_ID@@;
const bool ANALOG_EN = @@ANALOG_EN@@;
const int DIR_OVERRIDE = @@DIR_OVERRIDE@@;
const int SPAN_DEFAULT = @@SPAN_DEFAULT@@;
const int OUTPUT_HYST = @@OUTPUT_HYST@@;
const bool ENABLE_HW_DZ_GESTURE = @@GESTURE_ENABLED@@;
const int DZ_GESTURE_BTN_A = @@GESTURE_A@@;
const int DZ_GESTURE_BTN_B = @@GESTURE_B@@;
const unsigned long DZ_GESTURE_HOLD_MS = @@GESTURE_HOLD_MS@@;
const int numButtons = @@NUM_BUTTONS@@;
const int buttonPins[numButtons] = { @@BUTTON_PINS@@ };
const int buttonIDs[numButtons] = { @@BUTTON_IDS@@ };
const bool buttonActiveLow[numButtons] = { @@BUTTON_ACTIVE_LOW@@ };
const char* buttonLabels[numButtons] = { @@BUTTON_LABELS@@ };

const int potButtonID = @@VBTN_ID@@;
const int potButtonOn = @@VBTN_ON@@;
const int potButtonOff = @@VBTN_OFF@@;

const uint32_t EEPROM_MAGIC_V1 = 0x4A504331;
const uint32_t EEPROM_MAGIC = 0x4A504332;
const int EEPROM_ADDR = 0;
const int MIN_TRAVEL_SPAN = @@MIN_SPAN@@;
const int DEADZONE_MIN = @@DZ_MIN@@;
const int DEADZONE_MAX = @@DZ_MAX@@;
const int DIR_CONFIRM_EXTRA = @@DIR_EXTRA@@;
const unsigned long CONFIRM_MS = @@CONFIRM_MS@@;
const unsigned long SAVE_REST_MS = @@SAVE_REST_MS@@;
const unsigned long DEBOUNCE_MS = @@DEBOUNCE_MS@@;
const unsigned long LOOP_INTERVAL_MS = @@LOOP_MS@@;
const float ALPHA_SLOW = @@ALPHA_SLOW@@f;
const float ALPHA_MED = @@ALPHA_MED@@f;
const float ALPHA_FAST = @@ALPHA_FAST@@f;
const float TOP_MARGIN_PCT = @@TOP_MARGIN@@f;

Joystick_ Joystick(DEVICE_ID, JOYSTICK_TYPE_JOYSTICK, 32, 0,
                   true, true, true, true, true, true, true, true,
                   true, true, true);

void sendMappedAxis(int value) {
  if (!strcmp(AXIS_OUT, "X")) Joystick.setXAxis(value);
  else if (!strcmp(AXIS_OUT, "Y")) Joystick.setYAxis(value);
  else if (!strcmp(AXIS_OUT, "Z")) Joystick.setZAxis(value);
  else if (!strcmp(AXIS_OUT, "RX")) Joystick.setRxAxis(value);
  else if (!strcmp(AXIS_OUT, "RY")) Joystick.setRyAxis(value);
  else if (!strcmp(AXIS_OUT, "RZ")) Joystick.setRzAxis(value);
  else if (!strcmp(AXIS_OUT, "RUDDER")) Joystick.setRudder(value);
  else if (!strcmp(AXIS_OUT, "ACCELERATOR")) Joystick.setAccelerator(value);
  else if (!strcmp(AXIS_OUT, "BRAKE")) Joystick.setBrake(value);
  else if (!strcmp(AXIS_OUT, "STEERING")) Joystick.setSteering(value);
  else Joystick.setThrottle(value);
}

struct CalDataV1 { uint32_t magic; int8_t dir; int16_t span; };

struct CalData {
  uint32_t magic;
  int8_t dir;
  int16_t span;
  int16_t extraDzAdc;
};

int restCenter = 512;
int noiseRadius = 4;
int deadzoneLow = 12;
int extraDzAdc = @@EXTRA_ADC@@;
int calDir = 0;
int calSpan = MIN_TRAVEL_SPAN;
float potFiltered = 0.0f;
int lastThrottleSent = -1;
bool potButtonPressed = false;
bool needsSave = false;
bool dirCandidateActive = false;
int dirCandidate = 0;
unsigned long dirCandidateStart = 0;
bool expandActive = false;
unsigned long expandStart = 0;
int expandMinDelta = 0;
bool atRestTimerActive = false;
unsigned long restStartMs = 0;
bool btnState[numButtons];
bool btnLastRaw[numButtons];
unsigned long btnLastChangeMs[numButtons];
char serialCmdBuf[32];
uint8_t serialCmdIdx = 0;
bool serialCmdOverflow = false;
unsigned long lastTelMs = 0;
bool dzGestureActive = false;
bool dzGestureLatched = false;
unsigned long dzGestureStartMs = 0;

bool readButtonPressed(int index) {
  int level = digitalRead(buttonPins[index]);
  return buttonActiveLow[index] ? (level == LOW) : (level == HIGH);
}

int readPotMedian() {
  analogRead(potPin);
  delayMicroseconds(100);
  int v[5];
  for (int i = 0; i < 5; i++) {
    v[i] = analogRead(potPin);
    delayMicroseconds(150);
  }
  for (int i = 0; i < 4; i++) {
    for (int j = i + 1; j < 5; j++) {
      if (v[j] < v[i]) { int t = v[i]; v[i] = v[j]; v[j] = t; }
    }
  }
  return v[2];
}

void calibrateRestAndNoise() {
  const int N = 80;
  int buf[N];
  for (int i = 0; i < N; i++) { buf[i] = readPotMedian(); delay(10); }
  for (int i = 1; i < N; i++) {
    int key = buf[i], j = i - 1;
    while (j >= 0 && buf[j] > key) { buf[j + 1] = buf[j]; j--; }
    buf[j + 1] = key;
  }
  long sum = 0;
  for (int i = (N / 2) - 5; i < (N / 2) + 5; i++) sum += buf[i];
  restCenter = (int)(sum / 10);
  int dLow = restCenter - buf[2];
  int dHigh = buf[N - 3] - restCenter;
  noiseRadius = max(0, max(dLow, dHigh));
  deadzoneLow = constrain((int)(noiseRadius * 1.8f) + 5, DEADZONE_MIN, DEADZONE_MAX);
  potFiltered = (float)restCenter;
}

int getMapStart(int span) {
  int maxSafeExtra = max(0, span - deadzoneLow - 12);
  return deadzoneLow + constrain(extraDzAdc, 0, maxSafeExtra);
}

void printDzStatus() {
  if (!Serial) return;
  int usable = max(1, calSpan - deadzoneLow);
  int safeExtra = max(0, getMapStart(calSpan) - deadzoneLow);
  float pct = (calDir == 0) ? 0.0f : ((float)safeExtra * 100.0f / (float)usable);
  float currentDelta = (calDir == 0) ? 0.0f : (potFiltered - (float)restCenter) * (float)calDir;
  int curInt = max(0, (int)(currentDelta + 0.5f));
  Serial.print(F("[DZ] pct=")); Serial.print(pct, 1);
  Serial.print(F(" | extra_adc=")); Serial.print(safeExtra);
  Serial.print(F(" | auto=")); Serial.print(deadzoneLow);
  Serial.print(F(" | inicio=")); Serial.print(getMapStart(calSpan));
  Serial.print(F(" | span=")); Serial.print(calSpan);
  Serial.print(F(" | actual=")); Serial.print(curInt);
  Serial.print(F(" | dir=")); Serial.println(calDir);
}

void saveCalibration() {
  int maxSafeExtra = max(0, calSpan - deadzoneLow - 12);
  extraDzAdc = constrain(extraDzAdc, 0, maxSafeExtra);
  CalData d = { EEPROM_MAGIC, (int8_t)calDir, (int16_t)calSpan, (int16_t)extraDzAdc };
  EEPROM.put(EEPROM_ADDR, d);
  needsSave = false;
  if (Serial) {
    Serial.print(F("[EEPROM] Guardado -> dir: ")); Serial.print(calDir);
    Serial.print(F(" | span: ")); Serial.print(calSpan);
    Serial.print(F(" | extraDzAdc: ")); Serial.println(extraDzAdc);
  }
}

void setExtraDeadzoneAdc(int value) {
  int maxSafeExtra = max(0, calSpan - deadzoneLow - 12);
  int bounded = constrain(value, 0, maxSafeExtra);
  bool changed = (bounded != extraDzAdc);
  extraDzAdc = bounded;
  if (calDir != 0 && changed) saveCalibration();
  printDzStatus();
}

void captureCurrentAsDeadzone() {
  if (calDir == 0) {
    if (Serial) Serial.println(F("[AVISO] Pisa a fondo una vez antes de fijar la zona muerta."));
    printDzStatus();
    return;
  }
  float delta = (potFiltered - (float)restCenter) * (float)calDir;
  int extra = 0;
  if (delta > (float)(deadzoneLow + 2)) extra = (int)ceilf(delta) - deadzoneLow;
  setExtraDeadzoneAdc(extra);
}

void handleSerialCommand(char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  int len = (int)strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\t')) cmd[--len] = '\0';
  if (!len) return;
  for (int i = 0; i < len; i++) cmd[i] = (char)toupper((unsigned char)cmd[i]);
  if (!strcmp(cmd, "HELP")) {
    if (Serial) Serial.println(F("[HELP] DZ? | DZ=0 | DZ=10 | DZ=7.5% | DZ=NOW | DZ=20ADC | CAL=0"));
    return;
  }
  if (!strcmp(cmd, "DZ?")) { printDzStatus(); return; }
  if (!strcmp(cmd, "CAL=0")) {
    CalData emptyData = { 0, 0, 0, 0 };
    EEPROM.put(EEPROM_ADDR, emptyData);
    if (ANALOG_EN) calibrateRestAndNoise();
    calDir = DIR_OVERRIDE;
    calSpan = max(SPAN_DEFAULT, max(MIN_TRAVEL_SPAN, deadzoneLow + 30));
    extraDzAdc = 0;
    needsSave = false; expandActive = false; dirCandidateActive = false;
    sendMappedAxis(0);
    lastThrottleSent = 0;
    if (Serial) Serial.println(F("[EEPROM] Recorrido olvidado. Acciona la palanca a fondo una vez."));
    printDzStatus();
    return;
  }
  if (!strncmp(cmd, "DZ=", 3)) {
    const char *value = cmd + 3;
    while (*value == ' ' || *value == '\t') value++;
    if (!strcmp(value, "NOW")) { captureCurrentAsDeadzone(); return; }
    if (!strcmp(value, "AUTO") || !strcmp(value, "0")) { setExtraDeadzoneAdc(0); return; }
    char *endPtr = NULL;
    double n = strtod(value, &endPtr);
    if (endPtr == value) { if (Serial) Serial.println(F("[ERROR] Valor DZ no valido.")); return; }
    while (*endPtr == ' ' || *endPtr == '\t') endPtr++;
    if (!strcmp(endPtr, "ADC")) {
      if (calDir == 0 && n > 0) { if (Serial) Serial.println(F("[AVISO] Pisa a fondo una vez antes de ajustar la zona muerta.")); return; }
      setExtraDeadzoneAdc((int)(n + 0.5)); return;
    }
    if (!*endPtr || (!strcmp(endPtr, "%"))) {
      if (n <= 0) { setExtraDeadzoneAdc(0); return; }
      if (calDir == 0) { if (Serial) Serial.println(F("[AVISO] Pisa a fondo una vez antes de ajustar el porcentaje.")); return; }
      n = constrain((float)n, 0.0f, 80.0f);
      int usable = max(1, calSpan - deadzoneLow);
      setExtraDeadzoneAdc((int)((float)usable * ((float)n / 100.0f) + 0.5f));
      return;
    }
    if (Serial) Serial.println(F("[ERROR] Usa DZ=10, DZ=10%, DZ=NOW, DZ=0 o DZ=20ADC."));
    return;
  }
  if (Serial) Serial.println(F("[ERROR] Comando desconocido. Envia HELP o DZ?."));
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialCmdOverflow) {
        serialCmdOverflow = false; serialCmdIdx = 0;
        if (Serial) Serial.println(F("[ERROR] Comando demasiado largo."));
      } else if (serialCmdIdx > 0) {
        serialCmdBuf[serialCmdIdx] = '\0';
        handleSerialCommand(serialCmdBuf);
        serialCmdIdx = 0;
      }
    } else if (!serialCmdOverflow) {
      if (serialCmdIdx < sizeof(serialCmdBuf) - 1) serialCmdBuf[serialCmdIdx++] = c;
      else serialCmdOverflow = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  if (ANALOG_EN) pinMode(potPin, INPUT);
  for (int i = 0; i < numButtons; i++) {
    pinMode(buttonPins[i], buttonActiveLow[i] ? INPUT_PULLUP : INPUT);
    bool pressed = readButtonPressed(i);
    btnState[i] = pressed; btnLastRaw[i] = pressed; btnLastChangeMs[i] = 0;
  }
  Joystick.begin();
  Joystick.setXAxisRange(0, 255); Joystick.setYAxisRange(0, 255); Joystick.setZAxisRange(0, 255);
  Joystick.setRxAxisRange(0, 255); Joystick.setRyAxisRange(0, 255); Joystick.setRzAxisRange(0, 255);
  Joystick.setRudderRange(0, 255); Joystick.setThrottleRange(0, 255); Joystick.setAcceleratorRange(0, 255);
  Joystick.setBrakeRange(0, 255); Joystick.setSteeringRange(0, 255);
  bool forceReset = false;
  if (numButtons > 0 && readButtonPressed(0)) {
    delay(300);
    if (readButtonPressed(0)) {
      forceReset = true;
      CalData emptyData = { 0, 0, 0, 0 };
      EEPROM.put(EEPROM_ADDR, emptyData);
    }
  }
  if (ANALOG_EN) calibrateRestAndNoise();
  else { restCenter = 0; noiseRadius = 0; deadzoneLow = 0; potFiltered = 0.0f; }
  int minSafeSpan = max(MIN_TRAVEL_SPAN, deadzoneLow + 30);
  if (!forceReset) {
    CalData saved;
    EEPROM.get(EEPROM_ADDR, saved);
    bool valid = saved.magic == EEPROM_MAGIC && (saved.dir == 1 || saved.dir == -1) && saved.span >= 30 && saved.span <= 1023 && saved.extraDzAdc >= 0 && saved.extraDzAdc <= 1023;
    if (valid) {
      int headroom = (saved.dir > 0) ? (1023 - restCenter) : restCenter;
      if (headroom >= 25) {
        calDir = saved.dir;
        calSpan = max((int)saved.span, minSafeSpan);
        extraDzAdc = constrain((int)saved.extraDzAdc, 0, max(0, calSpan - deadzoneLow - 12));
      }
    } else if (saved.magic == EEPROM_MAGIC_V1) {
      CalDataV1 oldData;
      EEPROM.get(EEPROM_ADDR, oldData);
      bool oldValid = (oldData.dir == 1 || oldData.dir == -1) && oldData.span >= 30 && oldData.span <= 1023;
      if (oldValid) {
        int headroom = (oldData.dir > 0) ? (1023 - restCenter) : restCenter;
        if (headroom >= 25) {
          calDir = oldData.dir;
          calSpan = max((int)oldData.span, minSafeSpan);
          extraDzAdc = 0;
          saveCalibration(); // migra V1 al formato V2 conservando el recorrido
        }
      }
    }
  }
  if (calDir == 0) calSpan = max(SPAN_DEFAULT, minSafeSpan);
  // El sentido manual del perfil tiene prioridad sobre el sentido aprendido en EEPROM.
  if (DIR_OVERRIDE == 1 || DIR_OVERRIDE == -1) { calDir = DIR_OVERRIDE; needsSave = true; }
  sendMappedAxis(0);
  lastThrottleSent = 0;
  Joystick.setButton(potButtonID, 0);
  for (int i = 0; i < numButtons; i++) Joystick.setButton(buttonIDs[i], btnState[i] ? 1 : 0);
  if (Serial) {
    Serial.print(F("[BOOT] Reposo: ")); Serial.print(restCenter);
    Serial.print(F(" | Ruido: +-")); Serial.print(noiseRadius);
    Serial.print(F(" | Zona muerta auto: ")); Serial.print(deadzoneLow);
    Serial.print(F(" | Dir: ")); Serial.print(calDir);
    Serial.print(F(" | Span: ")); Serial.println(calSpan);
    printDzStatus();
    if (noiseRadius > 30) Serial.println(F("[AVISO] Ruido alto: revisa cables/masa o añade condensador 100nF."));
  }
}

void loop() {
  pollSerialCommands();
  unsigned long now = millis();
  static unsigned long lastLoopMs = 0;
  if (now - lastLoopMs < LOOP_INTERVAL_MS) return;
  lastLoopMs = now;

  int rawMed = 0;
  int mapped = 0;
  if (ANALOG_EN) {
  rawMed = readPotMedian();
  float diff = fabsf((float)rawMed - potFiltered);
  float slowBand = max(8.0f, (float)noiseRadius * 1.5f);
  float medBand = max(25.0f, (float)noiseRadius * 3.0f);
  float alpha = (diff < slowBand) ? ALPHA_SLOW : ((diff < medBand) ? ALPHA_MED : ALPHA_FAST);
  potFiltered += alpha * ((float)rawMed - potFiltered);

  float signedDelta = potFiltered - (float)restCenter;
  if (calDir == 0) {
    int threshold = max(deadzoneLow + DIR_CONFIRM_EXTRA, 35);
    if (fabsf(signedDelta) >= (float)threshold) {
      int candidate = signedDelta > 0 ? 1 : -1;
      if (!dirCandidateActive || dirCandidate != candidate) {
        dirCandidateActive = true; dirCandidate = candidate; dirCandidateStart = now;
      } else if (now - dirCandidateStart >= CONFIRM_MS) {
        calDir = dirCandidate; needsSave = true; dirCandidateActive = false;
      }
    } else dirCandidateActive = false;
  } else {
    float rawDelta = signedDelta * (float)calDir;
    int deltaInt = (int)(rawDelta + 0.5f);
    if (deltaInt > calSpan + 3 && deltaInt <= 1023) {
      if (!expandActive) { expandActive = true; expandStart = now; expandMinDelta = deltaInt; }
      else {
        if (deltaInt < expandMinDelta) expandMinDelta = deltaInt;
        if (now - expandStart >= CONFIRM_MS) { calSpan = expandMinDelta; needsSave = true; expandActive = false; }
      }
    } else expandActive = false;

    int mapStart = getMapStart(calSpan);
    int topMargin = max(2, (int)(((float)(calSpan - mapStart) * TOP_MARGIN_PCT) / 100.0f));
    int mapEnd = max(mapStart + 10, calSpan - topMargin);
    if (rawDelta <= (float)mapStart) mapped = 0;
    else if (rawDelta >= (float)mapEnd) mapped = 255;
    else mapped = constrain((int)(((rawDelta - mapStart) / (float)(mapEnd - mapStart)) * 255.0f + 0.5f), 0, 255);

    if (needsSave && rawDelta <= (float)mapStart) {
      if (!atRestTimerActive) { atRestTimerActive = true; restStartMs = now; }
      else if (now - restStartMs >= SAVE_REST_MS) { saveCalibration(); atRestTimerActive = false; }
    } else atRestTimerActive = false;
  }

  } else {
    mapped = 0;
    if (potButtonPressed) { potButtonPressed = false; Joystick.setButton(potButtonID, 0); }
  }

  if ((mapped == 0 || mapped == 255 || abs(mapped - lastThrottleSent) >= OUTPUT_HYST) && mapped != lastThrottleSent) {
    sendMappedAxis(mapped); lastThrottleSent = mapped;
  }
  if (ANALOG_EN && !potButtonPressed && mapped >= potButtonOn) { potButtonPressed = true; Joystick.setButton(potButtonID, 1); }
  else if (ANALOG_EN && potButtonPressed && mapped <= potButtonOff) { potButtonPressed = false; Joystick.setButton(potButtonID, 0); }

  for (int i = 0; i < numButtons; i++) {
    bool rawPressed = readButtonPressed(i);
    if (rawPressed != btnLastRaw[i]) { btnLastRaw[i] = rawPressed; btnLastChangeMs[i] = now; }
    else if (now - btnLastChangeMs[i] >= DEBOUNCE_MS && rawPressed != btnState[i]) {
      btnState[i] = rawPressed;
      Joystick.setButton(buttonIDs[i], btnState[i] ? 1 : 0);
    }
  }

  // Gesto opcional: mantener dos botones para fijar el inicio del recorrido.
  if (ENABLE_HW_DZ_GESTURE && DZ_GESTURE_BTN_A >= 0 && DZ_GESTURE_BTN_A < numButtons && DZ_GESTURE_BTN_B >= 0 && DZ_GESTURE_BTN_B < numButtons && DZ_GESTURE_BTN_A != DZ_GESTURE_BTN_B) {
    bool bothHeld = btnState[DZ_GESTURE_BTN_A] && btnState[DZ_GESTURE_BTN_B];
    if (!bothHeld) { dzGestureActive = false; dzGestureLatched = false; }
    else if (!dzGestureLatched) {
      if (!dzGestureActive) { dzGestureActive = true; dzGestureStartMs = now; }
      else if (now - dzGestureStartMs >= DZ_GESTURE_HOLD_MS) {
        dzGestureLatched = true;
        if (Serial) Serial.println(F("[DZ] Gesto fisico detectado -> guardando posicion actual."));
        captureCurrentAsDeadzone();
      }
    }
  }

  if (now - lastTelMs >= 100 && Serial) {
    lastTelMs = now;
    Serial.print(F("[TEL] adc=")); Serial.print(rawMed);
    Serial.print(F(" out=")); Serial.print(mapped);
    Serial.print(F(" span=")); Serial.print(calSpan);
    Serial.print(F(" auto=")); Serial.print(deadzoneLow);
    Serial.print(F(" extra_adc=")); Serial.print(extraDzAdc);
    Serial.print(F(" dir=")); Serial.print(calDir);
    uint32_t buttonMask = 0;
    for (int i = 0; i < numButtons; i++) if (btnState[i]) buttonMask |= (1UL << buttonIDs[i]);
    if (potButtonPressed) buttonMask |= (1UL << potButtonID);
    Serial.print(F(" bmask=")); Serial.println(buttonMask);
  }
}
