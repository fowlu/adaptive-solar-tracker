// Adaptive Closed-Loop Dual-Axis Solar Tracker  (v10)
// Cita Hati Christian School - Physics Research
// ESP32 / Arduino. Libraries: Adafruit INA219, Adafruit BusIO,
// RTClib, OneWire, DallasTemperature.

#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>
#include <Preferences.h>
#include <Adafruit_INA219.h>
#include <RTClib.h>
#include <OneWire.h>
#include <DallasTemperature.h>

static const double SITE_LATITUDE   = -7.2575;
static const double SITE_LONGITUDE  = 112.7521;
static const double TZ_OFFSET_HOURS = 7.0;

#define USE_HARDCODED_BOOT_TIME 1
static const uint16_t BOOT_YEAR  = 2026;
static const uint8_t  BOOT_MONTH = 8;
static const uint8_t  BOOT_DAY   = 26;
static const uint8_t  BOOT_HOUR  = 7;
static const uint8_t  BOOT_MIN   = 0;
static const uint8_t  BOOT_SEC   = 0;

#define PIN_AZ_STEP     18
#define PIN_AZ_DIR      19
#define PIN_AZ_EN       23

#define PIN_EL_STEP      5
#define PIN_EL_DIR      17
#define PIN_EL_EN       16

#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22

#define USE_STATUS_LED   1
#define PIN_STATUS_LED   2

#define PIN_ONEWIRE      4

#define PIN_SD_SCK      14
#define PIN_SD_MISO     12
#define PIN_SD_MOSI     27
#define PIN_SD_CS       13

#define ENCODER_TYPE    2

#define USE_ENCODER_VERIFY   1
#define USE_LIMIT_SWITCHES   1
#define HOME_ON_BOOT         0

#if USE_LIMIT_SWITCHES

  #define PIN_LIMIT_AZ  25
  #define PIN_LIMIT_EL  26
  static const bool LIMIT_ACTIVE_LOW = true;
#endif

#if ENCODER_TYPE == 0

  #define MUX_ADDR      0x70
  #define MUX_CH_AZ     0
  #define MUX_CH_EL     1
  #define AS5600_ADDR   0x36
#else

  #define PIN_ENC_AZ_A  34
  #define PIN_ENC_AZ_B  35
  #define PIN_ENC_EL_A  32
  #define PIN_ENC_EL_B  33

#endif

static const float AZ_STEPS_PER_DEG = 8.889f;
static const float EL_STEPS_PER_DEG = 8.889f;

static const bool  AZ_INVERT_DIR = false;
static const bool  EL_INVERT_DIR = false;

static const bool  AZ_ENC_INVERT = false;
static const bool  EL_ENC_INVERT = false;

#if ENCODER_TYPE >= 1

static const float ENC_AZ_PPR = 600.0f;
static const float ENC_EL_PPR = 600.0f;

static const float AZ_COUNTS_PER_DEG = ENC_AZ_PPR * 4.0f / 360.0f;
static const float EL_COUNTS_PER_DEG = ENC_EL_PPR * 4.0f / 360.0f;
#endif

static const float AZ_MIN_DEG = -140.0f;
static const float AZ_MAX_DEG =  140.0f;
static const float EL_MIN_DEG =   10.0f;
static const float EL_MAX_DEG =   90.0f;

static const float FIXED_AZ_DEG = 0.0f;

static const float FIXED_EL_DEG = 82.7f;

static const float KP_AZ          = 0.60f;
static const float KP_EL          = 0.60f;
static const float DEADBAND_DEG   = 0.50f;
static const float MAX_RATE_DPS   = 3.0f;
static const uint32_t STEP_PULSE_US = 900;

uint32_t gStepPulseUs = STEP_PULSE_US;

#if USE_LIMIT_SWITCHES

static const float AZ_HOME_DIR      = -1.0f;
static const float EL_HOME_DIR      = -1.0f;
static const float AZ_HOME_DEG      = AZ_MIN_DEG;
static const float EL_HOME_DEG      = EL_MIN_DEG;
static const float HOME_STEP_DEG    = 0.50f;
static const float HOME_FINE_DEG    = 0.05f;
static const float HOME_BACKOFF_DEG = 3.00f;
static const float HOME_MARGIN_DEG  = 20.0f;
static const uint32_t HOME_PULSE_US = 2600;
#endif

#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY

static const float SLIP_CORRECT_DEG = 9.0f;
#endif

static const float SUN_STOW_ELEV_DEG = 3.0f;

static const uint32_t CONTROL_PERIOD_MS = 2000;
static const uint32_t LOG_PERIOD_MS     = 5000;
static const uint16_t INTERLEAVE_MINUTES = 10;

static const uint32_t SETTLE_SECONDS = 60;

enum Mode : uint8_t { MODE_FIXED = 0, MODE_OPEN_LOOP = 1,
                      MODE_CLOSED = 2, MODE_INTERLEAVE = 3 };

static const char* MODE_NAME[4] = { "FIXED", "OPEN", "CLOSED", "INTERLEAVE" };

Mode  gMode       = MODE_INTERLEAVE;
Mode  gActiveMode = MODE_FIXED;

Adafruit_INA219   ina219;
RTC_DS3231        rtc;
OneWire           oneWire(PIN_ONEWIRE);
DallasTemperature tempSensor(&oneWire);
SPIClass          sdSPI(HSPI);
Preferences       prefs;

bool  gHasINA = false, gHasRTC = false, gHasSD = false, gHasTemp = false;

bool     gTimeValid    = false;

uint32_t gSoftBaseUnix = 0;
uint32_t gSoftBaseMs   = 0;

DateTime nowLocal() {
  if (gHasRTC) return rtc.now();
  uint32_t elapsed = (millis() - gSoftBaseMs) / 1000UL;
  return DateTime(gSoftBaseUnix + elapsed);
}

void setSoftClock(const DateTime& dt) {
  gSoftBaseUnix = dt.unixtime();
  gSoftBaseMs   = millis();
}
bool  gHasEncAz = false, gHasEncEl = false;
bool  gEncTrustworthy = false;

float gAzOffsetDeg = 0.0f;
float gElOffsetDeg = 0.0f;

float gAzContinuous = 0.0f, gElContinuous = 0.0f;
float gAzLastRaw    = 0.0f, gElLastRaw    = 0.0f;
bool  gEncInit      = false;
uint16_t gEncFailStreak = 0;

#if ENCODER_TYPE >= 1

static const uint8_t STALL_TICKS_MAX = 10;
uint8_t gStallTicks      = 0;
bool    gEncDeclaredDead = false;
float   gPrevAzMeas = 0.0f, gPrevElMeas = 0.0f;
float   gLastCmdMag = 0.0f;
#endif

float gAzCommanded = 0.0f, gElCommanded = 0.0f;
bool  gHomed = false;

#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY
float    gAzEncPos = 0.0f, gElEncPos = 0.0f;
float    gAzEncOffset = 0.0f, gElEncOffset = 0.0f;
float    gAzSlip = 0.0f, gElSlip = 0.0f;
uint32_t gSlipCorrections = 0;
#endif

float gAzTarget = FIXED_AZ_DEG, gElTarget = FIXED_EL_DEG;

float gAzMeas = 0.0f, gElMeas = 0.0f;
bool  gEncOK  = false;

double gEnergy_Wh    = 0.0;
double gMotionCostAz = 0.0;
double gMotionCostEl = 0.0;

double  gEnergyMode[3]   = {0, 0, 0};
double  gMotionMode[3]   = {0, 0, 0};
double  gAbsErrAzMode[3] = {0, 0, 0};
double  gAbsErrElMode[3] = {0, 0, 0};
double  gSqErrAzMode[3]  = {0, 0, 0};
double  gSqErrElMode[3]  = {0, 0, 0};
uint32_t gSamplesMode[3] = {0, 0, 0};

uint32_t gLastControlMs = 0, gLastLogMs = 0, gLastPowerMs = 0;
uint32_t gModeChangedMs = 0;
bool     gSettling = true;
bool     gDriversEnabled = true;
bool     gHoming = false;
String   gCurrentFile = "";

float gVolts = 0, gAmps = 0, gWatts = 0, gTempC = NAN;
float gSunAz = 0, gSunEl = 0;
bool  gTempPending = false;
uint32_t gTempReqMs = 0;

static inline double d2r(double d) { return d * M_PI / 180.0; }
static inline double r2d(double r) { return r * 180.0 / M_PI; }

double julianDay(int Y, int M, int D, double hourUTC) {
  if (M <= 2) { Y -= 1; M += 12; }
  int A = Y / 100;
  int B = 2 - A + A / 4;
  double jd = floor(365.25 * (Y + 4716)) + floor(30.6001 * (M + 1))
              + D + B - 1524.5;
  return jd + hourUTC / 24.0;
}

void solarPosition(const DateTime& localNow, float& altDeg, float& aziDeg) {
  double hourLocal = localNow.hour() + localNow.minute() / 60.0
                     + localNow.second() / 3600.0;
  double hourUTC   = hourLocal - TZ_OFFSET_HOURS;
  int Y = localNow.year(), M = localNow.month(), D = localNow.day();

  if (hourUTC < 0)  { hourUTC += 24.0; DateTime p = localNow - TimeSpan(86400);
                      Y = p.year(); M = p.month(); D = p.day(); }
  if (hourUTC >= 24){ hourUTC -= 24.0; DateTime n = localNow + TimeSpan(86400);
                      Y = n.year(); M = n.month(); D = n.day(); }

  double JD = julianDay(Y, M, D, hourUTC);
  double JC = (JD - 2451545.0) / 36525.0;

  double L0 = fmod(280.46646 + JC * (36000.76983 + JC * 0.0003032), 360.0);
  if (L0 < 0) L0 += 360.0;
  double Ma = 357.52911 + JC * (35999.05029 - 0.0001537 * JC);
  double ec = 0.016708634 - JC * (0.000042037 + 0.0000001267 * JC);

  double Ctr = sin(d2r(Ma))       * (1.914602 - JC * (0.004817 + 0.000014 * JC))
             + sin(d2r(2 * Ma))   * (0.019993 - 0.000101 * JC)
             + sin(d2r(3 * Ma))   *  0.000289;

  double trueLong = L0 + Ctr;
  double appLong  = trueLong - 0.00569
                    - 0.00478 * sin(d2r(125.04 - 1934.136 * JC));

  double meanObl  = 23.0 + (26.0 + ((21.448 - JC * (46.815 + JC *
                    (0.00059 - JC * 0.001813)))) / 60.0) / 60.0;
  double oblCorr  = meanObl + 0.00256 * cos(d2r(125.04 - 1934.136 * JC));

  double decl = r2d(asin(sin(d2r(oblCorr)) * sin(d2r(appLong))));

  double vary = tan(d2r(oblCorr / 2.0)) * tan(d2r(oblCorr / 2.0));
  double eqTime = 4.0 * r2d(
        vary * sin(2.0 * d2r(L0))
      - 2.0 * ec * sin(d2r(Ma))
      + 4.0 * ec * vary * sin(d2r(Ma)) * cos(2.0 * d2r(L0))
      - 0.5 * vary * vary * sin(4.0 * d2r(L0))
      - 1.25 * ec * ec * sin(2.0 * d2r(Ma)));

  double minutesLocal = hourLocal * 60.0;
  double trueSolarTime = fmod(minutesLocal + eqTime
                              + 4.0 * SITE_LONGITUDE
                              - 60.0 * TZ_OFFSET_HOURS, 1440.0);
  if (trueSolarTime < 0) trueSolarTime += 1440.0;

  double hourAngle = trueSolarTime / 4.0 - 180.0;

  double latR = d2r(SITE_LATITUDE), decR = d2r(decl), haR = d2r(hourAngle);
  double cosZen = sin(latR) * sin(decR) + cos(latR) * cos(decR) * cos(haR);
  cosZen = constrain(cosZen, -1.0, 1.0);
  double zen = acos(cosZen);
  double elev = 90.0 - r2d(zen);

  if (elev <= 85.0 && elev > -0.575) {
    double refr;
    double te = tan(d2r(elev));
    if (elev > 5.0)
      refr = 58.1 / te - 0.07 / pow(te, 3) + 0.000086 / pow(te, 5);
    else
      refr = 1735.0 + elev * (-518.2 + elev * (103.4
                     + elev * (-12.79 + elev * 0.711)));
    elev += refr / 3600.0;
  }

  double azi;
  double sinZen = sin(zen);
  if (fabs(sinZen) < 1e-9) {
    azi = 180.0;
  } else {
    double c = (sin(latR) * cos(zen) - sin(decR)) / (cos(latR) * sinZen);
    c = constrain(c, -1.0, 1.0);
    double ac = r2d(acos(c));
    azi = (hourAngle > 0.0) ? fmod(ac + 180.0, 360.0)
                            : fmod(540.0 - ac, 360.0);
  }
  if (azi < 0) azi += 360.0;

  altDeg = (float)elev;
  aziDeg = (float)azi;
}

float cosIncidence(float panelAzCompass, float panelEl,
                   float sunAzCompass, float sunEl) {
  double pe = d2r(panelEl), se = d2r(sunEl);
  double da = d2r((double)panelAzCompass - (double)sunAzCompass);
  double c = sin(pe) * sin(se) + cos(pe) * cos(se) * cos(da);
  return (float)constrain(c, -1.0, 1.0);
}

#if ENCODER_TYPE == 0

bool muxSelect(uint8_t ch) {
  if (ch > 7) return false;
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)(1 << ch));
  return (Wire.endTransmission() == 0);
}

void muxDisableAll() {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

bool as5600ReadRaw(float& deg) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write((uint8_t)0x0C);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)AS5600_ADDR, (uint8_t)2) != 2) return false;
  uint16_t hi = Wire.read(), lo = Wire.read();
  uint16_t raw = ((hi << 8) | lo) & 0x0FFF;
  deg = raw * (360.0f / 4096.0f);
  return true;
}

bool as5600MagnetOK() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write((uint8_t)0x0B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)AS5600_ADDR, (uint8_t)1) != 1) return false;
  uint8_t st = Wire.read();
  return (st & 0x20) != 0;
}

#else

static const int8_t QUAD_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

volatile int32_t  gAzCount = 0,  gElCount = 0;
volatile uint8_t  gAzState = 0,  gElState = 0;
volatile uint32_t gAzGlitch = 0, gElGlitch = 0;

void IRAM_ATTR isrAz() {
  uint8_t s = (uint8_t)((digitalRead(PIN_ENC_AZ_A) << 1)
                       | digitalRead(PIN_ENC_AZ_B));
  int8_t d = QUAD_TABLE[(gAzState << 2) | s];
  if (d == 0 && s != gAzState) gAzGlitch++;
  gAzCount += d;
  gAzState = s;
}

void IRAM_ATTR isrEl() {
  uint8_t s = (uint8_t)((digitalRead(PIN_ENC_EL_A) << 1)
                       | digitalRead(PIN_ENC_EL_B));
  int8_t d = QUAD_TABLE[(gElState << 2) | s];
  if (d == 0 && s != gElState) gElGlitch++;
  gElCount += d;
  gElState = s;
}

void quadratureBegin() {

  pinMode(PIN_ENC_AZ_A, (PIN_ENC_AZ_A >= 34) ? INPUT : INPUT_PULLUP);
  pinMode(PIN_ENC_AZ_B, (PIN_ENC_AZ_B >= 34) ? INPUT : INPUT_PULLUP);
  pinMode(PIN_ENC_EL_A, (PIN_ENC_EL_A >= 34) ? INPUT : INPUT_PULLUP);
  pinMode(PIN_ENC_EL_B, (PIN_ENC_EL_B >= 34) ? INPUT : INPUT_PULLUP);

  gAzState = (uint8_t)((digitalRead(PIN_ENC_AZ_A) << 1)
                      | digitalRead(PIN_ENC_AZ_B));
  gElState = (uint8_t)((digitalRead(PIN_ENC_EL_A) << 1)
                      | digitalRead(PIN_ENC_EL_B));

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_AZ_A), isrAz, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_AZ_B), isrAz, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_EL_A), isrEl, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_EL_B), isrEl, CHANGE);
}
#endif

static float wrapNear(float target, float ref) {
  if (isnan(target) || isnan(ref)) return target;
  float d = target - ref;
  d -= 360.0f * floorf((d + 180.0f) / 360.0f);
  return ref + d;
}

static void unwrap(float raw, float& lastRaw, float& cont) {
  float d = raw - lastRaw;
  if (d >  180.0f) d -= 360.0f;
  if (d < -180.0f) d += 360.0f;
  cont += d;
  lastRaw = raw;
}

bool readEncoders(float& azDeg, float& elDeg) {

#if ENCODER_TYPE == 0

  float rawAz = 0, rawEl = 0;
  bool okAz = false, okEl = false;

  if (muxSelect(MUX_CH_AZ)) okAz = as5600ReadRaw(rawAz);
  if (muxSelect(MUX_CH_EL)) okEl = as5600ReadRaw(rawEl);
  muxDisableAll();

  if (!okAz || !okEl) {
    if (gEncFailStreak < 65000) gEncFailStreak++;
    return false;
  }
  gEncFailStreak = 0;

  if (AZ_ENC_INVERT) rawAz = 360.0f - rawAz;
  if (EL_ENC_INVERT) rawEl = 360.0f - rawEl;

  if (!gEncInit) {
    gAzLastRaw = rawAz;    gElLastRaw = rawEl;
    gAzContinuous = rawAz; gElContinuous = rawEl;
    gEncInit = true;
  } else {
    unwrap(rawAz, gAzLastRaw, gAzContinuous);
    unwrap(rawEl, gElLastRaw, gElContinuous);
  }

#elif ENCODER_TYPE == 1

  if (gEncDeclaredDead) {
    if (gEncFailStreak < 65000) gEncFailStreak++;
    return false;
  }
  int32_t cAz = gAzCount;
  int32_t cEl = gElCount;

  gAzContinuous = (AZ_ENC_INVERT ? -cAz : cAz) / AZ_COUNTS_PER_DEG;
  gElContinuous = (EL_ENC_INVERT ? -cEl : cEl) / EL_COUNTS_PER_DEG;
  gEncInit = true;
  gEncFailStreak = 0;

#else

  #if USE_ENCODER_VERIFY
    int32_t cAz = gAzCount;
    int32_t cEl = gElCount;
    gAzEncPos = (AZ_ENC_INVERT ? -cAz : cAz) / AZ_COUNTS_PER_DEG - gAzEncOffset;
    gElEncPos = (EL_ENC_INVERT ? -cEl : cEl) / EL_COUNTS_PER_DEG - gElEncOffset;
    gAzSlip = gAzCommanded - gAzEncPos;
    gElSlip = gElCommanded - gElEncPos;
  #endif
  gAzContinuous = gAzCommanded + gAzOffsetDeg;
  gElContinuous = gElCommanded + gElOffsetDeg;
  gEncInit = true;
  gEncFailStreak = 0;
#endif

  azDeg = gAzContinuous - gAzOffsetDeg;
  elDeg = gElContinuous - gElOffsetDeg;
  return true;
}

void setDrivers(bool on) {
  gDriversEnabled = on;
  digitalWrite(PIN_AZ_EN, on ? LOW : HIGH);
  digitalWrite(PIN_EL_EN, on ? LOW : HIGH);
}

void pulseSteps(uint8_t stepPin, uint8_t dirPin, bool dirHigh, uint32_t n) {
  digitalWrite(dirPin, dirHigh ? HIGH : LOW);
  delayMicroseconds(5);
  for (uint32_t i = 0; i < n; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(gStepPulseUs / 2);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(gStepPulseUs / 2);
    if ((i & 0x3F) == 0x3F) yield();
  }
}

float moveAxis(bool isAzimuth, float deltaDeg) {
  if (!gDriversEnabled || isnan(deltaDeg)) return 0.0f;
#if USE_LIMIT_SWITCHES

  {
    float homeDir = isAzimuth ? AZ_HOME_DIR : EL_HOME_DIR;
    uint8_t lpin  = isAzimuth ? PIN_LIMIT_AZ : PIN_LIMIT_EL;
    if ((deltaDeg * homeDir > 0.0f) &&
        (digitalRead(lpin) == (LIMIT_ACTIVE_LOW ? LOW : HIGH))) {
      return 0.0f;
    }
  }
#endif
  float spd   = isAzimuth ? AZ_STEPS_PER_DEG : EL_STEPS_PER_DEG;
  bool  inv   = isAzimuth ? AZ_INVERT_DIR    : EL_INVERT_DIR;
  uint8_t sp  = isAzimuth ? PIN_AZ_STEP      : PIN_EL_STEP;
  uint8_t dp  = isAzimuth ? PIN_AZ_DIR       : PIN_EL_DIR;

  long steps = lroundf(deltaDeg * spd);
  if (steps == 0) return 0.0f;

  bool dirHigh = (steps > 0);
  if (inv) dirHigh = !dirHigh;
  pulseSteps(sp, dp, dirHigh, (uint32_t)labs(steps));

  float moved = steps / spd;
  uint8_t mi = (gActiveMode < 3) ? gActiveMode : 0;
  if (isAzimuth) gMotionCostAz += fabs(moved);
  else           gMotionCostEl += fabs(moved);
  if (!gSettling) gMotionMode[mi] += fabs(moved);
  return moved;
}

#if USE_LIMIT_SWITCHES

bool limitPressed(uint8_t pin) {
  bool a = (digitalRead(pin) == (LIMIT_ACTIVE_LOW ? LOW : HIGH));
  if (!a) return false;
  delayMicroseconds(2500);
  return (digitalRead(pin) == (LIMIT_ACTIVE_LOW ? LOW : HIGH));
}

bool limitPressedAxis(bool isAz) {
  return limitPressed(isAz ? PIN_LIMIT_AZ : PIN_LIMIT_EL);
}

bool homeAxis(bool isAz) {
  const char* name = isAz ? "azimuth" : "elevation";
  float dir  = isAz ? AZ_HOME_DIR : EL_HOME_DIR;
  float span = isAz ? (AZ_MAX_DEG - AZ_MIN_DEG) : (EL_MAX_DEG - EL_MIN_DEG);

  if (!gDriversEnabled) {
    Serial.println(F("homing needs the drivers enabled - send e1"));
    return false;
  }

  uint32_t saved = gStepPulseUs;
  gStepPulseUs = HOME_PULSE_US;
  Serial.printf("Homing %s...\n", name);

  if (limitPressedAxis(isAz)) moveAxis(isAz, -dir * HOME_BACKOFF_DEG);

  float travelled = 0.0f;
  bool found = false;
  while (travelled < span + HOME_MARGIN_DEG) {
    if (limitPressedAxis(isAz)) { found = true; break; }
    moveAxis(isAz, dir * HOME_STEP_DEG);
    travelled += HOME_STEP_DEG;
    yield();
  }
  if (!found) {
    gStepPulseUs = saved;
    Serial.printf("HOMING FAILED on %s: travelled %.0f deg without finding "
                  "the switch. Check wiring and HOME_DIR.\n", name, travelled);
    return false;
  }

  moveAxis(isAz, -dir * HOME_BACKOFF_DEG);
  delay(250);
  travelled = 0.0f; found = false;
  while (travelled < HOME_BACKOFF_DEG * 2.0f) {
    if (limitPressedAxis(isAz)) { found = true; break; }
    moveAxis(isAz, dir * HOME_FINE_DEG);
    travelled += HOME_FINE_DEG;
    yield();
  }
  gStepPulseUs = saved;
  if (!found) {
    Serial.printf("HOMING FAILED on %s: switch did not repeat.\n", name);
    return false;
  }

  if (isAz) gAzCommanded = AZ_HOME_DEG;
  else      gElCommanded = EL_HOME_DEG;

#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY

  if (isAz) { gAzCount = 0; gAzEncOffset = -AZ_HOME_DEG; gAzSlip = 0; }
  else      { gElCount = 0; gElEncOffset = -EL_HOME_DEG; gElSlip = 0; }
#endif

  Serial.printf("%s homed at %.2f deg\n", name,
                isAz ? gAzCommanded : gElCommanded);
  return true;
}

bool homeAll() {
  bool ok = homeAxis(false);
  ok = homeAxis(true) && ok;
  gHomed = ok;
  Serial.println(ok ? F("HOMED - position is now absolute")
                    : F("HOMING INCOMPLETE - position is NOT trustworthy"));
  return ok;
}
#endif

float controlAxis(bool isAzimuth, float target, float measured, float dt_s) {
  if (isnan(target) || isnan(measured)) return 0.0f;
  float lo = isAzimuth ? AZ_MIN_DEG : EL_MIN_DEG;
  float hi = isAzimuth ? AZ_MAX_DEG : EL_MAX_DEG;
  float spd = isAzimuth ? AZ_STEPS_PER_DEG : EL_STEPS_PER_DEG;
  target = constrain(target, lo, hi);

  float err = target - measured;
  if (fabs(err) < DEADBAND_DEG) return 0.0f;

  float kp = isAzimuth ? KP_AZ : KP_EL;
  float cmd = kp * err;

  float maxStep = MAX_RATE_DPS * dt_s;
  cmd = constrain(cmd, -maxStep, maxStep);

  float predicted = constrain(measured + cmd, lo, hi);
  cmd = predicted - measured;
  if (fabs(cmd) < (1.0f / spd)) return 0.0f;

  return moveAxis(isAzimuth, cmd);
}

Mode resolveActiveMode(const DateTime& now) {
  if (gMode != MODE_INTERLEAVE) return gMode;
  uint32_t minutesOfDay = (uint32_t)now.hour() * 60UL + now.minute();
  uint8_t slot = (minutesOfDay / INTERLEAVE_MINUTES) % 3;
  return (Mode)slot;
}

#if USE_STATUS_LED
uint8_t  gLedPulses = 0;
bool     gLedOn     = false;
uint32_t gLedNextMs = 0;

void ledPulse(uint8_t n) { gLedPulses = n; }

void ledService() {
  uint32_t now = millis();
  if ((int32_t)(now - gLedNextMs) < 0) return;
  if (gLedOn) {
    digitalWrite(PIN_STATUS_LED, LOW);
    gLedOn = false;
    gLedNextMs = now + 140;
  } else if (gLedPulses > 0) {
    digitalWrite(PIN_STATUS_LED, HIGH);
    gLedOn = true;
    gLedPulses--;
    gLedNextMs = now + 90;
  }
}
#else
void ledPulse(uint8_t) {}
void ledService() {}
#endif

String fileNameFor(const DateTime& t) {
  char b[20];
  snprintf(b, sizeof(b), "/%04d%02d%02d.csv", t.year(), t.month(), t.day());
  return String(b);
}

static const char* CSV_HEADER =
  "timestamp,mode,settling,sun_az,sun_el,sun_az_axis,az_target,el_target,"
  "az_meas,el_meas,enc_ok,err_az,err_el,inc_deg,cos_inc,voltage_V,"
  "current_A,power_W,energy_Wh,Cmotion_az_deg,Cmotion_el_deg,temp_C,"
  "homed,az_enc,el_enc,slip_az,slip_el";

void ensureLogFile(const DateTime& t) {
  if (!gHasSD) return;
  String fn = fileNameFor(t);
  if (fn == gCurrentFile) return;
  gCurrentFile = fn;
  if (!SD.exists(fn)) {
    File f = SD.open(fn, FILE_WRITE);
    if (f) { f.println(CSV_HEADER); f.close(); }
  }
}

void writeLogRow(const DateTime& t, float azM, float elM,
                 float errAz, float errEl, float sunAzAxis) {
  char ts[24];
  snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());

  float panelAzCompass = fmodf(azM, 360.0f);
  if (panelAzCompass < 0) panelAzCompass += 360.0f;
  float ci  = cosIncidence(panelAzCompass, elM, gSunAz, gSunEl);
  float inc = r2d(acos((double)ci));

#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY
  float azEnc = gAzEncPos, elEnc = gElEncPos, slAz = gAzSlip, slEl = gElSlip;
#else
  float azEnc = 0, elEnc = 0, slAz = 0, slEl = 0;
#endif

  char line[400];
  snprintf(line, sizeof(line),
    "%s,%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.3f,"
    "%.3f,%.5f,%.4f,%.5f,%.5f,%.6f,%.3f,%.3f,%.2f,%d,%.2f,%.2f,%.2f,%.2f",
    ts, MODE_NAME[gActiveMode], gSettling ? 1 : 0,
    gSunAz, gSunEl, sunAzAxis, gAzTarget, gElTarget,
    azM, elM, gEncOK ? 1 : 0, errAz, errEl,
    inc, ci,
    gVolts, gAmps, gWatts, gEnergy_Wh,
    gMotionCostAz, gMotionCostEl,
    isnan(gTempC) ? -127.0 : (double)gTempC,
    gHomed ? 1 : 0, azEnc, elEnc, slAz, slEl);

  bool sdOk = false;
  if (gHasSD) {
    ensureLogFile(t);
    File f = SD.open(gCurrentFile, FILE_APPEND);
    if (f) { f.println(line); f.close(); sdOk = true; }
  }
  Serial.println(line);

  if (!gTimeValid)   ledPulse(5);
  else if (sdOk)     ledPulse(1);
  else               ledPulse(2);
}

void readPower() {
  uint32_t nowMs = millis();
  if (gHasINA) {

    gVolts = ina219.getBusVoltage_V()
           + (ina219.getShuntVoltage_mV() / 1000.0f);
    gAmps  = ina219.getCurrent_mA() / 1000.0f;
    gWatts = gVolts * gAmps;
    if (isnan(gWatts) || gWatts < 0) gWatts = 0;
  }
  if (gLastPowerMs != 0) {
    double dt_h = (double)(nowMs - gLastPowerMs) / 3600000.0;
    double dE = gWatts * dt_h;
    gEnergy_Wh += dE;
    if (!gSettling) {
      uint8_t mi = (gActiveMode < 3) ? gActiveMode : 0;
      gEnergyMode[mi] += dE;
    }
  }
  gLastPowerMs = nowMs;
}

void tempKick() {
  if (!gHasTemp || gTempPending) return;
  tempSensor.requestTemperatures();
  gTempPending = true;
  gTempReqMs = millis();
}

void tempPoll() {
  if (!gTempPending) return;
  if (millis() - gTempReqMs < 450) return;
  float c = tempSensor.getTempCByIndex(0);
  if (c > -100.0f && c < 150.0f) gTempC = c;
  gTempPending = false;
}

void printHelp() {
  Serial.println(F("\n--- COMMANDS ---"));
  Serial.println(F(" m0 fixed | m1 open-loop | m2 closed-loop | m3 interleave"));
  Serial.println(F(" z  zero both axes here   za / ze  zero one axis"));
  Serial.println(F(" h  drive to (0,0)        s  status + per-mode summary"));
#if USE_LIMIT_SWITCHES
  Serial.println(F(" hm home against limit switches (do this before a run)"));
  Serial.println(F(" l  read the limit switches right now"));
#endif
  Serial.println(F(" r  reset accumulators    e0/e1  disable/enable drivers"));
  Serial.println(F(" t YYYY-MM-DD HH:MM:SS    set RTC (local time)"));
  Serial.println(F("----------------\n"));
}

void printStatus() {
  Serial.println(F("\n===== STATUS ====="));
  if (gTimeValid) {
    DateTime n = nowLocal();
    Serial.printf("Time      : %04d-%02d-%02d %02d:%02d:%02d (local, %s)\n",
      n.year(), n.month(), n.day(), n.hour(), n.minute(), n.second(),
      gHasRTC ? "DS3231" : "soft clock - lost on reset");
  } else {
    Serial.println(F("Time      : NOT SET - send  t YYYY-MM-DD HH:MM:SS"));
  }
  Serial.printf("Mode      : %s (active: %s)%s\n",
                MODE_NAME[gMode], MODE_NAME[gActiveMode],
                gSettling ? "  [SETTLING]" : "");
  Serial.printf("Sun       : az %.2f  el %.2f\n", gSunAz, gSunEl);
  Serial.printf("Target    : az %.2f  el %.2f\n", gAzTarget, gElTarget);
  Serial.printf("Measured  : az %.2f  el %.2f  (enc %s, fails %u)\n",
                gAzMeas, gElMeas, gEncOK ? "ok" : "FAIL", gEncFailStreak);
#if ENCODER_TYPE >= 1

  Serial.printf("Enc state : %s   stall ticks %u/%u\n",
                gEncDeclaredDead ? "DECLARED DEAD" : "live",
                gStallTicks, STALL_TICKS_MAX);
  Serial.printf("Counts    : az %ld  el %ld   glitches az %u el %u\n",
                (long)gAzCount, (long)gElCount,
                (unsigned)gAzGlitch, (unsigned)gElGlitch);
#endif
  Serial.printf("Commanded : az %.2f  el %.2f   homed %s\n",
                gAzCommanded, gElCommanded, gHomed ? "YES" : "NO - send hm");
#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY
  Serial.printf("Slip      : az %.2f  el %.2f deg   corrections %u\n",
                gAzSlip, gElSlip, (unsigned)gSlipCorrections);
#endif
#if USE_LIMIT_SWITCHES
  Serial.printf("Limits    : az %s  el %s\n",
                limitPressed(PIN_LIMIT_AZ) ? "CLOSED" : "open",
                limitPressed(PIN_LIMIT_EL) ? "CLOSED" : "open");
#endif
  Serial.printf("Power     : %.3f V  %.4f A  %.4f W   Temp %.2f C\n",
                gVolts, gAmps, gWatts, gTempC);
  Serial.printf("Energy    : %.6f Wh   Motion az %.1f el %.1f deg\n",
                gEnergy_Wh, gMotionCostAz, gMotionCostEl);

  Serial.println(F("\n mode    n     E(Wh)     C(deg)   MAEaz  MAEel  RMSaz  RMSel"));
  for (uint8_t i = 0; i < 3; i++) {
    uint32_t n = gSamplesMode[i];
    double maeA = n ? gAbsErrAzMode[i] / n : 0.0;
    double maeE = n ? gAbsErrElMode[i] / n : 0.0;
    double rmsA = n ? sqrt(gSqErrAzMode[i] / n) : 0.0;
    double rmsE = n ? sqrt(gSqErrElMode[i] / n) : 0.0;
    Serial.printf(" %-7s %-5u %9.5f %9.1f %6.2f %6.2f %6.2f %6.2f\n",
      MODE_NAME[i], n, gEnergyMode[i], gMotionMode[i],
      maeA, maeE, rmsA, rmsE);
  }
  Serial.printf("\nPeripherals: INA %d RTC %d SD %d TEMP %d ENC %d/%d trust %d\n",
    gHasINA, gHasRTC, gHasSD, gHasTemp, gHasEncAz, gHasEncEl, gEncTrustworthy);
  Serial.printf("Log file  : %s\n", gCurrentFile.c_str());
  Serial.println(F("==================\n"));
}

void zeroAxis(bool az, bool el) {
  float a, e;
  gEncInit = false;
  if (!readEncoders(a, e)) {
    Serial.println(F("ZERO FAILED - encoder read error, offsets unchanged"));
    return;
  }

#if ENCODER_TYPE == 0

  if (az) { gAzOffsetDeg = gAzContinuous; gAzCommanded = 0.0f;
            prefs.putFloat("azoff", gAzOffsetDeg); }
  if (el) { gElOffsetDeg = gElContinuous; gElCommanded = 0.0f;
            prefs.putFloat("eloff", gElOffsetDeg); }
  Serial.printf("Zeroed. az_off=%.3f el_off=%.3f (saved to flash)\n",
                gAzOffsetDeg, gElOffsetDeg);
#else

  gEncDeclaredDead = false; gStallTicks = 0; gLastCmdMag = 0.0f;
  gEncTrustworthy = true; gPrevAzMeas = 0.0f; gPrevElMeas = 0.0f;

  if (az && el) gHomed = true;
#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY
  if (az) { gAzEncOffset = 0.0f; gAzSlip = 0.0f; }
  if (el) { gElEncOffset = 0.0f; gElSlip = 0.0f; }
#endif
  if (az) { gAzCount = 0; gAzContinuous = 0.0f;
            gAzOffsetDeg = 0.0f; gAzCommanded = 0.0f; gAzGlitch = 0; }
  if (el) { gElCount = 0; gElContinuous = 0.0f;
            gElOffsetDeg = 0.0f; gElCommanded = 0.0f; gElGlitch = 0; }
  Serial.println(F("Counters zeroed here. NOT saved - re-zero after every "
                   "power cycle, before starting a run."));
#endif
}

void resetAccumulators() {
  gEnergy_Wh = 0; gMotionCostAz = 0; gMotionCostEl = 0;
  for (uint8_t i = 0; i < 3; i++) {
    gEnergyMode[i] = gMotionMode[i] = 0;
    gAbsErrAzMode[i] = gAbsErrElMode[i] = 0;
    gSqErrAzMode[i] = gSqErrElMode[i] = 0;
    gSamplesMode[i] = 0;
  }
  gLastPowerMs = millis();
  Serial.println(F("accumulators reset"));
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println(F("\n\n=== DUAL-AXIS SOLAR TRACKER v10 ==="));

  pinMode(PIN_AZ_STEP, OUTPUT); pinMode(PIN_AZ_DIR, OUTPUT);
  pinMode(PIN_AZ_EN,   OUTPUT);
  pinMode(PIN_EL_STEP, OUTPUT); pinMode(PIN_EL_DIR, OUTPUT);
  pinMode(PIN_EL_EN,   OUTPUT);
  digitalWrite(PIN_AZ_STEP, LOW); digitalWrite(PIN_EL_STEP, LOW);
  setDrivers(true);
#if USE_STATUS_LED
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);
#endif

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);

  prefs.begin("tracker", false);
#if ENCODER_TYPE == 0
  gAzOffsetDeg = prefs.getFloat("azoff", 0.0f);
  gElOffsetDeg = prefs.getFloat("eloff", 0.0f);
#else

  gAzOffsetDeg = 0.0f;
  gElOffsetDeg = 0.0f;
#endif

  if (ina219.begin()) {

    ina219.setCalibration_32V_1A();
    gHasINA = true;  Serial.println(F("INA219  OK"));
  } else Serial.println(F("INA219  FAIL"));

  if (rtc.begin()) {
    gHasRTC = true;
    if (rtc.lostPower()) {
      Serial.println(F("RTC lost power - set it with: t YYYY-MM-DD HH:MM:SS"));
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
    Serial.println(F("DS3231  OK"));
    gTimeValid = !rtc.lostPower();
  } else {

#if USE_HARDCODED_BOOT_TIME
    setSoftClock(DateTime(BOOT_YEAR, BOOT_MONTH, BOOT_DAY,
                          BOOT_HOUR, BOOT_MIN, BOOT_SEC));
    const char* src = "hardcoded BOOT_ constants";
#else
    setSoftClock(DateTime(F(__DATE__), F(__TIME__)));
    const char* src = "compile time";
#endif
    gTimeValid = true;
    DateTime seed = nowLocal();
    Serial.println(F("DS3231  not found - running on the software clock."));
    Serial.printf("        Assuming it is now %04d-%02d-%02d %02d:%02d:%02d "
                  "(%s)\n", seed.year(), seed.month(), seed.day(),
                  seed.hour(), seed.minute(), seed.second(), src);
    Serial.println(F("        The board believes this absolutely. If it is "
                     "not true, every sun angle today is wrong."));
    Serial.println(F("        Send t YYYY-MM-DD HH:MM:SS to correct it."));
  }

  tempSensor.begin();
  tempSensor.setResolution(11);
  tempSensor.setWaitForConversion(false);
  gHasTemp = (tempSensor.getDeviceCount() > 0);
  Serial.println(gHasTemp ? F("DS18B20 OK") : F("DS18B20 FAIL"));

#if ENCODER_TYPE == 0
  if (muxSelect(MUX_CH_AZ)) gHasEncAz = as5600MagnetOK();
  if (muxSelect(MUX_CH_EL)) gHasEncEl = as5600MagnetOK();
  muxDisableAll();
  gEncTrustworthy = gHasEncAz && gHasEncEl;
  Serial.printf("AS5600 az %s, el %s\n",
    gHasEncAz ? "OK" : "NO MAGNET/FAIL",
    gHasEncEl ? "OK" : "NO MAGNET/FAIL");
  if (!gEncTrustworthy) {
    Serial.println(F("Encoder not trustworthy - CLOSED mode will fall back "
                     "to dead reckoning. Check magnet spacing (0.5-3 mm)."));
    if (gMode == MODE_CLOSED) gMode = MODE_OPEN_LOOP;
  }
#elif ENCODER_TYPE == 1
  quadratureBegin();

  gHasEncAz = gHasEncEl = gEncTrustworthy = true;
  Serial.printf("Quadrature encoders armed: az %.0f P/R (%.3f deg/count), "
                "el %.0f P/R (%.3f deg/count)\n",
                ENC_AZ_PPR, 1.0f / AZ_COUNTS_PER_DEG,
                ENC_EL_PPR, 1.0f / EL_COUNTS_PER_DEG);
  Serial.println(F("INCREMENTAL: position is RELATIVE. Aim the panel North "
                   "and level, then send 'z' before every run."));
#else
  gHasEncAz = gHasEncEl = gEncTrustworthy = true;
  Serial.printf("Position source: STEPPER dead reckoning, %.3f steps/deg "
                "(%.4f deg per step)\n",
                AZ_STEPS_PER_DEG, 1.0f / AZ_STEPS_PER_DEG);
  #if USE_ENCODER_VERIFY
    quadratureBegin();
    Serial.printf("Slip check: KY-040 at %.3f deg/count, corrects above "
                  "%.1f deg\n", 1.0f / AZ_COUNTS_PER_DEG, SLIP_CORRECT_DEG);
  #else
    Serial.println(F("Slip check: DISABLED (USE_ENCODER_VERIFY 0)"));
  #endif
#endif

#if USE_LIMIT_SWITCHES
  pinMode(PIN_LIMIT_AZ, INPUT_PULLUP);
  pinMode(PIN_LIMIT_EL, INPUT_PULLUP);
  Serial.printf("Limit switches on GPIO%d/%d: az %s, el %s\n",
                PIN_LIMIT_AZ, PIN_LIMIT_EL,
                limitPressed(PIN_LIMIT_AZ) ? "CLOSED" : "open",
                limitPressed(PIN_LIMIT_EL) ? "CLOSED" : "open");
#endif

  sdSPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (SD.begin(PIN_SD_CS, sdSPI, 4000000)) {
    gHasSD = true; Serial.println(F("microSD OK"));
  } else Serial.println(F("microSD FAIL - serial logging only"));

  if (readEncoders(gAzMeas, gElMeas)) {
    gEncOK = true;
    gAzCommanded = gAzMeas;
    gElCommanded = gElMeas;
    Serial.printf("Start position: az %.2f el %.2f\n", gAzMeas, gElMeas);
  } else {
    Serial.println(F("Encoder read failed at boot - assuming (0,0)"));
  }

  tempKick();
  readPower();
#if USE_STATUS_LED
  Serial.printf("Status LED on GPIO%d: 1 flash per logged row = healthy, "
                "2 = SD write failed, 5 = clock not set\n", PIN_STATUS_LED);
#endif
  printHelp();
  Serial.println(CSV_HEADER);

#if USE_LIMIT_SWITCHES && HOME_ON_BOOT
  homeAll();
#elif USE_LIMIT_SWITCHES
  Serial.println(F("\nNOT HOMED. Send 'hm' to home against the switches, "
                   "or aim the panel by hand and send 'z'."));
#endif

  uint32_t t0 = millis();
  gLastControlMs = t0;
  gLastLogMs     = t0;
  gModeChangedMs = t0;
}

void setMode(Mode m) {
  if (m == MODE_CLOSED && !gEncTrustworthy) {
    Serial.println(F("refusing CLOSED: no magnet detected on both encoders"));
    return;
  }
  if (m != MODE_FIXED && !gTimeValid) {
    Serial.println(F("refusing tracking modes: clock not set. "
                     "Send  t YYYY-MM-DD HH:MM:SS  first."));
    return;
  }
  gMode = m;
  Serial.printf("mode %s\n", MODE_NAME[m]);
}

void handleSerial() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n');
  c.trim();
  if (c.length() == 0) return;

  if      (c == "m0") setMode(MODE_FIXED);
  else if (c == "m1") setMode(MODE_OPEN_LOOP);
  else if (c == "m2") setMode(MODE_CLOSED);
  else if (c == "m3") setMode(MODE_INTERLEAVE);
  else if (c == "z")  zeroAxis(true, true);
  else if (c == "za") zeroAxis(true, false);
  else if (c == "ze") zeroAxis(false, true);
  else if (c == "s")  printStatus();
  else if (c == "e0") { setDrivers(false); Serial.println(F("drivers OFF")); }
  else if (c == "e1") { setDrivers(true);  Serial.println(F("drivers ON")); }
  else if (c == "?")  printHelp();
  else if (c == "r")  resetAccumulators();
  else if (c == "h")  { gHoming = true;
                        Serial.println(F("driving to (0,0) - rate limited")); }
#if USE_LIMIT_SWITCHES
  else if (c == "hm") homeAll();
  else if (c == "l")  Serial.printf("limits: az %s  el %s\n",
                        limitPressed(PIN_LIMIT_AZ) ? "CLOSED" : "open",
                        limitPressed(PIN_LIMIT_EL) ? "CLOSED" : "open");
#endif
  else if (c.startsWith("t ")) {
    int Y, M, D, h, m, s;
    if (sscanf(c.c_str() + 2, "%d-%d-%d %d:%d:%d",
               &Y, &M, &D, &h, &m, &s) == 6) {
      DateTime dt(Y, M, D, h, m, s);
      if (gHasRTC) { rtc.adjust(dt); Serial.println(F("DS3231 set")); }
      else { setSoftClock(dt);
             Serial.println(F("Soft clock set. It will be LOST on reset - "
                              "re-send this after every power cycle.")); }
      gTimeValid = true;
      DateTime chk = nowLocal();
      Serial.printf("Clock reads back: %04d-%02d-%02d %02d:%02d:%02d\n",
                    chk.year(), chk.month(), chk.day(),
                    chk.hour(), chk.minute(), chk.second());
      solarPosition(chk, gSunEl, gSunAz);
      Serial.printf("Sun right now: az %.2f  el %.2f\n", gSunAz, gSunEl);
      if (gSunEl < -20.0f)
        Serial.println(F("(sun far below horizon - check the date you typed)"));
    } else Serial.println(F("format: t YYYY-MM-DD HH:MM:SS"));
  }
  else Serial.println(F("unknown command - type ? for help"));
}

void loop() {
  handleSerial();
  tempPoll();
  ledService();

  uint32_t nowMs = millis();

  if (nowMs - gLastControlMs >= CONTROL_PERIOD_MS) {
    float dt_s = (nowMs - gLastControlMs) / 1000.0f;
    gLastControlMs = nowMs;

    DateTime now = nowLocal();

    Mode wanted = resolveActiveMode(now);
    if (wanted == MODE_CLOSED && !gEncTrustworthy) wanted = MODE_OPEN_LOOP;
    if (!gTimeValid) wanted = MODE_FIXED;
    if (wanted != gActiveMode) {
      gActiveMode = wanted;
      gModeChangedMs = nowMs;
    }
    gSettling = ((nowMs - gModeChangedMs) < SETTLE_SECONDS * 1000UL);

    gEncOK = readEncoders(gAzMeas, gElMeas);
    if (!gEncOK) { gAzMeas = gAzCommanded; gElMeas = gElCommanded; }

    if (gTimeValid) solarPosition(now, gSunEl, gSunAz);

    bool sunUp = gTimeValid && (gSunEl > SUN_STOW_ELEV_DEG);
    float rawAzTarget;
    if (gHoming) {
      rawAzTarget = 0.0f;
      gElTarget   = 0.0f;
    } else if (gActiveMode == MODE_FIXED || !sunUp) {
      rawAzTarget = FIXED_AZ_DEG;
      gElTarget   = FIXED_EL_DEG;
    } else {

      rawAzTarget = (gSunAz > 180.0f) ? (gSunAz - 360.0f) : gSunAz;
      gElTarget   = gSunEl;
    }

    float azRef = gEncOK ? gAzMeas : gAzCommanded;
    gAzTarget = wrapNear(rawAzTarget, azRef);
    gAzTarget = constrain(gAzTarget, AZ_MIN_DEG, AZ_MAX_DEG);
    gElTarget = constrain(gElTarget, EL_MIN_DEG, EL_MAX_DEG);

    bool useEncoder = (gActiveMode != MODE_OPEN_LOOP) && gEncOK;
    float refAz = useEncoder ? gAzMeas : gAzCommanded;
    float refEl = useEncoder ? gElMeas : gElCommanded;

#if ENCODER_TYPE == 1

    if (!gEncDeclaredDead && gEncOK) {
      float measMag = fabs(gAzMeas - gPrevAzMeas) + fabs(gElMeas - gPrevElMeas);
      if (gLastCmdMag > 0.5f && measMag < 0.2f * gLastCmdMag) {
        if (++gStallTicks >= STALL_TICKS_MAX) {
          gEncDeclaredDead = true;
          gEncTrustworthy  = false;
          gEncOK = false;
          useEncoder = false;
          refAz = gAzCommanded; refEl = gElCommanded;
          Serial.println(F("\n*** ENCODER STALL: commanded motion for "
            "20 s with no count change. Encoder disconnected, unpowered, "
            "or miswired. Falling back to dead reckoning. ***\n"));
        }
      } else if (measMag > 0.0f) {
        gStallTicks = 0;
      }
      gPrevAzMeas = gAzMeas; gPrevElMeas = gElMeas;
    }
#endif

#if ENCODER_TYPE == 2 && USE_ENCODER_VERIFY

    if (gActiveMode == MODE_CLOSED && gHomed) {
      if (fabs(gAzSlip) > SLIP_CORRECT_DEG) {
        gAzCommanded -= gAzSlip;
        gSlipCorrections++;
        Serial.printf("slip correct az %.1f deg\n", gAzSlip);
      }
      if (fabs(gElSlip) > SLIP_CORRECT_DEG) {
        gElCommanded -= gElSlip;
        gSlipCorrections++;
        Serial.printf("slip correct el %.1f deg\n", gElSlip);
      }
      refAz = gAzCommanded; refEl = gElCommanded;
    }
#endif

    float dAz = controlAxis(true,  gAzTarget, refAz, dt_s);
    float dEl = controlAxis(false, gElTarget, refEl, dt_s);
    gAzCommanded += dAz;
    gElCommanded += dEl;

#if ENCODER_TYPE == 1
    gLastCmdMag = fabs(dAz) + fabs(dEl);
#endif

    if (gHoming && fabs(gAzTarget - refAz) < DEADBAND_DEG
                && fabs(gElTarget - refEl) < DEADBAND_DEG) {
      gHoming = false;
      Serial.println(F("home reached"));
    }
  }

  if (nowMs - gLastLogMs >= LOG_PERIOD_MS) {
    gLastLogMs = nowMs;
    readPower();

    DateTime now = nowLocal();

    float azM = gAzCommanded, elM = gElCommanded;
    bool ok = readEncoders(azM, elM);
    gEncOK = ok;
    if (!ok) { azM = gAzCommanded; elM = gElCommanded; }
    gAzMeas = azM; gElMeas = elM;

    float errAz = gAzTarget - azM;
    float errEl = gElTarget - elM;

    if (ok && !gSettling) {
      uint8_t mi = (gActiveMode < 3) ? gActiveMode : 0;
      gAbsErrAzMode[mi] += fabs(errAz);
      gAbsErrElMode[mi] += fabs(errEl);
      gSqErrAzMode[mi]  += (double)errAz * errAz;
      gSqErrElMode[mi]  += (double)errEl * errEl;
      gSamplesMode[mi]++;
    }

    float sunAzAxis = (gSunAz > 180.0f) ? (gSunAz - 360.0f) : gSunAz;
    writeLogRow(now, azM, elM, errAz, errEl, sunAzAxis);

    tempKick();
  }
}
