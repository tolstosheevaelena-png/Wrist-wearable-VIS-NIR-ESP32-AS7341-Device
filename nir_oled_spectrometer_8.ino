/*
  ESP32-C3 SuperMini + VEML7700 (lux) + AS7341 (11-channel spectrometer with LED)
                     + TMP117 (+-0.1 C digital temperature sensor)
                     + 128x64 I2C OLED dashboard (SH1106 or SSD1306)
  -------------------------------------------------------------------------------
  Everything added for the display is marked with  >>> OLED  ...  <<< OLED

  Libraries (Arduino Library Manager):
    - Adafruit VEML7700 Library
    - Adafruit AS7341 Library
    - Adafruit GFX Library        (OLED)
    - Adafruit BusIO (auto-installed dependency)

  Wiring - all sensors AND the OLED on the SAME I2C bus (parallel):
    VIN/VCC -> 3V3      GND -> GND
    SDA -> GPIO 8       SCL -> GPIO 9
  Addresses: VEML7700 = 0x10, AS7341 = 0x39, OLED = 0x3C or 0x3D (auto-detected),
  TMP117 = 0x48 (ADD0 -> GND, default; 0x49 = ADD0 -> V+, 0x4A = ADD0 -> SDA,
  0x4B = ADD0 -> SCL). The code auto-detects 0x48..0x4B, so no change is needed if
  you strap the address pin differently. The TMP117 ALERT pin is not used.

  TMP117 placement: the AS7341 LED heats up the board. Mount the TMP117 away from the
  LED (or thermally coupled to the sample if you want the sample temperature).
  Temperature is shown in the table, saved in CSV, and compared with the temperature
  at which the reference spectrum was stored (AS7341 output drifts with temperature).

  LED: the AS7341 has an internal LED current driver (LDR pin). On the Adafruit
  AS7341 breakout it drives the onboard white LED. Current 4..258 mA (2 mA steps),
  limited here to LED_MAX_MA for safety (the LED gets hot quickly!).
  Optional: an external LED on a GPIO (PWM) - set USE_EXTERNAL_LED 1.

  Measurement modes (key 'm'):
    AMBIENT : LED off, measures ambient light spectrum
    LED     : LED on during measurement (reflectance / illuminated sample)
    DIFF    : (LED on) - (LED off) -> ambient-light-corrected sample signal
  Reference (key 'r'): stores the current spectrum (e.g. white paper / PTFE) ->
  afterwards each channel also shows relative reflectance/transmittance in %.

  Arduino IDE: Tools -> USB CDC On Boot -> Enabled (ESP32-C3 native USB)

  Serial commands (115200 baud):
    l  LED continuously ON / OFF  b  LED blink test
    m  measurement mode (AMBIENT / LED / DIFF)
    +  LED current +4 mA        -  LED current -4 mA
    G  AS7341 gain up (cycles 0.5x ... 512x)
    t  AS7341 integration time cycle (25 / 50 / 100 / 200 / 400 ms)
    r  store reference spectrum   R  clear reference
    g  VEML7700 gain cycle        i  VEML7700 integration time cycle
    a  VEML7700 lux mode (NORMAL / CORRECTED / AUTO)
    f  AS7341 flicker detection (100/120 Hz)
    T  TMP117 averaging cycle (1 / 8 / 32 / 64 samples)
    z  TMP117: reset the dT-since-start baseline to the current temperature
    c  toggle output: TABLE (human) / CSV (for Python / Excel)
    s  I2C scan                   h  help
    d  print the saved CSV file   x  delete the CSV file (starts a new one)

  >>> LOG: every 1 s one line is appended to /data_mean.csv in the internal flash
  (LittleFS). AS7341 values = MEAN of all spectra that fit in that second; n_spectra =
  how many were averaged. Lux and temperature = one reading per second.
  time_s = millis()/1000 at the start of that second, time_min = the same in minutes.
  Arduino IDE: Tools -> Partition Scheme -> "No OTA (1MB APP/3MB SPIFFS)" gives the
  longest recording. Changing the scheme can erase data already saved on the board.
  Read the file with the HTML page, or with 'd' in the Serial Monitor.
*/

#include <Wire.h>
#include <Adafruit_VEML7700.h>
#include <Adafruit_AS7341.h>
// >>> OLED (1/6): libraries
#include <Adafruit_GFX.h>
// <<< OLED
// >>> LOG (1/5): file system
#include <LittleFS.h>
// <<< LOG

// ------------------------------ Configuration ------------------------------
#define I2C_SDA_PIN       8
#define I2C_SCL_PIN       9
#define I2C_FREQ_HZ       100000UL  // same speed as the working OLED test
#define VEML7700_ADDR     0x10
#define AS7341_ADDR       0x39
#define TMP117_ADDR_FIRST 0x48      // TMP117 address range 0x48..0x4B (ADD0 strap)
#define TMP117_ADDR_LAST  0x4B

#define TMP_WARN_DELTA_C  2.0f      // warn if temp differs this much from the reference's temp

#define SERIAL_BAUD       115200
#define PRINT_PERIOD_MS   1000      // average, show and save every 1 s
#define INIT_RETRIES      3

#define LED_START_MA      12        // starting LED current
#define LED_MAX_MA        100       // safety limit (chip allows 258 mA)
#define LED_SETTLE_MS     20        // wait after switching LED before measuring
#define LED_ON_AT_START   1         // 1 = AS7341 LED shines continuously from start-up
#define LED_BLINK_TEST    1         // 1 = blink LED 3x at start-up (hardware check)

#define USE_EXTERNAL_LED  0         // 1 = also drive a LED on a GPIO via PWM
#define EXT_LED_PIN       3
#define EXT_LED_PWM_FREQ  5000
#define EXT_LED_PWM_BITS  8
#define EXT_LED_DUTY      128       // 0..255

#define BAR_WIDTH         30        // width of ASCII spectrum bars

// >>> OLED (2/6): settings
#define OLED_W            128
#define OLED_H            64
#define OLED_FIRST_COL    2         // 2 = TEST A (SH1106), 0 = TEST B (SSD1306)
#define TREND_MS          180000UL  // length of the NIR graph: 3 minutes
#define TREND_MIN_SPAN    10.0f     // smallest NIR zoom range in counts (smaller = more zoom)
// <<< OLED
// >>> LOG (2/5): settings
#define LOG_FILE          "/data_mean.csv"
const char* logOldFiles[] = { "/data.csv", "/data_1s.csv" };   // from the previous versions
#define LOG_MIN_FREE      32768UL       // stop saving when less than this is free (bytes)
// <<< LOG
// ---------------------------------------------------------------------------

Adafruit_VEML7700 veml;
Adafruit_AS7341   as7341;

bool vemlOK = false, asOK = false, tmpOK = false;
bool csvMode = false;
uint32_t lastPrint = 0, sampleCount = 0;

// --------------------------- AS7341 channel setup --------------------------
const uint8_t NCH = 10;
const as7341_color_channel_t chEnum[NCH] = {
  AS7341_CHANNEL_415nm_F1, AS7341_CHANNEL_445nm_F2, AS7341_CHANNEL_480nm_F3,
  AS7341_CHANNEL_515nm_F4, AS7341_CHANNEL_555nm_F5, AS7341_CHANNEL_590nm_F6,
  AS7341_CHANNEL_630nm_F7, AS7341_CHANNEL_680nm_F8, AS7341_CHANNEL_CLEAR,
  AS7341_CHANNEL_NIR
};
const char* chName[NCH] = { "F1","F2","F3","F4","F5","F6","F7","F8","CLR","NIR" };
const char* chWl[NCH]   = { "415nm","445nm","480nm","515nm","555nm",
                            "590nm","630nm","680nm","clear","910nm" };
const char* chColor[NCH]= { "violet","indigo","blue","cyan","green",
                            "yellow","orange","red","broad","near-IR" };

float specRaw[NCH];        // counts in current mode (DIFF = on - off)
float specBasic[NCH];      // basic counts = raw / (gain * Tint_ms)
float refBasic[NCH];       // stored reference (basic counts)
bool  refValid = false;
bool  asSaturated = false;

// AS7341 timing: Tint = (ATIME+1)*(ASTEP+1)*2.78 us. ASTEP=599 -> 1.67 ms per ATIME step
const uint8_t  atimeList[] = { 14, 29, 59, 119, 239 };   // ~25, 50, 100, 200, 400 ms
const uint8_t  N_ATIME     = 5;
const uint16_t ASTEP_VAL   = 599;
uint8_t atimeIdx = 1;                                    // index 1 = 50 ms
as7341_gain_t asGain = AS7341_GAIN_32X;

// Measurement mode
enum MeasMode { MODE_AMBIENT = 0, MODE_LED, MODE_DIFF };
const char* modeNames[] = { "AMBIENT", "LED", "DIFF(on-off)" };
uint8_t measMode = MODE_AMBIENT;
uint16_t ledmA = LED_START_MA;
bool ledAlwaysOn = LED_ON_AT_START;   // key 'l' toggles

// ------------------------------ VEML7700 setup -----------------------------
const luxMethod luxModes[] = { VEML_LUX_NORMAL, VEML_LUX_CORRECTED, VEML_LUX_AUTO };
const char*     luxNames[] = { "NORMAL", "CORRECTED", "AUTO" };
uint8_t luxModeIdx = 0;
const uint8_t vGainList[] = { VEML7700_GAIN_1_8, VEML7700_GAIN_1_4, VEML7700_GAIN_1, VEML7700_GAIN_2 };
const uint8_t vItList[]   = { VEML7700_IT_25MS, VEML7700_IT_50MS, VEML7700_IT_100MS,
                              VEML7700_IT_200MS, VEML7700_IT_400MS, VEML7700_IT_800MS };
float vLux = NAN, vWhiteLux = NAN;
uint16_t vAls = 0, vWhite = 0;

// ------------------------------ TMP117 setup -------------------------------
const uint8_t tAvgN[]  = { 1, 8, 32, 64 };
const float   tAvgMs[] = { 15.5f, 124.0f, 496.0f, 992.0f };   // conversion time
uint8_t tAvgIdx = 1;                      // default 8x averaging (~124 ms)
uint8_t tmpAddr = TMP117_ADDR_FIRST;      // detected address
float tTemp = NAN;                        // current temperature [C]
float tStart = NAN;                       // baseline for dT since start / 'z'
float tRef = NAN;                         // temperature when the reference was stored

// ================================ Helpers ==================================
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void i2cScan() {
  Serial.println(F("\n[I2C] Scanning bus..."));
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.printf("[I2C]   0x%02X%s\n", a,
        a == VEML7700_ADDR ? "  <- VEML7700" : a == AS7341_ADDR ? "  <- AS7341" :
        (a == 0x3C || a == 0x3D) ? "  <- OLED (probably)" :
        (a >= TMP117_ADDR_FIRST && a <= TMP117_ADDR_LAST) ? "  <- TMP117 (probably)" : "");
      found++;
    }
  }
  if (!found) Serial.println(F("[I2C]   No devices - check wiring, 3V3, GND, pull-ups."));
}

float vGainValue(uint8_t g) {
  switch (g) { case VEML7700_GAIN_1_8: return 0.125f; case VEML7700_GAIN_1_4: return 0.25f;
               case VEML7700_GAIN_1: return 1.0f; case VEML7700_GAIN_2: return 2.0f; }
  return -1;
}
int vItMs(uint8_t it) {
  switch (it) { case VEML7700_IT_25MS: return 25; case VEML7700_IT_50MS: return 50;
                case VEML7700_IT_100MS: return 100; case VEML7700_IT_200MS: return 200;
                case VEML7700_IT_400MS: return 400; case VEML7700_IT_800MS: return 800; }
  return -1;
}
float vResolution() {   // lux per count (0.0036 @ gain 2, 800 ms)
  return 0.0036f * (800.0f / vItMs(veml.getIntegrationTime())) * (2.0f / vGainValue(veml.getGain()));
}

// Returns the first I2C address in 0x48..0x4B that answers, or 0 if none.
uint8_t tmpFind() {
  for (uint8_t a = TMP117_ADDR_FIRST; a <= TMP117_ADDR_LAST; a++)
    if (i2cPresent(a)) return a;
  return 0;
}

float asGainValue(as7341_gain_t g) {
  return (g == AS7341_GAIN_0_5X) ? 0.5f : (float)(1 << ((int)g - 1));   // 0.5,1,2,4..512
}
float asTintMs() {
  return (atimeList[atimeIdx] + 1) * (ASTEP_VAL + 1) * 0.00278f;
}
uint32_t asFullScale() {
  uint32_t fs = (uint32_t)(atimeList[atimeIdx] + 1) * (ASTEP_VAL + 1);
  return fs > 65535 ? 65535 : fs;
}

// ---------------------------- LED control ----------------------------------
// Low-level: switch LED on/off right now
void ledSet(bool on) {
  if (asOK) {
    if (on) as7341.setLEDCurrent(ledmA);
    as7341.enableLED(on);
  }
#if USE_EXTERNAL_LED
  ledcWrite(EXT_LED_PIN, on ? EXT_LED_DUTY : 0);
#endif
}
// Return LED to its resting state (continuous ON if ledAlwaysOn)
void ledIdle() { ledSet(ledAlwaysOn); }

void ledBlinkTest() {
  if (!asOK) return;
  Serial.printf("[LED] Blink test at %u mA - the AS7341 LED should flash 3x\n", ledmA);
  for (int k = 0; k < 3; k++) { ledSet(true); delay(300); ledSet(false); delay(300); }
}

// ------------------------------ Init ---------------------------------------
void printVemlSettings() {
  if (!vemlOK) return;
  Serial.printf("[VEML] gain x%.3f | IT %d ms | lux %s | %.4f lx/cnt | FS ~%.0f lx\n",
                vGainValue(veml.getGain()), vItMs(veml.getIntegrationTime()),
                luxNames[luxModeIdx], vResolution(), 65535.0f * vResolution());
}
void printAsSettings() {
  if (!asOK) return;
  Serial.printf("[AS7341] gain %.1fx | ATIME %u ASTEP %u -> Tint %.1f ms | FS %lu cnt | LED %u mA | mode %s\n",
                asGainValue(asGain), atimeList[atimeIdx], ASTEP_VAL, asTintMs(),
                (unsigned long)asFullScale(), ledmA, modeNames[measMode]);
}

bool initVeml() {
  for (int k = 1; k <= INIT_RETRIES; k++) {
    if (veml.begin(&Wire)) {
      veml.setGain(VEML7700_GAIN_1_8);
      veml.setIntegrationTime(VEML7700_IT_100MS);
      veml.powerSaveEnable(false);
      veml.interruptEnable(false);
      veml.enable(true);
      Serial.println(F("[INIT] VEML7700 OK"));
      printVemlSettings();
      return true;
    }
    delay(300);
  }
  Serial.println(F("[ERROR] VEML7700 not found at 0x10"));
  return false;
}

bool initAs() {
  for (int k = 1; k <= INIT_RETRIES; k++) {
    if (as7341.begin(AS7341_ADDR, &Wire)) {
      as7341.setATIME(atimeList[atimeIdx]);
      as7341.setASTEP(ASTEP_VAL);
      as7341.setGain(asGain);
      as7341.setLEDCurrent(ledmA);
      as7341.enableLED(false);
      Serial.println(F("[INIT] AS7341 OK"));
      printAsSettings();
      return true;
    }
    delay(300);
  }
  Serial.println(F("[ERROR] AS7341 not found at 0x39"));
  return false;
}

void printTmpSettings() {
  if (!tmpOK) return;
  Serial.printf("[TMP117] addr 0x%02X | averaging %ux (~%.0f ms per result) | continuous mode\n",
                tmpAddr, tAvgN[tAvgIdx], tAvgMs[tAvgIdx]);
}

// TMP117 is read directly: its library can wait forever if the sensor loses contact.
bool tmpWrite(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(tmpAddr);
  Wire.write(reg); Wire.write(v >> 8); Wire.write(v & 0xFF);
  return Wire.endTransmission() == 0;
}
bool tmpRead(uint8_t reg, uint16_t &v) {
  Wire.beginTransmission(tmpAddr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(tmpAddr, (uint8_t)2) != 2) return false;
  v = Wire.read() << 8;
  v |= Wire.read();
  return true;
}
// Continuous mode + averaging (register 0x01, bits 6:5 = 1x / 8x / 32x / 64x)
bool tmpSetAveraging() { return tmpWrite(0x01, (uint16_t)tAvgIdx << 5); }

bool initTmp() {
  for (int k = 1; k <= INIT_RETRIES; k++) {
    uint8_t addr = tmpFind();
    uint16_t id = 0;
    if (addr) tmpAddr = addr;
    if (addr && tmpRead(0x0F, id) && (id & 0x0FFF) == 0x117 && tmpSetAveraging()) {
      delay((uint32_t)tAvgMs[tAvgIdx] + 50);     // wait for the first result
      Serial.println(F("[INIT] TMP117 OK"));
      printTmpSettings();
      return true;
    }
    delay(300);
  }
  Serial.println(F("[ERROR] TMP117 not found at 0x48..0x4B"));
  return false;
}

void printHelp() {
  Serial.println(F("\nCommands: l=LED on/off  b=blink test  m=mode  +/-=LED mA  G=AS gain  t=AS Tint  r/R=set/clear reference"));
  Serial.println(F("          g=VEML gain  i=VEML IT  a=lux mode  f=flicker  T=TMP avg  z=TMP dT zero"));
  Serial.println(F("          c=TABLE/CSV  s=scan  h=help  d=print saved file  x=delete saved file\n"));
}

void printCsvHeader() {
  Serial.print(F("n,mode,led_mA,lux,white_lx,als_raw,white_raw,temp_C"));
  for (uint8_t k = 0; k < NCH; k++) Serial.printf(",%s_%s", chName[k], chWl[k]);
  for (uint8_t k = 0; k < NCH; k++) Serial.printf(",%s_basic", chName[k]);
  if (refValid) for (uint8_t k = 0; k < NCH; k++) Serial.printf(",%s_rel", chName[k]);
  Serial.println(F(",as_sat"));
}

// --------------------------- Measurement -----------------------------------
// Reads all AS7341 channels into buf. Returns false on I2C / timeout error.
bool asReadOnce(float* buf) {
  // Not readAllChannels(): that one waits forever if the sensor loses contact.
  const uint32_t t0 = millis(), limit = 4 * (uint32_t)asTintMs() + 500;
  as7341.startReading();
  while (!as7341.checkReadingProgress()) {
    if (millis() - t0 > limit) return false;     // loop() then restarts the sensor
    delay(1);
  }
  if (!i2cPresent(AS7341_ADDR)) return false;
  for (uint8_t k = 0; k < NCH; k++) buf[k] = as7341.getChannel(chEnum[k]);
  return true;
}

bool measureSpectrum() {
  float on[NCH], off[NCH];
  bool ok = true;
  asSaturated = false;
  const float sat = 0.95f * asFullScale();

  switch (measMode) {
    case MODE_AMBIENT:              // LED stays in resting state (ON if 'l' enabled)
      ledIdle();
      ok = asReadOnce(off);
      for (uint8_t k = 0; k < NCH; k++) { specRaw[k] = off[k]; if (off[k] >= sat) asSaturated = true; }
      break;

    case MODE_LED:
      ledSet(true);  delay(LED_SETTLE_MS);
      ok = asReadOnce(on);
      ledIdle();
      for (uint8_t k = 0; k < NCH; k++) { specRaw[k] = on[k]; if (on[k] >= sat) asSaturated = true; }
      break;

    case MODE_DIFF:
      ledSet(false); delay(LED_SETTLE_MS);   // dark reading needs LED briefly OFF
      ok = asReadOnce(off);
      ledSet(true);  delay(LED_SETTLE_MS);
      ok = ok && asReadOnce(on);
      ledIdle();
      for (uint8_t k = 0; k < NCH; k++) {
        specRaw[k] = on[k] - off[k];
        if (on[k] >= sat) asSaturated = true;
      }
      break;
  }
  if (!ok) return false;

  const float norm = asGainValue(asGain) * asTintMs();   // basic counts
  for (uint8_t k = 0; k < NCH; k++) specBasic[k] = specRaw[k] / norm;
  return true;
}

// >>> MEAN: repeat the spectrum until the second is nearly over, then store the mean in
// specRaw / specBasic. At least one spectrum is always taken.
uint16_t nSpectra = 0;                 // spectra in the last mean
uint32_t restMs = 350;                 // time needed for the other sensors, OLED and flash (learned)

bool measureMeanSpectrum(uint32_t tStartMs) {
  float sumRaw[NCH] = {0}, sumBasic[NCH] = {0};
  bool anySat = false;
  uint32_t longest = 0;
  nSpectra = 0;
  do {
    const uint32_t t = millis();
    if (!measureSpectrum()) break;
    for (uint8_t k = 0; k < NCH; k++) { sumRaw[k] += specRaw[k]; sumBasic[k] += specBasic[k]; }
    anySat |= asSaturated;
    nSpectra++;
    longest = max(longest, (uint32_t)(millis() - t));
  } while (millis() - tStartMs + longest + restMs + 20 < PRINT_PERIOD_MS);
  if (nSpectra == 0) return false;
  for (uint8_t k = 0; k < NCH; k++) { specRaw[k] = sumRaw[k] / nSpectra; specBasic[k] = sumBasic[k] / nSpectra; }
  asSaturated = anySat;                // warn if any of the spectra was saturated
  return true;
}
// <<< MEAN

// Reads the TMP117 (continuous mode -> always returns the latest finished result).
// Returns false if the value is implausible (e.g. failed I2C read gives -256 C).
bool measureTmp() {
  uint16_t v;
  if (!tmpRead(0x00, v)) { tTemp = NAN; return false; }
  float t = (int16_t)v * 0.0078125f;             // 1 count = 0.0078125 C
  if (t <= -255.0f || t >= 255.0f) { tTemp = NAN; return false; }
  tTemp = t;
  if (isnan(tStart)) tStart = t;
  return true;
}

void measureVeml() {
  vLux      = veml.readLux(luxModes[luxModeIdx]);
  vAls      = veml.readALS();
  vWhite    = veml.readWhite();
  vWhiteLux = vWhite * vResolution();
}

// ------------------------------ Display ------------------------------------
void printBar(float value, float maxVal) {
  int n = (maxVal > 0 && value > 0) ? (int)(BAR_WIDTH * value / maxVal + 0.5f) : 0;
  if (n > BAR_WIDTH) n = BAR_WIDTH;
  Serial.print('|');
  for (int k = 0; k < BAR_WIDTH; k++) Serial.print(k < n ? '#' : ' ');
  Serial.print('|');
}

void printTable() {
  Serial.printf("\n===== #%lu | mean of %u spectra | mode %s | LED %s %u mA | AS gain %.1fx Tint %.0f ms =====\n",
                sampleCount, nSpectra, modeNames[measMode], ledAlwaysOn ? "ON" : "pulsed/off", ledmA, asGainValue(asGain), asTintMs());

  if (vemlOK) {
    const char* st = (vAls >= 65000) ? "SATURATED" : (vAls < 100) ? "LOW" : "OK";
    Serial.printf("VEML7700: Lux %.2f | White %.2f lx | ALS raw %u | White raw %u | x%.3f %d ms | %s\n",
                  vLux, vWhiteLux, vAls, vWhite, vGainValue(veml.getGain()),
                  vItMs(veml.getIntegrationTime()), st);
  } else {
    Serial.println(F("VEML7700: -- not connected --"));
  }

  if (tmpOK) {
    Serial.printf("TMP117:   %.3f C | dT since start %+.3f C | avg %ux (%.0f ms) | 0x%02X",
                  tTemp, tTemp - tStart, tAvgN[tAvgIdx], tAvgMs[tAvgIdx], tmpAddr);
    if (refValid && !isnan(tRef)) Serial.printf(" | ref stored at %.2f C (dT %+.2f)", tRef, tTemp - tRef);
    Serial.println();
  } else {
    Serial.println(F("TMP117:   -- not connected --"));
  }

  if (!asOK) { Serial.println(F("AS7341:   -- not connected --")); return; }

  float maxVal = 0;                               // scale bars to F1..F8 max
  for (uint8_t k = 0; k < 8; k++) if (specRaw[k] > maxVal) maxVal = specRaw[k];

  Serial.println(F("Ch   Band    Color     Raw      Basic       Spectrum (F1-F8 normalised)     Rel%"));
  for (uint8_t k = 0; k < NCH; k++) {
    Serial.printf("%-4s %-7s %-8s %7.0f  %9.4f  ", chName[k], chWl[k], chColor[k], specRaw[k], specBasic[k]);
    if (k < 8) printBar(specRaw[k], maxVal); else { Serial.print(' '); for (int j = 0; j < BAR_WIDTH; j++) Serial.print(' '); Serial.print(' '); }
    if (refValid && refBasic[k] > 0) Serial.printf("  %6.1f", 100.0f * specBasic[k] / refBasic[k]);
    Serial.println();
  }
  if (refValid && !isnan(tRef) && !isnan(tTemp) && fabsf(tTemp - tRef) > TMP_WARN_DELTA_C)
    Serial.printf("[WARN] Temperature differs %.1f C from the reference -> Rel%% may drift; re-store reference (r)\n", tTemp - tRef);
  if (asSaturated) Serial.println(F("[WARN] AS7341 saturated -> lower gain (G cycles) / Tint (t) / LED current (-)"));
  else if (maxVal < 50) Serial.println(F("[INFO] AS7341 low signal -> raise gain (G) / Tint (t) / LED current (+)"));
}

void printCsv() {
  Serial.printf("%lu,%s,%u,%.3f,%.3f,%u,%u,%.4f", sampleCount, modeNames[measMode], ledmA,
                vemlOK ? vLux : NAN, vemlOK ? vWhiteLux : NAN, vAls, vWhite,
                tmpOK ? tTemp : NAN);
  for (uint8_t k = 0; k < NCH; k++) Serial.printf(",%.1f", asOK ? specRaw[k] : NAN);
  for (uint8_t k = 0; k < NCH; k++) Serial.printf(",%.5f", asOK ? specBasic[k] : NAN);
  if (refValid) for (uint8_t k = 0; k < NCH; k++)
    Serial.printf(",%.2f", refBasic[k] > 0 ? 100.0f * specBasic[k] / refBasic[k] : NAN);
  Serial.printf(",%d\n", asSaturated ? 1 : 0);
}

// >>> LOG (3/5): save every measurement to flash
bool     fsOK = false, logFull = false;
uint32_t lastSpaceCheck = 0;

void logWriteHeader() {
  File f = LittleFS.open(LOG_FILE, FILE_WRITE);
  if (!f) return;
  f.print("time_s,time_min,mode,led_mA,lux,white_lx,temp_C");
  for (uint8_t k = 0; k < NCH; k++) f.printf(",%s_%s", chName[k], chWl[k]);
  for (uint8_t k = 0; k < NCH; k++) f.printf(",%s_basic", chName[k]);
  f.println(",n_spectra");
  f.close();
}

void logCheckSpace() {
  lastSpaceCheck = millis();
  logFull = LittleFS.totalBytes() - LittleFS.usedBytes() < LOG_MIN_FREE;
  if (logFull) Serial.println(F("[LOG] Flash full, saving stopped - read the file, then 'x' to delete"));
}

void initLog() {
  fsOK = LittleFS.begin(true);              // true = format the first time
  if (!fsOK) { Serial.println(F("[ERROR] LittleFS failed - check Partition Scheme")); return; }
  if (!LittleFS.exists(LOG_FILE)) logWriteHeader();
  for (const char* old : logOldFiles)
    if (LittleFS.exists(old)) Serial.printf("[LOG] old file %s is still in the flash ('x' deletes all files)\n", old);
  Serial.printf("[LOG] %s: %u of %u kB used\n", LOG_FILE,
                (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
  logCheckSpace();
}

// called once per second; an empty field = no valid value
void logSave(uint32_t tMs) {
  if (!fsOK) return;
  if (millis() - lastSpaceCheck > 60000UL) logCheckSpace();
  if (logFull) return;
  File f = LittleFS.open(LOG_FILE, FILE_APPEND);
  if (!f) { Serial.println(F("[LOG] cannot open file")); return; }
  f.printf("%.1f,%.2f,%s,%u", tMs / 1000.0, tMs / 60000.0, modeNames[measMode], ledmA);
  if (vemlOK && !isnan(vLux)) f.printf(",%.3f,%.3f", vLux, vWhiteLux); else f.print(",,");
  if (tmpOK && !isnan(tTemp)) f.printf(",%.4f", tTemp); else f.print(",");
  for (uint8_t k = 0; k < NCH; k++) { if (asOK) f.printf(",%.1f", specRaw[k]); else f.print(","); }
  for (uint8_t k = 0; k < NCH; k++) { if (asOK) f.printf(",%.5f", specBasic[k]); else f.print(","); }
  f.printf(",%u\n", asOK ? nSpectra : 0);
  f.close();
}

void logDump() {
  if (!fsOK) return;
  File f = LittleFS.open(LOG_FILE, FILE_READ);
  if (!f) { Serial.println(F("[LOG] no file")); return; }
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(1000);        // wait for the PC, otherwise a long file loses lines
#endif
  Serial.println(F("\n----- BEGIN data.csv -----"));
  uint8_t buf[128];
  size_t len;
  while ((len = f.read(buf, sizeof(buf))) > 0) Serial.write(buf, len);
  Serial.println(F("----- END data.csv -----"));
  Serial.flush();
  f.close();
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);           // back to "never wait"
#endif
}
// <<< LOG

// >>> OLED (3/6): display object, NIR history and drawing
// Same display code as in the OLED test: works with SH1106 and SSD1306.
class Oled : public GFXcanvas1 {
 public:
  Oled() : GFXcanvas1(OLED_W, OLED_H) {}
  int errors = 0;                     // failed I2C transfers in the last update

  void begin(uint8_t address) {
    addr = address;
    const uint8_t init[] = { 0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0xA1, 0xC8,
                             0xDA, 0x12, 0x81, 0x80, 0xD9, 0x22, 0xDB, 0x35, 0xA4, 0xA6,
                             0xAD, 0x8B,                 // SH1106 power
                             0x8D, 0x14, 0x20, 0x02 };   // SSD1306 power + page mode
    for (uint8_t c : init) cmd(c);
  }
  void clearDisplay() { fillScreen(0); }
  void display() {                    // send the finished picture to the screen
    errors = 0;
    for (uint8_t page = 0; page < 8; page++) {
      cmd(0xB0 + page);
      cmd(OLED_FIRST_COL);
      cmd(0x10);
      for (uint8_t x = 0; x < OLED_W; x += 16) {
        Wire.beginTransmission(addr);
        Wire.write(0x40);
        for (uint8_t i = 0; i < 16; i++) {
          uint8_t b = 0;
          for (uint8_t bit = 0; bit < 8; bit++)
            if (getPixel(x + i, page * 8 + bit)) b |= 1 << bit;
          Wire.write(b);
        }
        if (Wire.endTransmission() != 0) errors++;
      }
    }
    cmd(0xAF);                        // display on
    if (errors) Serial.printf("[WARN] OLED: %d I2C errors\n", errors);
  }

 private:
  uint8_t addr = 0x3C;
  void cmd(uint8_t c) {
    Wire.beginTransmission(addr);
    Wire.write(0x00);
    Wire.write(c);
    if (Wire.endTransmission() != 0) errors++;
  }
};
Oled oled;
bool    oledOK = false;
uint8_t oledAddr = 0x3C;

const uint8_t NHIST = 200;            // 3 min / 1 s = 180 samples, so 200 is enough
float    histVal[NHIST];
uint32_t histT[NHIST];
uint8_t  histHead = 0, histCount = 0;

bool initOled() {
  if      (i2cPresent(0x3C)) oledAddr = 0x3C;
  else if (i2cPresent(0x3D)) oledAddr = 0x3D;
  else return false;
  Serial.printf("[INIT] OLED OK at 0x%02X\n", oledAddr);
  oled.begin(oledAddr);
  return true;
}

// Store one NIR reading. The graph restarts when a setting that changes the counts changes.
void addNirHistory(float v) {
  static uint32_t lastSetup = 0xFFFFFFFF;
  uint32_t nowSetup = ((uint32_t)asGain << 24) | ((uint32_t)atimeIdx << 20) |
                      ((uint32_t)measMode << 17) | ((uint32_t)ledAlwaysOn << 16) | ledmA;
  if (nowSetup != lastSetup) { histCount = 0; lastSetup = nowSetup; }
  histVal[histHead] = v;
  histT[histHead]   = millis();
  histHead = (histHead + 1) % NHIST;
  if (histCount < NHIST) histCount++;
}

void drawOled() {
  if (!oledOK) return;
  const uint32_t now = millis();
  char s[16];
  oled.clearDisplay();
  oled.setTextColor(1);
  oled.setTextWrap(false);
  oled.setTextSize(1);

  // Zoom range = lowest..highest NIR of the last 3 minutes
  float lo = 1e9f, hi = -1e9f;
  for (uint8_t n = 0; n < histCount; n++) {
    uint8_t i = (histHead + NHIST - 1 - n) % NHIST;
    if (now - histT[i] > TREND_MS) break;
    lo = min(lo, histVal[i]);
    hi = max(hi, histVal[i]);
  }
  if (hi - lo < TREND_MIN_SPAN) {
    float mid = (hi + lo) / 2;
    lo = mid - TREND_MIN_SPAN / 2;
    hi = mid + TREND_MIN_SPAN / 2;
  }

  // --- Top (y 0..15): NIR during the last 3 min, newest on the right ---
  int px = -1, py = 0;
  for (uint8_t n = 0; n < histCount; n++) {
    uint8_t i = (histHead + NHIST - 1 - n) % NHIST;
    uint32_t age = now - histT[i];
    if (age > TREND_MS) break;
    int x = 127 - (int)(age * 127 / TREND_MS);
    int y = 15 - (int)((histVal[i] - lo) / (hi - lo) * 15 + 0.5f);
    if (px < 0) oled.drawPixel(x, y, 1);
    else        oled.drawLine(px, py, x, y, 1);
    px = x; py = y;
  }
  for (int x = 0; x < OLED_W; x += 4) oled.drawPixel(x, 17, 1);

  // --- Middle left: F1..F8, shared scale (tallest bar = strongest channel) ---
  float maxVal = 0;
  for (uint8_t k = 0; k < 8; k++) if (specRaw[k] > maxVal) maxVal = specRaw[k];
  for (uint8_t k = 0; k < 8; k++) {
    int h = (asOK && maxVal > 0 && specRaw[k] > 0) ? (int)(25 * specRaw[k] / maxVal + 0.5f) : 0;
    oled.fillRect(k * 7, 46 - h, 5, h, 1);
    oled.setCursor(k * 7, 47);
    oled.print(k + 1);
  }
  oled.drawFastVLine(59, 20, 34, 1);

  // --- Middle right: big NIR number + wide NIR bar (zoomed like the graph) ---
  if (asOK) snprintf(s, sizeof(s), "%.0f", specRaw[9]); else strcpy(s, "--");
  oled.setTextSize(strlen(s) > 5 ? 1 : 2);
  oled.setCursor(65, 20);
  oled.print(s);
  oled.setTextSize(1);
  oled.setCursor(104, 37);
  oled.print(F("NIR"));
  if (asSaturated && asOK) { oled.setCursor(104, 47); oled.print(F("SAT!")); }
  if (asOK && histCount > 0) {
    int h = 1 + (int)(constrain((specRaw[9] - lo) / (hi - lo), 0.0f, 1.0f) * 17 + 0.5f);
    oled.fillRect(65, 54 - h, 34, h, 1);
  }

  // --- Bottom: temperature and lux ---
  if (tmpOK && !isnan(tTemp)) snprintf(s, sizeof(s), "%.2f C", tTemp); else strcpy(s, "-- C");
  oled.setCursor(0, 57);
  oled.print(s);
  if (vemlOK && !isnan(vLux)) snprintf(s, sizeof(s), "%.*f lx", vLux < 1000 ? 1 : 0, vLux); else strcpy(s, "-- lx");
  oled.setCursor(OLED_W - 6 * strlen(s), 57);
  oled.print(s);

  oled.display();
}
// <<< OLED

// --------------------------- Serial commands -------------------------------
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'm': measMode = (measMode + 1) % 3; printAsSettings(); break;
      case '+': ledmA = min<uint16_t>(ledmA + 4, LED_MAX_MA); if (asOK) as7341.setLEDCurrent(ledmA); ledIdle(); printAsSettings(); break;
      case '-': ledmA = max<uint16_t>(ledmA - 4, 4);          if (asOK) as7341.setLEDCurrent(ledmA); ledIdle(); printAsSettings(); break;
      case 'G':
        asGain = (as7341_gain_t)(((int)asGain + 1) % 11);
        if (asOK) as7341.setGain(asGain);
        refValid = false; tRef = NAN; printAsSettings(); Serial.println(F("[REF] cleared (settings changed)"));
        break;
      case 't':
        atimeIdx = (atimeIdx + 1) % N_ATIME;
        if (asOK) as7341.setATIME(atimeList[atimeIdx]);
        printAsSettings();
        break;
      case 'r':
        if (asOK) {
          for (uint8_t k = 0; k < NCH; k++) refBasic[k] = specBasic[k];
          refValid = true;
          tRef = tTemp;                       // remember temperature at reference time
          Serial.printf("[REF] Reference stored at %.2f C (Rel%% = sample / reference)\n", tRef);
          if (csvMode) printCsvHeader();
        }
        break;
      case 'T':
        tAvgIdx = (tAvgIdx + 1) % 4;
        if (tmpOK) tmpSetAveraging();
        printTmpSettings();
        break;
      case 'z': tStart = tTemp; Serial.printf("[TMP117] dT baseline set to %.3f C\n", tStart); break;
      case 'R': refValid = false; tRef = NAN; Serial.println(F("[REF] cleared")); if (csvMode) printCsvHeader(); break;
      case 'g': if (vemlOK) { uint8_t cur = veml.getGain(), i = 0; for (uint8_t k = 0; k < 4; k++) if (vGainList[k] == cur) i = k;
                  veml.setGain(vGainList[(i + 1) % 4]); printVemlSettings(); } break;
      case 'i': if (vemlOK) { uint8_t cur = veml.getIntegrationTime(), i = 0; for (uint8_t k = 0; k < 6; k++) if (vItList[k] == cur) i = k;
                  veml.setIntegrationTime(vItList[(i + 1) % 6]); printVemlSettings(); } break;
      case 'a': luxModeIdx = (luxModeIdx + 1) % 3; printVemlSettings(); break;
      case 'f': if (asOK) { ledSet(false); Serial.printf("[AS7341] Flicker: %u Hz (0 = none / unknown)\n", as7341.detectFlickerHz()); ledIdle(); } break;
      case 'c': csvMode = !csvMode; Serial.println(csvMode ? F("[OUT] CSV") : F("[OUT] TABLE")); if (csvMode) printCsvHeader(); break;
      case 's': i2cScan(); break;
      case 'l':
        ledAlwaysOn = !ledAlwaysOn; ledIdle();
        Serial.printf("[LED] Continuous LED %s (%u mA)\n", ledAlwaysOn ? "ON" : "OFF", ledmA);
        break;
      case 'b': ledBlinkTest(); ledIdle(); break;
      case 'h': printHelp(); break;
      // >>> LOG (4/5): commands
      case 'd': logDump(); break;
      case 'x': if (fsOK) { LittleFS.remove(LOG_FILE); for (const char* old : logOldFiles) if (LittleFS.exists(old)) LittleFS.remove(old); logWriteHeader(); logCheckSpace(); Serial.println(F("[LOG] file deleted, new file started")); } break;
      // <<< LOG
    }
  }
}

// ================================= Setup ===================================
void setup() {
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxBufferSize(4096);
#endif
  Serial.begin(SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);           // never wait for the PC when Serial Monitor is closed
#endif
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  Serial.println(F("\n=== ESP32-C3 + VEML7700 + AS7341 + TMP117 spectrometer ==="));
  Serial.printf("[I2C] SDA=GPIO%d SCL=GPIO%d %lu Hz\n", I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);
  if (!Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ))
    Serial.println(F("[ERROR] Wire.begin() failed - invalid pins?"));

#if USE_EXTERNAL_LED
  ledcAttach(EXT_LED_PIN, EXT_LED_PWM_FREQ, EXT_LED_PWM_BITS);   // ESP32 Arduino core 3.x
  ledcWrite(EXT_LED_PIN, 0);
#endif

  // >>> OLED (4/6): start the display (after Wire.begin)
  oledOK = initOled();
  if (!oledOK) Serial.println(F("[ERROR] OLED not found at 0x3C / 0x3D"));
  drawOled();                         // empty dashboard ("--") until the first reading
  // <<< OLED

  vemlOK = initVeml();
  asOK   = initAs();
  tmpOK  = initTmp();
  if (!vemlOK || !asOK || !tmpOK || !oledOK) i2cScan();
#if LED_BLINK_TEST
  ledBlinkTest();
#endif
  ledIdle();
  initLog();                          // >>> LOG: start the file system
  Serial.printf("[RESET] reason code %d\n", (int)esp_reset_reason());
  Serial.printf("[LED] Continuous LED %s - press 'l' to toggle\n", ledAlwaysOn ? "ON" : "OFF");
  printHelp();
}

// ================================= Loop ====================================
void loop() {
  handleSerial();
  if (millis() - lastPrint < PRINT_PERIOD_MS) return;
  lastPrint += PRINT_PERIOD_MS;                                       // steady 1 s rhythm
  if (millis() - lastPrint >= PRINT_PERIOD_MS) lastPrint = millis();  // was late: start again from now

  // ---- Presence check + automatic recovery for each sensor ----
  if (vemlOK && !i2cPresent(VEML7700_ADDR)) { Serial.println(F("[ERROR] VEML7700 lost!")); vemlOK = false; }
  if (asOK   && !i2cPresent(AS7341_ADDR))   { Serial.println(F("[ERROR] AS7341 lost!"));   asOK   = false; }
  if (!vemlOK && i2cPresent(VEML7700_ADDR)) vemlOK = initVeml();
  if (!asOK   && i2cPresent(AS7341_ADDR))   { asOK = initAs(); if (asOK) ledIdle(); }

  if (tmpOK  && !i2cPresent(tmpAddr))       { Serial.println(F("[ERROR] TMP117 lost!"));   tmpOK  = false; }
  if (!tmpOK  && tmpFind())                 tmpOK = initTmp();

  // >>> OLED (5/6): reconnect the display if it was unplugged
  if (oledOK && !i2cPresent(oledAddr))      { Serial.println(F("[ERROR] OLED lost!"));     oledOK = false; }
  if (!oledOK)                              oledOK = initOled();
  // <<< OLED

  if (!vemlOK && !asOK && !tmpOK) { Serial.println(F("[WAIT] No sensors responding - retrying...")); drawOled(); return; }

  // ---- Measure ----
  sampleCount++;
  const uint32_t tSample = millis();      // time saved in the file
  if (asOK && !measureMeanSpectrum(lastPrint)) {
    Serial.println(F("[ERROR] AS7341 read failed / timeout"));
    ledSet(false);
    asOK = false;
  }
  const uint32_t tRest = millis();
  if (tmpOK && !measureTmp()) Serial.println(F("[WARN] TMP117 returned an invalid value"));
  if (vemlOK) measureVeml();   // note: VEML also sees the LED when it is continuously ON

  // ---- Display ----
  // >>> OLED (6/6): same sample as Serial -> history + screen
  if (asOK) addNirHistory(specRaw[9]);      // index 9 = NIR
  drawOled();
  // <<< OLED
  if (csvMode) printCsv(); else printTable();
  // >>> LOG (5/5): save this measurement
  logSave(tSample);
  // <<< LOG
  // remember how long everything after the spectra takes (falls slowly, max 600 ms)
  restMs = min((uint32_t)600, max((uint32_t)(millis() - tRest), restMs - restMs / 20));
}
