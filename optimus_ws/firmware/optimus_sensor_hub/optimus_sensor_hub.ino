/*
 * Optimus AMR sensor hub - Arduino Nano (ATmega328P, 16 MHz, 5 V)
 *
 * Reads, and streams to the robot computer over USB serial (115200 baud):
 *   - 4 x VL53L0X time-of-flight sensors (front, rear, left, right)
 *   - MPU9250 IMU (accel + gyro, AK8963 magnetometer when present)
 *   - hardware E-stop button state (auxiliary contact)
 *   - battery voltage (resistor divider)
 *
 * The ROS 2 side is optimus_bot/scripts/sensor_hub_node.py.
 * Wiring and setup: optimus_ws/docs/hardware/SENSOR_HUB.md
 *
 * Library: "VL53L0X" by Pololu (Arduino Library Manager). The MPU9250 is
 * driven directly over I2C, so no IMU library is needed.
 *
 * ---------------------------------------------------------------------------
 * Serial protocol (one ASCII line per message, NMEA-style checksum):
 *
 *   $<payload>*<XX>\r\n     XX = XOR of every payload byte, two hex digits
 *
 *   $I,ms,ax,ay,az,gx,gy,gz,mx,my,mz          IMU, 50 Hz
 *        accel raw (+-4 g, 8192 LSB/g), gyro raw (+-500 dps, 65.5 LSB/dps),
 *        mag in AK8963 axes, sensitivity-adjusted, 0.15 uT/LSB (0 if no mag)
 *   $T,ms,f_mm,f_st,r_mm,r_st,l_mm,l_st,rt_mm,rt_st   ToF, 20 Hz
 *        mm = last range; st = VL53L0X device range status (11 = valid),
 *        255 = sensor missing, 254 = no fresh reading (stale)
 *   $S,ms,fw,whoami,mag,tofmask,estop,batt_pin_mv,temp_c10,loop_hz,i2c_err
 *        status, 5 Hz and immediately when the E-stop input changes
 *
 * The host may send '?' to request an immediate status line.
 * ---------------------------------------------------------------------------
 */

#include <Wire.h>
#include <VL53L0X.h>

#define FW_VERSION "1.0.0"

// ----------------------------- configuration --------------------------------
static const uint32_t SERIAL_BAUD = 115200;
static const uint32_t I2C_CLOCK = 400000;   // drop to 100000 for long cables

// ToF order is fixed: 0 front, 1 rear, 2 left, 3 right.
static const uint8_t TOF_COUNT = 4;
static const uint8_t TOF_XSHUT[TOF_COUNT] = {4, 5, 6, 7};
static const uint8_t TOF_ADDR[TOF_COUNT] = {0x30, 0x31, 0x32, 0x33};
static const uint32_t TOF_BUDGET_US = 33000;  // ~30 Hz per sensor
static const uint16_t TOF_STALE_MS = 300;

// E-stop auxiliary contact between ESTOP_PIN and GND, internal pull-up.
// Normally-closed contact: released = LOW, pressed (contact opens) = HIGH.
// A broken wire therefore also reads as "pressed" (fail-safe).
static const uint8_t ESTOP_PIN = 2;
static const uint8_t ESTOP_PRESSED_LEVEL = HIGH;
static const uint8_t ESTOP_DEBOUNCE_MS = 20;

// Battery: 270k (top) / 10k (bottom) divider into A0, 1.1 V internal ref.
// 29.2 V (8S LiFePO4 full) -> 1.04 V at the pin. The host scales pin mV
// back to pack volts (battery_divider_ratio parameter).
static const uint8_t BATT_PIN = A0;
static const uint16_t ADC_REF_MV = 1100;

static const uint8_t LED_PIN = 13;

static const uint16_t IMU_PERIOD_MS = 20;      // 50 Hz
static const uint16_t TOF_PERIOD_MS = 50;      // 20 Hz
static const uint16_t STATUS_PERIOD_MS = 200;  // 5 Hz
static const uint16_t BATT_PERIOD_MS = 20;

// ----------------------------- MPU9250 / AK8963 -----------------------------
static const uint8_t MPU_ADDR = 0x68;   // AD0 low
static const uint8_t AK_ADDR = 0x0C;

static const uint8_t MPU_SMPLRT_DIV = 0x19;
static const uint8_t MPU_CONFIG = 0x1A;
static const uint8_t MPU_GYRO_CONFIG = 0x1B;
static const uint8_t MPU_ACCEL_CONFIG = 0x1C;
static const uint8_t MPU_ACCEL_CONFIG2 = 0x1D;
static const uint8_t MPU_INT_PIN_CFG = 0x37;
static const uint8_t MPU_ACCEL_XOUT_H = 0x3B;
static const uint8_t MPU_USER_CTRL = 0x6A;
static const uint8_t MPU_PWR_MGMT_1 = 0x6B;
static const uint8_t MPU_WHO_AM_I = 0x75;

static const uint8_t AK_WIA = 0x00;
static const uint8_t AK_ST1 = 0x02;
static const uint8_t AK_HXL = 0x03;
static const uint8_t AK_CNTL1 = 0x0A;
static const uint8_t AK_ASAX = 0x10;

// ----------------------------- state ----------------------------------------
VL53L0X tof[TOF_COUNT];
bool tofPresent[TOF_COUNT];
uint16_t tofMm[TOF_COUNT];
uint8_t tofStatus[TOF_COUNT];
uint32_t tofAt[TOF_COUNT];

uint8_t imuWhoAmI = 0;
bool imuOk = false;
bool magOk = false;
float magAdj[3] = {1.0f, 1.0f, 1.0f};
int16_t magLast[3] = {0, 0, 0};
int16_t imuTempRaw = 0;

uint8_t estopState = 0;        // debounced, 1 = pressed
uint8_t estopRaw = 0;
uint32_t estopChangedAt = 0;

uint32_t battAcc = 0;          // EMA of ADC counts << 4
bool battInit = false;

uint16_t i2cErrors = 0;
uint32_t loopCount = 0;
uint16_t loopHz = 0;

uint32_t lastImu = 0, lastTof = 0, lastStatus = 0, lastBatt = 0, lastLoopCalc = 0;

// ----------------------------- I2C helpers ----------------------------------
static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  if (Wire.endTransmission() != 0) {
    i2cErrors++;
    return false;
  }
  return true;
}

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    i2cErrors++;
    return false;
  }
  if (Wire.requestFrom(addr, len) != len) {
    i2cErrors++;
    return false;
  }
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// ----------------------------- serial output --------------------------------
static char line[96];
static uint8_t lineLen;

static void lineStart(char type) {
  lineLen = 0;
  line[lineLen++] = '$';
  line[lineLen++] = type;
}

static void lineAddInt(int32_t v) {
  char tmp[12];
  ltoa(v, tmp, 10);
  line[lineLen++] = ',';
  for (char *p = tmp; *p && lineLen < sizeof(line) - 6; p++) line[lineLen++] = *p;
}

static void lineAddStr(const char *s) {
  line[lineLen++] = ',';
  while (*s && lineLen < sizeof(line) - 6) line[lineLen++] = *s++;
}

static void lineSend() {
  uint8_t cs = 0;
  for (uint8_t i = 1; i < lineLen; i++) cs ^= (uint8_t)line[i];
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  line[lineLen++] = '*';
  line[lineLen++] = HEX_DIGITS[cs >> 4];
  line[lineLen++] = HEX_DIGITS[cs & 0x0F];
  line[lineLen++] = '\r';
  line[lineLen++] = '\n';
  Serial.write((const uint8_t *)line, lineLen);
}

// ----------------------------- setup ----------------------------------------
static void setupTof() {
  // Hold every sensor in reset, then wake them one at a time and move each
  // off the shared default address 0x29.
  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);
  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    // Release XSHUT: let the breakout's own pull-up raise it (most boards
    // are not 5 V tolerant on XSHUT, so never drive it HIGH from the Nano).
    pinMode(TOF_XSHUT[i], INPUT);
    delay(10);
    tof[i].setTimeout(60);
    tofPresent[i] = tof[i].init();
    if (tofPresent[i]) {
      tof[i].setAddress(TOF_ADDR[i]);
      tof[i].setMeasurementTimingBudget(TOF_BUDGET_US);
      tof[i].startContinuous(0);
    }
    tofMm[i] = 0;
    tofStatus[i] = tofPresent[i] ? 254 : 255;
    tofAt[i] = 0;
  }
}

static void setupImu() {
  uint8_t who = 0;
  imuOk = false;
  magOk = false;
  if (!i2cRead(MPU_ADDR, MPU_WHO_AM_I, &who, 1)) return;
  imuWhoAmI = who;
  // 0x71 MPU9250, 0x73 MPU9255, 0x70 MPU6500 (same register map, no mag).
  if (who != 0x71 && who != 0x73 && who != 0x70) return;

  i2cWrite(MPU_ADDR, MPU_PWR_MGMT_1, 0x80);  // reset
  delay(100);
  i2cWrite(MPU_ADDR, MPU_PWR_MGMT_1, 0x01);  // PLL clock
  delay(10);
  i2cWrite(MPU_ADDR, MPU_CONFIG, 0x04);          // gyro DLPF 20 Hz
  i2cWrite(MPU_ADDR, MPU_SMPLRT_DIV, 0x09);      // 1 kHz / 10 = 100 Hz
  i2cWrite(MPU_ADDR, MPU_GYRO_CONFIG, 0x08);     // +-500 dps
  i2cWrite(MPU_ADDR, MPU_ACCEL_CONFIG, 0x08);    // +-4 g
  i2cWrite(MPU_ADDR, MPU_ACCEL_CONFIG2, 0x04);   // accel DLPF 20 Hz
  i2cWrite(MPU_ADDR, MPU_USER_CTRL, 0x00);       // I2C master off
  i2cWrite(MPU_ADDR, MPU_INT_PIN_CFG, 0x02);     // bypass: AK8963 on main bus
  delay(10);
  imuOk = true;

  uint8_t wia = 0;
  if (i2cRead(AK_ADDR, AK_WIA, &wia, 1) && wia == 0x48) {
    // Read factory sensitivity adjustment from fuse ROM.
    uint8_t asa[3];
    i2cWrite(AK_ADDR, AK_CNTL1, 0x00);
    delay(10);
    i2cWrite(AK_ADDR, AK_CNTL1, 0x0F);
    delay(10);
    if (i2cRead(AK_ADDR, AK_ASAX, asa, 3)) {
      for (uint8_t i = 0; i < 3; i++) magAdj[i] = ((float)asa[i] - 128.0f) / 256.0f + 1.0f;
    }
    i2cWrite(AK_ADDR, AK_CNTL1, 0x00);
    delay(10);
    i2cWrite(AK_ADDR, AK_CNTL1, 0x16);  // 16-bit, continuous 100 Hz
    delay(10);
    magOk = true;
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  analogReference(INTERNAL);
  analogRead(BATT_PIN);  // first read after a reference change is invalid

  Serial.begin(SERIAL_BAUD);
  Wire.begin();
  Wire.setClock(I2C_CLOCK);
#if defined(WIRE_HAS_TIMEOUT)
  // A wedged I2C bus must never freeze the hub (needs AVR core >= 1.8.3).
  Wire.setWireTimeout(3000, true);
#endif

  setupTof();
  setupImu();

  estopRaw = estopState = (digitalRead(ESTOP_PIN) == ESTOP_PRESSED_LEVEL) ? 1 : 0;
  lastLoopCalc = millis();
}

// ----------------------------- loop tasks -----------------------------------
static void pollTof(uint32_t now) {
  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    if (!tofPresent[i]) continue;
    uint8_t irq = tof[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if ((irq & 0x07) == 0) continue;  // no new measurement yet
    uint8_t st = tof[i].readReg(VL53L0X::RESULT_RANGE_STATUS);
    uint16_t mm = tof[i].readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    tof[i].writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    tofMm[i] = mm;
    tofStatus[i] = (st & 0x78) >> 3;
    tofAt[i] = now;
  }
}

static void sendImu(uint32_t now) {
  uint8_t b[14];
  if (!imuOk || !i2cRead(MPU_ADDR, MPU_ACCEL_XOUT_H, b, 14)) return;
  int16_t ax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ay = (int16_t)((b[2] << 8) | b[3]);
  int16_t az = (int16_t)((b[4] << 8) | b[5]);
  imuTempRaw = (int16_t)((b[6] << 8) | b[7]);
  int16_t gx = (int16_t)((b[8] << 8) | b[9]);
  int16_t gy = (int16_t)((b[10] << 8) | b[11]);
  int16_t gz = (int16_t)((b[12] << 8) | b[13]);

  if (magOk) {
    uint8_t st1 = 0;
    if (i2cRead(AK_ADDR, AK_ST1, &st1, 1) && (st1 & 0x01)) {
      uint8_t m[7];  // HXL..HZH + ST2 (reading ST2 ends the sample)
      if (i2cRead(AK_ADDR, AK_HXL, m, 7) && !(m[6] & 0x08)) {  // skip overflow
        for (uint8_t i = 0; i < 3; i++) {
          int16_t raw = (int16_t)((m[2 * i + 1] << 8) | m[2 * i]);
          float adj = raw * magAdj[i];
          magLast[i] = (int16_t)constrain(adj, -32767.0f, 32767.0f);
        }
      }
    }
  }

  lineStart('I');
  lineAddInt(now);
  lineAddInt(ax); lineAddInt(ay); lineAddInt(az);
  lineAddInt(gx); lineAddInt(gy); lineAddInt(gz);
  lineAddInt(magLast[0]); lineAddInt(magLast[1]); lineAddInt(magLast[2]);
  lineSend();
}

static void sendTof(uint32_t now) {
  lineStart('T');
  lineAddInt(now);
  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    uint8_t st = tofStatus[i];
    if (tofPresent[i] && (tofAt[i] == 0 || now - tofAt[i] > TOF_STALE_MS)) st = 254;
    lineAddInt(tofMm[i]);
    lineAddInt(st);
  }
  lineSend();
}

static uint8_t tofMask(uint32_t now) {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < TOF_COUNT; i++) {
    if (tofPresent[i] && tofAt[i] != 0 && now - tofAt[i] <= TOF_STALE_MS) mask |= (1 << i);
  }
  return mask;
}

static void sendStatus(uint32_t now) {
  char who[5];
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  who[0] = '0'; who[1] = 'x';
  who[2] = HEX_DIGITS[imuWhoAmI >> 4];
  who[3] = HEX_DIGITS[imuWhoAmI & 0x0F];
  who[4] = 0;

  uint32_t pinMv = battInit ? ((battAcc >> 4) * (uint32_t)ADC_REF_MV) / 1023UL : 0;
  // MPU9250 die temperature: raw / 333.87 + 21 C, sent in 0.1 C.
  int32_t temp10 = imuOk ? (int32_t)((imuTempRaw * 10L) / 334L + 210L) : 0;

  lineStart('S');
  lineAddInt(now);
  lineAddStr(FW_VERSION);
  lineAddStr(imuOk ? who : "none");
  lineAddInt(magOk ? 1 : 0);
  lineAddInt(tofMask(now));
  lineAddInt(estopState);
  lineAddInt((int32_t)pinMv);
  lineAddInt(temp10);
  lineAddInt(loopHz);
  lineAddInt(i2cErrors);
  lineSend();
}

static bool updateEstop(uint32_t now) {
  uint8_t raw = (digitalRead(ESTOP_PIN) == ESTOP_PRESSED_LEVEL) ? 1 : 0;
  if (raw != estopRaw) {
    estopRaw = raw;
    estopChangedAt = now;
  }
  if (estopRaw != estopState && now - estopChangedAt >= ESTOP_DEBOUNCE_MS) {
    estopState = estopRaw;
    return true;
  }
  return false;
}

static void sampleBattery() {
  uint32_t counts = analogRead(BATT_PIN);
  if (!battInit) {
    battAcc = counts << 4;
    battInit = true;
  } else {
    // EMA, alpha = 1/16, kept in 12.4 fixed point
    battAcc = battAcc - (battAcc >> 4) + counts;
  }
}

void loop() {
  uint32_t now = millis();
  loopCount++;

  if (Serial.available()) {
    if (Serial.read() == '?') sendStatus(now);
  }

  pollTof(now);

  if (updateEstop(now)) sendStatus(now);

  if (now - lastImu >= IMU_PERIOD_MS) {
    lastImu = now;
    sendImu(now);
  }
  if (now - lastTof >= TOF_PERIOD_MS) {
    lastTof = now;
    sendTof(now);
  }
  if (now - lastBatt >= BATT_PERIOD_MS) {
    lastBatt = now;
    sampleBattery();
  }
  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    sendStatus(now);
  }
  if (now - lastLoopCalc >= 1000) {
    loopHz = (uint16_t)min(loopCount, 65535UL);
    loopCount = 0;
    lastLoopCalc = now;
    // Heartbeat LED: blinks at 0.5 Hz when every sensor is healthy,
    // stays lit when the IMU or a ToF sensor is missing.
    bool allOk = imuOk && tofMask(now) == 0x0F;
    digitalWrite(LED_PIN, allOk ? !digitalRead(LED_PIN) : HIGH);
  }
}
