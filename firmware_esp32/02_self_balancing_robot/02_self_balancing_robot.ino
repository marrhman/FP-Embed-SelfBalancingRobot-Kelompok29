/*
 * ============================================================================
 * 02_self_balancing_robot.ino — Firmware Utama Self-Balancing Robot ESP32
 * Fitur:
 *   1. Pembacaan MPU6050 (I2C 400kHz + DLPF 44Hz anti getaran motor)
 *   2. Kalibrasi bias Gyro otomatis 2 detik saat menyala
 *   3. Complementary Filter (alpha = 0.98, loop tetap 200 Hz / 5 ms)
 *   4. Kendali PID + Deadzone Compensation L298N + Safety Cutoff (> 45 deg)
 *   5. Wi-Fi Access Point (SSID: SelfBalanceBot_AP, Pass: 12345678)
 *      Buka http://192.168.4.1 di browser HP untuk Remote Control + Live PID Tuning!
 *   6. Simpan parameter Kp/Ki/Kd & Setpoint ke Flash ESP32 (tidak hilang saat OFF)
 *
 * Pinout ESP32-S3 (sesuai wiring_pcb_bolong_saklar.html):
 *   MPU6050 : SDA = GPIO 21, SCL = GPIO 20 (VCC -> 3V3, GND -> GND)
 *   L298N L : ENA = GPIO 4,  IN1 = GPIO 5,  IN2 = GPIO 6 (Lepas jumper ENA!)
 *   L298N R : IN3 = GPIO 7,  IN4 = GPIO 8,  ENB = GPIO 9 (Lepas jumper ENB!)
 * ============================================================================
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ======================= PENGATURAN ORIENTASI & ARAH =======================
// Ubah true/false di bawah ini sesuai hasil 01_test_hardware_awal.ino!
const bool USE_PITCH_Y_AXIS   = false; // false = pakai sumbu X, true = jika MPU6050 dipasang miring 90 deg (sumbu Y)
const bool INVERT_ANGLE_SIGN  = false; // true = jika miring ke depan terbaca minus (-)
const bool INVERT_LEFT_MOTOR  = false; // true = jika roda kiri berputar terbalik
const bool INVERT_RIGHT_MOTOR = false; // true = jika roda kanan berputar terbalik

// ======================= KONFIGURASI WI-FI AP ==============================
const char* AP_SSID = "SelfBalanceBot_AP";
const char* AP_PASS = "12345678";

// ======================= PINOUT HARDWARE (ESP32-S3) ========================
const int PIN_SDA = 21;
const int PIN_SCL = 20;
const int PIN_ENA = 4;
const int PIN_IN1 = 5;
const int PIN_IN2 = 6;
const int PIN_IN3 = 7;
const int PIN_IN4 = 8;
const int PIN_ENB = 9;

const uint8_t MPU_ADDR = 0x68;
const int PWM_FREQ = 1000;
const int PWM_RES  = 8; // 0..255

// ======================= PARAMETER KENDALI (BISA DIUBAH DARI HP) ===========
float Kp             = 18.0f;  // Nilai awal konservatif; sesuaikan lewat uji fisik
float Ki             = 0.0f;   // Tambahkan setelah Kp dan Kd stabil
float Kd             = 0.8f;   // Nilai awal untuk meredam osilasi
float alphaFilter    = 0.98f;  // Complementary Filter alpha (0.96..0.99)
float setpointOffset = 0.0f;   // Koreksi titik seimbang alami robot (derajat)
int   minPwmDeadzone = 45;     // Kompensasi gesekan awal motor TT + L298N (35..65)
float maxFallAngle   = 45.0f;  // Cutoff aman jika robot terjatuh

// ======================= VARIABEL STATE ====================================
float gyroBias = 0.0f;
float estAngle = 0.0f;
float estGyroRate = 0.0f;
float pidIntegral = 0.0f;
int   lastPwmL = 0;
int   lastPwmR = 0;
bool  isFallen = false;

// Perintah Remote Control HP
float remotePitchCmd = 0.0f;   // + maju (miring depan), - mundur (miring belakang)
int   remoteTurnCmd  = 0;      // + belok kiri, - belok kanan
float moveTiltDeg    = 3.2f;   // Sudut miring saat tombol Maju/Mundur ditekan
int   turnPwmAmt     = 55;     // Beda PWM saat berbelok

const unsigned long LOOP_US = 5000; // 5 ms = 200 Hz
unsigned long lastLoopUs = 0;

WebServer server(80);
Preferences prefs;

// ======================= FUNGSI MPU6050 ====================================
void mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool initMPU6050() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000); // 400 kHz Fast I2C
  delay(50);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00); // Wake up
  if (Wire.endTransmission() != 0) return false;

  mpuWriteReg(0x1A, 0x03); // DLPF ~44 Hz (meredam getaran motor!)
  mpuWriteReg(0x1B, 0x00); // Gyro ±250 deg/s (131 LSB/(deg/s))
  mpuWriteReg(0x1C, 0x00); // Accel ±2g
  return true;
}

bool readMPU6050(float &accAngleDeg, float &gyroDegPerSec) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temp
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  (void)gz;

  if (!USE_PITCH_Y_AXIS) {
    accAngleDeg   = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0f / PI;
    gyroDegPerSec = -((float)gy / 131.0f);
  } else {
    accAngleDeg   = atan2((float)ay, sqrt((float)ax * ax + (float)az * az)) * 180.0f / PI;
    gyroDegPerSec = ((float)gx / 131.0f);
  }

  if (INVERT_ANGLE_SIGN) {
    accAngleDeg   = -accAngleDeg;
    gyroDegPerSec = -gyroDegPerSec;
  }
  return true;
}

void calibrateGyro() {
  Serial.println("Kalibrasi Gyro 2 detik... JAGA ROBOT DIAM!");
  float sumGyro = 0.0f;
  float sumAcc  = 0.0f;
  int samples   = 400;
  int valid     = 0;

  for (int i = 0; i < samples; i++) {
    float a, g;
    if (readMPU6050(a, g)) {
      sumAcc  += a;
      sumGyro += g;
      valid++;
    }
    delay(5);
  }

  if (valid > 0) {
    gyroBias = sumGyro / valid;
    estAngle = sumAcc / valid;
  }
  Serial.printf("Kalibrasi selesai! GyroBias=%.3f deg/s | SudutAwal=%.2f deg\n", gyroBias, estAngle);
}

// ======================= FUNGSI MOTOR L298N ================================
void writePwm(int pin, int pwmVal) {
  pwmVal = constrain(pwmVal, 0, 255);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, pwmVal);
#else
  int ch = (pin == PIN_ENA) ? 0 : 1;
  ledcWrite(ch, pwmVal);
#endif
}

int applyDeadzone(float rawCmd) {
  if (fabs(rawCmd) < 2.0f) return 0;
  int sign = (rawCmd > 0) ? 1 : -1;
  int mag  = (int)fabs(rawCmd) + minPwmDeadzone;
  mag = constrain(mag, 0, 255);
  return sign * mag;
}

void setMotors(int leftCmd, int rightCmd) {
  if (INVERT_LEFT_MOTOR)  leftCmd  = -leftCmd;
  if (INVERT_RIGHT_MOTOR) rightCmd = -rightCmd;

  leftCmd  = constrain(leftCmd, -255, 255);
  rightCmd = constrain(rightCmd, -255, 255);
  lastPwmL = leftCmd;
  lastPwmR = rightCmd;

  // Motor Kiri
  if (leftCmd > 0) {
    digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
  } else if (leftCmd < 0) {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
  } else {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, LOW);
  }
  writePwm(PIN_ENA, abs(leftCmd));

  // Motor Kanan
  if (rightCmd > 0) {
    digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
  } else if (rightCmd < 0) {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
  } else {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW);
  }
  writePwm(PIN_ENB, abs(rightCmd));
}

// ======================= SIMPAN / MUAT PID (NVS FLASH) =====================
void loadParams() {
  prefs.begin("balbot", true);
  Kp             = prefs.getFloat("kp", Kp);
  Ki             = prefs.getFloat("ki", Ki);
  Kd             = prefs.getFloat("kd", Kd);
  setpointOffset = prefs.getFloat("off", setpointOffset);
  minPwmDeadzone = prefs.getInt("dz", minPwmDeadzone);
  prefs.end();
}

void saveParams() {
  prefs.begin("balbot", false);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("off", setpointOffset);
  prefs.putInt("dz", minPwmDeadzone);
  prefs.end();
}

// ======================= HALAMAN WEB REMOTE SMARTPHONE =====================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Self-Balancing Robot Remote</title>
<style>
  body{margin:0;padding:14px;background:#0b1220;color:#e2e8f0;font-family:system-ui,sans-serif;text-align:center}
  h2{margin:0 0 8px;color:#4ade80;font-size:18px}
  .stats{display:flex;justify-content:center;gap:10px;margin-bottom:12px;font-size:13px}
  .pill{background:#132033;border:1px solid #243b57;border-radius:8px;padding:6px 10px}
  .grid{display:grid;grid-template-columns:repeat(3,86px);gap:10px;justify-content:center;margin:12px auto}
  .btn{height:68px;border:none;border-radius:14px;background:#1e293b;color:#fff;font-size:16px;font-weight:700;border:1px solid #334155;touch-action:none}
  .btn:active,.btn.on{background:#16a34a;border-color:#4ade80}
  .stop{background:#7f1d1d;border-color:#ef4444}
  .card{max-width:340px;margin:12px auto;background:#111c2d;border:1px solid #22354f;border-radius:12px;padding:12px;text-align:left}
  .row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;font-size:13px}
  input[type=number]{width:82px;padding:5px;border-radius:6px;border:1px solid #334155;background:#0b1220;color:#38bdf8;font-weight:700;text-align:right}
  .act{width:100%;padding:10px;border:none;border-radius:8px;font-weight:700;margin-top:8px;cursor:pointer}
  .apply{background:#0284c7;color:#fff}
  .save{background:#16a34a;color:#fff}
</style>
</head>
<body>
  <h2>🤖 Self-Balancing Robot Remote</h2>
  <div class="stats">
    <div class="pill">Sudut: <b id="ang">0.0°</b></div>
    <div class="pill">PWM: <b id="pwm">0</b></div>
    <div class="pill">Status: <b id="st">OK</b></div>
  </div>

  <div class="grid">
    <div></div>
    <button class="btn" ontouchstart="cmd('fwd')" ontouchend="cmd('stop')" onmousedown="cmd('fwd')" onmouseup="cmd('stop')">▲<br>Maju</button>
    <div></div>
    <button class="btn" ontouchstart="cmd('left')" ontouchend="cmd('stop')" onmousedown="cmd('left')" onmouseup="cmd('stop')">◀<br>Kiri</button>
    <button class="btn stop" onclick="cmd('stop')">■<br>STOP</button>
    <button class="btn" ontouchstart="cmd('right')" ontouchend="cmd('stop')" onmousedown="cmd('right')" onmouseup="cmd('stop')">▶<br>Kanan</button>
    <div></div>
    <button class="btn" ontouchstart="cmd('back')" ontouchend="cmd('stop')" onmousedown="cmd('back')" onmouseup="cmd('stop')">▼<br>Mundur</button>
    <div></div>
  </div>

  <div class="card">
    <div style="font-weight:700;color:#93c5fd;margin-bottom:6px">🎛️ Live PID Tuning (Tanpa Upload Ulang!)</div>
    <div class="row"><span>Kp (Proportional)</span><input id="kp" type="number" step="0.5"></div>
    <div class="row"><span>Ki (Integral)</span><input id="ki" type="number" step="1"></div>
    <div class="row"><span>Kd (Derivative)</span><input id="kd" type="number" step="0.05"></div>
    <div class="row"><span>Setpoint Offset (°)</span><input id="off" type="number" step="0.1"></div>
    <div class="row"><span>Min PWM Deadzone</span><input id="dz" type="number" step="5"></div>
    <button class="act apply" onclick="applyPid(false)">Terapkan Sekarang</button>
    <button class="act save" onclick="applyPid(true)">💾 Simpan Permanen ke ESP32</button>
    <div id="msg" style="font-size:12px;color:#4ade80;margin-top:6px;text-align:center"></div>
  </div>

<script>
function cmd(c){ fetch('/cmd?c=' + c).catch(()=>{}); }
function loadState(){
  fetch('/state').then(r=>r.json()).then(d=>{
    document.getElementById('ang').textContent = d.ang.toFixed(1)+'°';
    document.getElementById('pwm').textContent = d.pwm;
    document.getElementById('st').textContent = d.fall ? 'JATUH' : 'SEIMBANG';
    if(!window._init){
      window._init = true;
      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;
      document.getElementById('off').value = d.off;
      document.getElementById('dz').value = d.dz;
    }
  }).catch(()=>{});
}
function applyPid(save){
  const q = `kp=${kp.value}&ki=${ki.value}&kd=${kd.value}&off=${off.value}&dz=${dz.value}&save=${save?1:0}`;
  fetch('/pid?' + q).then(r=>r.text()).then(t=>{
    document.getElementById('msg').textContent = t;
    setTimeout(()=>document.getElementById('msg').textContent='', 2500);
  });
}
setInterval(loadState, 300);
loadState();
</script>
</body>
</html>
)rawliteral";

void setupWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("Wi-Fi AP Aktif! SSID: ");
  Serial.print(AP_SSID);
  Serial.print(" | Buka di HP: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", []() {
    server.send_P(200, "text/html", HTML_PAGE);
  });

  server.on("/cmd", []() {
    String c = server.arg("c");
    if (c == "fwd")       { remotePitchCmd =  moveTiltDeg; remoteTurnCmd = 0; }
    else if (c == "back") { remotePitchCmd = -moveTiltDeg; remoteTurnCmd = 0; }
    else if (c == "left") { remotePitchCmd = 0;            remoteTurnCmd =  turnPwmAmt; }
    else if (c == "right"){ remotePitchCmd = 0;            remoteTurnCmd = -turnPwmAmt; }
    else                  { remotePitchCmd = 0;            remoteTurnCmd = 0; }
    server.send(200, "text/plain", "OK");
  });

  server.on("/pid", []() {
    if (server.hasArg("kp"))  Kp             = server.arg("kp").toFloat();
    if (server.hasArg("ki"))  Ki             = server.arg("ki").toFloat();
    if (server.hasArg("kd"))  Kd             = server.arg("kd").toFloat();
    if (server.hasArg("off")) setpointOffset = server.arg("off").toFloat();
    if (server.hasArg("dz"))  minPwmDeadzone = server.arg("dz").toInt();
    pidIntegral = 0.0f;

    if (server.arg("save") == "1") {
      saveParams();
      server.send(200, "text/plain", "✅ Tersimpan permanen ke Flash ESP32!");
    } else {
      server.send(200, "text/plain", "✅ Parameter PID diterapkan!");
    }
  });

  server.on("/state", []() {
    char buf[180];
    snprintf(buf, sizeof(buf),
      "{\"ang\":%.2f,\"pwm\":%d,\"fall\":%d,\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"off\":%.2f,\"dz\":%d}",
      estAngle, (lastPwmL + lastPwmR) / 2, isFallen ? 1 : 0, Kp, Ki, Kd, setpointOffset, minPwmDeadzone);
    server.send(200, "application/json", buf);
  });

  server.begin();
}

// ======================= SETUP & LOOP UTAMA (200 Hz) =======================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENB, 1);
#endif
  setMotors(0, 0);

  loadParams();

  if (!initMPU6050()) {
    Serial.println("[ERROR] MPU6050 tidak ditemukan! Periksa kabel SDA(21), SCL(20), 3V3, GND.");
    while (true) { delay(500); }
  }

  calibrateGyro();
  setupWebServer();
  lastLoopUs = micros();
}

void loop() {
  server.handleClient();

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_US) return;
  float dt = (nowUs - lastLoopUs) / 1000000.0f;
  lastLoopUs = nowUs;

  // 1. Baca MPU6050 + Complementary Filter
  float accAngle = 0.0f, gyroRate = 0.0f;
  if (!readMPU6050(accAngle, gyroRate)) return;

  estGyroRate = gyroRate - gyroBias;
  estAngle = alphaFilter * (estAngle + estGyroRate * dt) + (1.0f - alphaFilter) * accAngle;

  // 2. Safety Cutoff jika terjatuh (> 45 deg), otomatis aktif lagi saat ditegakkan (< 12 deg)
  if (fabs(estAngle - setpointOffset) > maxFallAngle) {
    isFallen = true;
  } else if (isFallen && fabs(estAngle - setpointOffset) < 12.0f) {
    isFallen = false;
    pidIntegral = 0.0f;
  }

  if (isFallen) {
    setMotors(0, 0);
    return;
  }

  // 3. Hitung PID Keseimbangan
  float targetAngle = setpointOffset + remotePitchCmd;
  float error = estAngle - targetAngle;

  pidIntegral += error * dt;
  pidIntegral = constrain(pidIntegral, -15.0f, 15.0f); // Anti-windup

  float pidOutput = (Kp * error) + (Ki * pidIntegral) + (Kd * estGyroRate);

  // 4. Kompensasi Deadzone L298N + Mixing Belok Differential
  int basePwm = applyDeadzone(pidOutput);
  int leftPwm  = basePwm + remoteTurnCmd;
  int rightPwm = basePwm - remoteTurnCmd;

  setMotors(leftPwm, rightPwm);
}
