#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <PID_v1.h>
#include <esp32-hal-ledc.h> // Include library untuk
fungsi LEDC
// ────── PIN DEFINITIONS ──────
#define IN1_PIN 5 // L298N IN1 (maju)
#define IN2_PIN 18 // L298N IN2 (mundur)
#define ENA_PIN 19 // L298N ENA (PWM via ledc)
#define ENC_A_PIN 25 // Encoder channel A
#define ENC_B_PIN 2 // Encoder channel B
#define OLED_SDA 21 // I²C SDA
#define OLED_SCL 22 // I²C SCL

// ────── LEDC (PWM) Configuration ──────
const int LEDC_CHANNEL_PWM = 0; // Pilih channel PWM
(0-15)
const int LEDC_FREQ_PWM = 5000; // Frekuensi PWM
(Hz)
const int LEDC_RESOLUTION = 8; // Resolusi PWM
(bit, 8 bit = 0-255)
const int MAX_DUTY_CYCLE = (1 << LEDC_RESOLUTION)
- 1; // 2^8 - 1 = 255 (yaitu 255)
// ────── OLED SETUP ──────
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(
U8G2_R0,
/* reset=*/ U8X8_PIN_NONE,
/* clock=*/ OLED_SCL,
/* data=*/ OLED_SDA
);
// ────── ENCODER & GEARBOX SPECS ──────
const double pulsesPerMotorRev = 11.0;
const double gearRatio = 4.4;
const double quadratureFactor = 4.0; // ×4 untuk
A+B quadrature
const double pulsesPerOutputRev = pulsesPerMotorRev
* gearRatio * quadratureFactor; // 11 * 4.4 * 4 =
193.6 pulsa/putaran output
// ────── CONTROL VARIABLES ──────
volatile long encoderCount = 0;
unsigned long lastT = 0;
double InputRPM = 0;
double SetpointRPM = 300; // Contoh Setpoint
Awal
double OutputPID = 0;
// ────── PID TUNING ──────
// Nilai Kp, Ki, Kd Awal yang lebih konservatif
untuk debugging
// Tuning ini harus dilakukan lagi setelah masalah
dasar teratasi.
double Kp = 12.412, Ki = 0.593, Kd = 0.172; // Nilai
PID saat ini
PID motorPID(&InputRPM, &OutputPID, &SetpointRPM,
Kp, Ki, Kd, DIRECT);
// ────── RPM Measurement & Filtering ──────
const unsigned long RPM_SAMPLE_PERIOD_MS = 20; //
Periode pengukuran RPM (ms)
// Parameter filter EMA (Exponential Moving Average)
const float EMA_ALPHA = 0.1; // alpha = 0.1 berarti 10% dari nilai baru, 90% dari nilai lama
double filteredInputRPM = 0; // Variabel untuk menyimpan RPM yang sudah difilter

// ────── Motor Max RPM for Kff ──────
// Ini adalah nilai default saat boot. Dapat diubah
via serial (dari MATLAB).
double MOTOR_MAX_RPM_OUTPUT = 1000.0;
// ────── ISR Quadrature ──────
void IRAM_ATTR ISR_A() {
bool b = digitalRead(ENC_B_PIN);
encoderCount += b ? +1 : -1;
}
void IRAM_ATTR ISR_B() {
bool a = digitalRead(ENC_A_PIN);
encoderCount += a ? -1 : +1;
}
// ────── Draw on OLED ──────
void drawOLED(double sp, double pv) {
char buf[16];
u8g2.clearBuffer();
u8g2.setFont(u8g2_font_ncenB08_tr);
u8g2.drawStr(0, 10, "Motor RPM");
u8g2.setFont(u8g2_font_helvB12_tr);
sprintf(buf, "SP:%4.0f", sp); u8g2.drawStr(0, 30,
buf);
sprintf(buf, "PV:%4.0f", pv); u8g2.drawStr(0, 50,
buf);
u8g2.sendBuffer();
}
bool motorEnabled = false;
void setup() {
Serial.begin(115200);
while (!Serial);
// 1) Motor driver
pinMode(IN1_PIN, OUTPUT);
pinMode(IN2_PIN, OUTPUT);
pinMode(ENA_PIN, OUTPUT);
digitalWrite(IN1_PIN, LOW);
digitalWrite(IN2_PIN, LOW);
// Konfigurasi LEDC untuk pin ENA
ledcAttach(ENA_PIN, LEDC_FREQ_PWM,
LEDC_RESOLUTION); // Menggunakan ledcAttach
ledcWrite(LEDC_CHANNEL_PWM, 0); // Pastikan PWM mati di awal

// 2) Encoder quadrature
pinMode(ENC_A_PIN, INPUT_PULLUP);
pinMode(ENC_B_PIN, INPUT_PULLUP);
attachInterrupt(digitalPinToInterrupt(ENC_A_PIN),
ISR_A, CHANGE);
attachInterrupt(digitalPinToInterrupt(ENC_B_PIN),
ISR_B, CHANGE);
lastT = millis();
// 3) PID
motorPID.SetMode(AUTOMATIC);
motorPID.SetSampleTime(RPM_SAMPLE_PERIOD_MS);
motorPID.SetOutputLimits(-MAX_DUTY_CYCLE,
MAX_DUTY_CYCLE);
// 4) OLED
Wire.begin(OLED_SDA, OLED_SCL);
u8g2.begin();
// 5) Header serial
Serial.println("time_ms,SP,PV_Filtered,PV_Raw,Duty
Cycle");
Serial.println("Commands: ON, OFF, <RPM>,
Kp,Ki,Kd, MAXRPM,<value>");
}
void loop() {
unsigned long now = millis();
// 1) Hitung RPM tiap RPM_SAMPLE_PERIOD_MS
(quadrature)
if (now - lastT >= RPM_SAMPLE_PERIOD_MS) {
double dtMin = (now - lastT) / 60000.0; // Waktu
dalam menit
lastT = now;
noInterrupts();
long cnt = encoderCount;
encoderCount = 0;
interrupts();
// Hitung RPM mentah
double rawInputRPM = (abs(cnt) /
pulsesPerOutputRev) / dtMin;
// Terapkan filter EMA pada RPM
if (filteredInputRPM == 0 && rawInputRPM > 0) {
filteredInputRPM = rawInputRPM;
} else {
filteredInputRPM = EMA_ALPHA * rawInputRPM +
(1.0 - EMA_ALPHA) * filteredInputRPM;
}
InputRPM = filteredInputRPM; // Gunakan RPM yang
sudah difilter untuk PID
// 2) Compute PID
motorPID.Compute();
// 3) Feed-forward
const double Kff = (MOTOR_MAX_RPM_OUTPUT != 0) ?
(double)MAX_DUTY_CYCLE / MOTOR_MAX_RPM_OUTPUT : 0;
double dutyD = Kff * SetpointRPM + OutputPID;
int duty = constrain((int)dutyD, 0,
MAX_DUTY_CYCLE);
// 4) Arah & PWM
if (motorEnabled && duty > 0) {
digitalWrite(IN1_PIN, HIGH);
digitalWrite(IN2_PIN, LOW);
ledcWrite(ENA_PIN, duty); // Gunakan ledcWrite
} else {
digitalWrite(IN1_PIN, LOW);
digitalWrite(IN2_PIN, LOW);
ledcWrite(ENA_PIN, 0); // Matikan PWM dengan
ledcWrite
}
// 5) OLED + serial
drawOLED(SetpointRPM, InputRPM);
Serial.printf("%lu,%.1f,%.1f,%.1f,%d\n", now,
SetpointRPM, filteredInputRPM, rawInputRPM, duty);
// --- DEBUGGING: Print Duty Cycle ---
if (motorEnabled) { // Hanya cetak jika motor
diharapkan aktif
Serial.printf("DEBUG: Current Duty Cycle
sent to motor: %d\n", duty);
}
// --- END DEBUGGING ---
}
// 6) Serial commands
if (Serial.available()) {
String cmd = Serial.readStringUntil('\n');
cmd.trim();
if (cmd.equalsIgnoreCase("ON")) {
motorEnabled = true;
Serial.println("Motor ENABLED");
}
else if (cmd.equalsIgnoreCase("OFF")) {
motorEnabled = false;
Serial.println("Motor DISABLED");
}
else if (cmd.startsWith("MAXRPM,")) {
  double max_rpm_val =
cmd.substring(7).toDouble();
if (max_rpm_val > 0) {
MOTOR_MAX_RPM_OUTPUT = max_rpm_val;
Serial.printf("MOTOR_MAX_RPM_OUTPUT set to
%.1f\n", MOTOR_MAX_RPM_OUTPUT);
} else {
Serial.println("Invalid MAXRPM value. Must
be greater than 0.");
}
}
else if (cmd.indexOf(',') > 0) {
int i1 = cmd.indexOf(','), i2 =
cmd.indexOf(',', i1+1);
double p = cmd.substring(0,i1).toDouble();
double i = cmd.substring(i1+1,i2).toDouble();
double d = cmd.substring(i2+1).toDouble();
Kp=p; Ki=i; Kd=d;
motorPID.SetTunings(Kp,Ki,Kd);
Serial.printf("PID=%.2f,%.2f,%.2f\n",Kp,Ki,Kd)
;
}
else { // Perintah untuk Setpoint RPM
double v = cmd.toDouble();
if (v >= 0 && v <= MOTOR_MAX_RPM_OUTPUT) {
SetpointRPM = v;
Serial.printf("Setpoint=%.1f\n",SetpointRPM)
;
} else {
Serial.printf("Setpoint out of range (0-
%.0f)\n", MOTOR_MAX_RPM_OUTPUT);
}
}
}
}