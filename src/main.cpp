#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Servo.h>

// --- KONFIGURASI PIN ---
const uint8_t PIN_POT       = A0;
const uint8_t PIN_BTN_RESET = 2;   // Active LOW (INPUT_PULLUP)
const uint8_t PIN_ALARM     = 6;   // Buzzer + LED (via resistor) paralel di D6
const uint8_t PIN_SERVO     = 9;
const uint8_t PIN_SD_CS     = 10;

// --- KONSTANTA SISTEM & KALIBRASI ---
const uint8_t  MPU_ADDR          = 0x68;
const int      VALVE_OPEN_DEG    = 0;     // Katup gas aman (terbuka)
const int      VALVE_CLOSED_DEG  = 90;    // Katup gas darurat (tertutup)

const float    DEADZONE_G        = 0.35f; // Getaran <= 0.35g diabaikan (dianggap tenang)
const float    THRESH_MIN_G      = 0.60f; // Potensio mentok kiri (sensitif)
const float    THRESH_MAX_G      = 1.80f; // Potensio mentok kanan (hanya gempa hebat)

const uint32_t SAMPLE_INTERVAL   = 100;   // Sampling sensor tiap 100ms
const uint32_t ALARM_BLINK_MS    = 250;   // Interval kedip LED & beep buzzer
const uint32_t LOG_INTERVAL_MS   = 2000;  // Catat blackbox tiap 2 detik (anti-spam)
const uint32_t PRINT_COOLDOWN_MS = 600;   // Jeda minimal cetak perubahan di Serial
const uint32_t DEBOUNCE_MS       = 50;    // Anti-bouncing tombol reset

// --- STATE MACHINE ---
enum SystemState {
  STATE_SAFE,
  STATE_ALARM
};

SystemState currentState = STATE_SAFE;
Servo gasValve;

// --- VARIABEL TIMING & STATUS ---
bool     sdReady             = false;
bool     alarmToggle         = false;
bool     calmNotified        = false;
uint32_t lastSampleTime      = 0;
uint32_t lastBlinkTime       = 0;
uint32_t lastLogTime         = 0;
uint32_t lastPrintTime       = 0;

// Variabel debounce tombol
bool     lastBtnReading      = HIGH;
bool     btnState            = HIGH;
uint32_t lastDebounce        = 0;

// Data sensor & pelacak perubahan (anti-spam)
float ax = 0.0f, ay = 0.0f, az = 1.0f;
float vibrationG             = 0.0f;
float thresholdG             = 1.0f;
float lastPrintedVib         = 0.0f;
float lastPrintedThresh      = 0.0f;

// =========================================================================
// FUNGSI HELPER HARDWARE
// =========================================================================

void initMPU6050() {
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // Register PWR_MGMT_1
  Wire.write(0x00); // Bangunkan MPU6050 dari mode sleep
  Wire.endTransmission(true);
}

void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Register awal ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true);

  if (Wire.available() == 6) {
    // Wajib baca berurutan agar AVR-GCC tidak menukar urutan High/Low byte!
    uint8_t xH = Wire.read(); uint8_t xL = Wire.read();
    uint8_t yH = Wire.read(); uint8_t yL = Wire.read();
    uint8_t zH = Wire.read(); uint8_t zL = Wire.read();

    int16_t rawX = (int16_t)((xH << 8) | xL);
    int16_t rawY = (int16_t)((yH << 8) | yL);
    int16_t rawZ = (int16_t)((zH << 8) | zL);

    // Konversi ke satuan gravitasi (g) skala default +/- 2g
    ax = rawX / 16384.0f;
    ay = rawY / 16384.0f;
    az = rawZ / 16384.0f;

    // Hitung deviasi terbesar (posisi diam normal: X=0, Y=0, Z=1g)
    float devX = fabs(ax);
    float devY = fabs(ay);
    float devZ = fabs(az - 1.0f);
    float rawVib = max(devX, max(devY, devZ));

    // Terapkan deadzone: getaran kecil di bawah 0.35g dianggap tenang (0.00g)
    vibrationG = (rawVib <= DEADZONE_G) ? 0.0f : rawVib;
  }
}

void logToBlackbox(const char* eventLabel, const char* valveStatus) {
  if (!sdReady) return;

  File logFile = SD.open("blackbox.csv", FILE_WRITE);
  if (logFile) {
    char row[75];
    char strDetik[10], strVib[8], strThresh[8];

    // Ubah angka desimal ke teks rapi agar kolom sejajar
    dtostrf(millis() / 1000.0f, 4, 1, strDetik);
    dtostrf(vibrationG, 4, 2, strVib);
    dtostrf(thresholdG, 4, 2, strThresh);

    snprintf(row, sizeof(row), "%s dtk | %-17s | %s g  | %s g | %s",
             strDetik, eventLabel, strVib, strThresh, valveStatus);

    logFile.println(row);
    logFile.close();
  } else {
    Serial.println(F("[SD ERROR] Gagal menulis ke blackbox.csv!"));
  }
}

void triggerAlarm(uint32_t now) {
  currentState = STATE_ALARM;
  calmNotified = false;
  alarmToggle  = false;
  lastLogTime  = now;

  gasValve.write(VALVE_CLOSED_DEG); // Tutup katup gas!

  Serial.println(F("\n========================================="));
  Serial.println(F("[!!!] PERINGATAN GEMPA TERDETEKSI [!!!]"));
  Serial.print(F("Getaran: ")); Serial.print(vibrationG, 2);
  Serial.print(F("g | Ambang Batas: ")); Serial.print(thresholdG, 2); Serial.println(F("g"));
  Serial.println(F("Aksi: Katup Gas DITUTUP (90 deg) & Log Blackbox dimulai."));
  Serial.println(F("========================================="));

  logToBlackbox("GEMPA TERDETEKSI", "TERTUTUP");
}

void resetSystem() {
  // Cukup di bawah ambang batas (tidak harus pas 0) untuk bisa di-reset
  if (vibrationG > thresholdG) {
    Serial.print(F("[WARN] Reset ditolak! Getaran ("));
    Serial.print(vibrationG, 2);
    Serial.print(F("g) masih di atas batas ("));
    Serial.print(thresholdG, 2);
    Serial.println(F("g)."));
    return;
  }

  currentState   = STATE_SAFE;
  alarmToggle    = false;
  calmNotified   = false;
  lastPrintedVib = vibrationG;

  gasValve.write(VALVE_OPEN_DEG);
  noTone(PIN_ALARM);
  digitalWrite(PIN_ALARM, LOW);

  Serial.println(F("\n[OK] Sistem di-reset. Katup Gas DIBUKA. Status: AMAN.\n"));
  logToBlackbox("SISTEM DI-RESET", "TERBUKA");
}

// =========================================================================
// SETUP & MAIN LOOP
// =========================================================================

void setup() {
  Serial.begin(115200);
  Serial.println(F("\n--- SEISMIC EARLY WARNING & BLACKBOX LOGGER ---"));

  pinMode(PIN_BTN_RESET, INPUT_PULLUP);
  pinMode(PIN_ALARM, OUTPUT);

  gasValve.attach(PIN_SERVO);
  gasValve.write(VALVE_OPEN_DEG);

  initMPU6050();
  Serial.println(F("[OK] MPU6050 (I2C) siap."));

  if (SD.begin(PIN_SD_CS)) {
    sdReady = true;
    Serial.println(F("[OK] MicroSD Blackbox (SPI) siap."));
    if (!SD.exists("blackbox.csv")) {
      File f = SD.open("blackbox.csv", FILE_WRITE);
      if (f) {
        f.println(F("Waktu    | Kejadian          | Getaran | Batas  | Katup Gas"));
        f.println(F("-------------------------------------------------------------"));
        f.close();
      }
    }
  } else {
    sdReady = false;
    Serial.println(F("[WARN] MicroSD tidak terdeteksi! Mode Fail-Safe aktif."));
  }

  // Baca kondisi awal agar tidak langsung spam saat start
  thresholdG = THRESH_MIN_G + (analogRead(PIN_POT) / 1023.0f) * (THRESH_MAX_G - THRESH_MIN_G);
  readMPU6050();
  lastPrintedThresh = thresholdG;
  lastPrintedVib    = vibrationG;

  Serial.print(F("[SIAP] Ambang Batas awal: "));
  Serial.print(thresholdG, 2);
  Serial.print(F("g | Deadzone: "));
  Serial.print(DEADZONE_G, 2);
  Serial.println(F("g"));
  Serial.println(F("Memantau getaran (hanya mencetak saat ada perubahan)...\n"));
}

void loop() {
  uint32_t now = millis();

  // 1. Baca Sensor & Potensiometer secara periodik (Non-blocking)
  if (now - lastSampleTime >= SAMPLE_INTERVAL) {
    lastSampleTime = now;

    int rawPot = analogRead(PIN_POT);
    thresholdG = THRESH_MIN_G + (rawPot / 1023.0f) * (THRESH_MAX_G - THRESH_MIN_G);

    readMPU6050();

    if (currentState == STATE_SAFE) {
      // Trigger gempa jika melewati ambang batas
      if (vibrationG > thresholdG) {
        triggerAlarm(now);
      } else if (now - lastPrintTime >= PRINT_COOLDOWN_MS) {
        // Cetak HANYA jika potensio diputar atau getaran berubah signifikan
        if (fabs(thresholdG - lastPrintedThresh) >= 0.10f) {
          lastPrintedThresh = thresholdG;
          lastPrintTime = now;
          Serial.print(F("[POTENSIO] Ambang batas diubah ke: "));
          Serial.print(thresholdG, 2);
          Serial.println(F("g"));
        } else if (fabs(vibrationG - lastPrintedVib) >= 0.15f) {
          lastPrintedVib = vibrationG;
          lastPrintTime = now;
          Serial.print(F("[PANTAU] Getaran: "));
          Serial.print(vibrationG, 2);
          Serial.print(F("g | Batas: "));
          Serial.print(thresholdG, 2);
          Serial.println(F("g (Aman)"));
        }
      }
    } else if (currentState == STATE_ALARM) {
      if (vibrationG > thresholdG) {
        calmNotified = false;
        // Rekam & tampilkan log tiap 2 detik saja selama gempa aktif
        if (now - lastLogTime >= LOG_INTERVAL_MS) {
          lastLogTime = now;
          logToBlackbox("GEMPA BERLANGSUNG", "TERTUTUP");
          Serial.print(F("[BLACKBOX] X:")); Serial.print(ax, 2);
          Serial.print(F(" Y:")); Serial.print(ay, 2);
          Serial.print(F(" Z:")); Serial.print(az, 2);
          Serial.print(F(" | Vib:")); Serial.print(vibrationG, 2); Serial.println(F("g"));
        }
      } else if (!calmNotified) {
        // Beri tahu 1x saja begitu getaran masuk zona aman
        calmNotified = true;
        Serial.println(F("[INFO] Getaran sudah reda. Tekan tombol hijau untuk RESET."));
      }
    }
  }

  // 2. Pola Alarm Buzzer & LED serentak di 1 pin (Non-blocking)
  if (currentState == STATE_ALARM) {
    if (now - lastBlinkTime >= ALARM_BLINK_MS) {
      lastBlinkTime = now;
      alarmToggle = !alarmToggle;

      if (alarmToggle) {
        tone(PIN_ALARM, 1200);
      } else {
        noTone(PIN_ALARM);
        digitalWrite(PIN_ALARM, LOW);
      }
    }
  }

  // 3. Cek Tombol Reset (Non-blocking Debounce)
  bool reading = digitalRead(PIN_BTN_RESET);
  if (reading != lastBtnReading) {
    lastDebounce = now;
  }
  if ((now - lastDebounce) > DEBOUNCE_MS) {
    if (reading != btnState) {
      btnState = reading;
      if (btnState == LOW && currentState == STATE_ALARM) {
        resetSystem();
      }
    }
  }
  lastBtnReading = reading;

  // 4. Baca Perintah 'READ' dari Serial Monitor (UART RX)
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("READ")) {
      if (sdReady) {
        File readFile = SD.open("blackbox.csv");
        if (readFile) {
          Serial.println(F("\n--- RIWAYAT BLACKBOX GEMPA (SPI MICROSD) ---"));
          while (readFile.available()) {
            Serial.write(readFile.read());
          }
          readFile.close();
          Serial.println(F("--- AKHIR DATA BLACKBOX ---\n"));
        } else {
          Serial.println(F("[SD ERROR] File blackbox.csv tidak ditemukan!"));
        }
      } else {
        Serial.println(F("[WARN] MicroSD tidak aktif."));
      }
    }
  }
}