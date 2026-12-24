#include <Wire.h>
#include <math.h>

// =================================================
// GANTUNG SAFE - NODE C (TX ONLY)
// MPU6050 + buzzer + push button
// Tidak ada LCD, tidak ada KY-037 (tidak menerima)
// Layar = Serial Monitor (115200)
// =================================================

// =================================================
// 1. PIN
// =================================================

#define BUZZER      4
#define BUTTON_SEND 8
#define LED_INFO    LED_BUILTIN   // D13: nyala saat siap kirim / mengirim

// MPU6050: SDA = A4, SCL = A5, AD0 ke GND (alamat 0x68)
#define MPU_ADDR 0x68

// =================================================
// 2. PARAMETER YANG BOLEH DISESUAIKAN
// =================================================

// Satu tingkat getaran (0..7) = berapa mg.
// Ambil angka ini dari pengukuran nyata di jembatan,
// lihat nilai VIB dan PEAK di Serial Monitor.
const float VIB_STEP_MG = 50.0;

// Jeda antara tombol kedua ditekan dan bunyi pertama.
// Memberi waktu PTT HT membuka pemancar.
const unsigned int PTT_LEAD_MS = 500;

// Jeda setelah bunyi penutup sebelum operator boleh lepas PTT.
const unsigned int PTT_TAIL_MS = 500;

// =================================================
// 3. PROTOKOL BUZZER (SAMA DENGAN NODE A/B)
// =================================================
//
//   Bit 0 = bunyi 100 ms, bit 1 = bunyi 300 ms
//   Pembuka : 3 bunyi pendek + jeda sinkron 500 ms
//   Penutup : 1 bunyi 800 ms
//
// 14 BIT DATA (MSB dulu):
//   2 bit  ID node      (C = 2)
//   5 bit  kemiringan   (satuan 2 derajat, 0..62)
//   3 bit  getaran      (tingkat 0..7)
//   4 bit  checksum     (XOR 2 bit ID, nibble atas, nibble bawah)

#define NODE_ID_TEXT "C"
#define NODE_CODE 2

const unsigned int BEEP_FREQ = 2000;

const unsigned int PREAMBLE_ON  = 100;
const unsigned int PREAMBLE_GAP = 100;
const unsigned int SYNC_GAP     = 500;

const unsigned int BIT0_ON = 100;
const unsigned int BIT1_ON = 300;
const unsigned int BIT_GAP = 150;

const unsigned int END_ON  = 800;

const byte FRAME_BITS = 14;
const byte MAX_SEG = 3 + FRAME_BITS + 1;   // 18

struct Segment {
  unsigned int onMs;
  unsigned int gapMs;
};

Segment seq[MAX_SEG];
byte segCount = 0;
byte segIndex = 0;
byte txPhase = 0;       // 0=mulai bunyi, 1=bunyi, 2=jeda, 3=tunggu lead PTT
unsigned long segStart = 0;
bool transmitting = false;

// =================================================
// 4. DATA MPU6050
// =================================================

bool mpuOK = false;

const unsigned long SAMPLE_MS = 5;      // 200 Hz
unsigned long lastSample = 0;
unsigned long lastReport = 0;

// Vektor gravitasi referensi (posisi awal = jembatan dianggap lurus)
float g0x = 0, g0y = 0, g0z = 1;

float magEMA = 1.0;       // rata-rata lambat besar percepatan (g)
float vibEMA = 0.0;       // getaran terhaluskan (mg)
float vibPeak = 0.0;      // getaran puncak sejak pengiriman terakhir (mg)
float tiltEMA = 0.0;      // kemiringan terhaluskan (derajat)
bool firstSample = true;

// =================================================
// 5. BUTTON
// =================================================

const unsigned long BUTTON_DEBOUNCE_MS = 40;
const unsigned long PREPARE_TIMEOUT_MS = 20000;

bool buttonRaw;
bool buttonStable;
unsigned long buttonLastChange = 0;
unsigned long prepareStart = 0;

enum ButtonState {
  STANDBY,
  WAIT_SECOND_PRESS,
  TRANSMITTING
};

ButtonState buttonState = STANDBY;

float snapTilt = 0;
float snapVib = 0;
uint16_t frameKirim = 0;

// =================================================
// 6. BUZZER
// =================================================

void buzzerOFF() {
  noTone(BUZZER);
  digitalWrite(BUZZER, LOW);
}

// =================================================
// 7. MPU6050
// =================================================

bool tulisMPU(byte reg, byte nilai) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(nilai);
  return Wire.endTransmission() == 0;
}

bool bacaMPU(float &fx, float &fy, float &fz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                       // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  byte xh = Wire.read(); byte xl = Wire.read();
  byte yh = Wire.read(); byte yl = Wire.read();
  byte zh = Wire.read(); byte zl = Wire.read();

  int16_t ax = (int16_t)((xh << 8) | xl);
  int16_t ay = (int16_t)((yh << 8) | yl);
  int16_t az = (int16_t)((zh << 8) | zl);

  // Rentang +-2 g: 16384 LSB per g
  fx = ax / 16384.0;
  fy = ay / 16384.0;
  fz = az / 16384.0;

  return true;
}

bool initMPU() {
  Wire.begin();
  Wire.setClock(400000);

  // Bangunkan sensor
  if (!tulisMPU(0x6B, 0x00)) return false;

  // Cek WHO_AM_I
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;

  byte id = Wire.read();
  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(id, HEX);

  // Modul asli 0x68; sebagian klon memberi 0x70 atau 0x72
  return (id == 0x68 || id == 0x70 || id == 0x72);
}

// Rata-rata 100 sampel (sekitar 0,5 detik) sebagai posisi awal
void kalibrasiAwal() {
  Serial.println("KALIBRASI: JAGA SENSOR TETAP DIAM");

  float sx = 0, sy = 0, sz = 0;
  byte n = 0;

  for (byte i = 0; i < 100; i++) {
    float fx, fy, fz;
    if (bacaMPU(fx, fy, fz)) {
      sx += fx; sy += fy; sz += fz;
      n++;
    }
    delay(5);
  }

  if (n > 0) {
    g0x = sx / n;
    g0y = sy / n;
    g0z = sz / n;
  }

  Serial.print("REFERENSI g0 = ");
  Serial.print(g0x, 3); Serial.print(", ");
  Serial.print(g0y, 3); Serial.print(", ");
  Serial.println(g0z, 3);
}

void updateMPU() {
  unsigned long sekarang = millis();
  if (sekarang - lastSample < SAMPLE_MS) return;
  lastSample = sekarang;

  float fx, fy, fz;
  if (!bacaMPU(fx, fy, fz)) return;

  float mag = sqrt(fx * fx + fy * fy + fz * fz);
  float mag0 = sqrt(g0x * g0x + g0y * g0y + g0z * g0z);

  // Sudut antara gravitasi sekarang dan gravitasi referensi
  float cosv = (fx * g0x + fy * g0y + fz * g0z) / (mag * mag0);
  if (cosv > 1.0) cosv = 1.0;
  if (cosv < -1.0) cosv = -1.0;
  float sudut = acos(cosv) * 57.2958;

  if (firstSample) {
    magEMA = mag;
    tiltEMA = sudut;
    vibEMA = 0;
    firstSample = false;
  }

  // Kemiringan: rata-rata halus
  tiltEMA += (sudut - tiltEMA) * 0.05;

  // Getaran: simpangan besar percepatan dari rata-rata lambatnya
  magEMA += (mag - magEMA) * 0.02;
  float dev = fabs(mag - magEMA) * 1000.0;     // mg
  vibEMA += (dev - vibEMA) * 0.1;

  if (vibEMA > vibPeak) vibPeak = vibEMA;
}

void laporSerial() {
  unsigned long sekarang = millis();
  if (sekarang - lastReport < 1000) return;
  lastReport = sekarang;

  Serial.print("TILT: ");
  Serial.print(tiltEMA, 1);
  Serial.print(" deg   VIB: ");
  Serial.print(vibEMA, 0);
  Serial.print(" mg   PEAK: ");
  Serial.print(vibPeak, 0);
  Serial.println(" mg");
}

// =================================================
// 8. MEMBANGUN PAKET
// =================================================

uint16_t buatFrame(float tiltDeg, float vibMg) {
  int tiltCode = (int)(tiltDeg / 2.0 + 0.5);
  if (tiltCode < 0) tiltCode = 0;
  if (tiltCode > 31) tiltCode = 31;

  int vibCode = (int)(vibMg / VIB_STEP_MG);
  if (vibCode < 0) vibCode = 0;
  if (vibCode > 7) vibCode = 7;

  uint16_t payload = ((uint16_t)(NODE_CODE & 0x03) << 8) |
                     ((uint16_t)tiltCode << 3) |
                     (uint16_t)vibCode;                  // 10 bit

  uint8_t cs = ((payload >> 8) & 0x03) ^
               ((payload >> 4) & 0x0F) ^
               (payload & 0x0F);
  cs &= 0x0F;

  return (payload << 4) | cs;                            // 14 bit
}

void bangunUrutan(uint16_t frame) {
  segCount = 0;

  for (byte i = 0; i < 3; i++) {
    seq[segCount].onMs = PREAMBLE_ON;
    seq[segCount].gapMs = (i == 2) ? SYNC_GAP : PREAMBLE_GAP;
    segCount++;
  }

  for (int8_t b = FRAME_BITS - 1; b >= 0; b--) {
    bool bit = (frame >> b) & 1;
    seq[segCount].onMs = bit ? BIT1_ON : BIT0_ON;
    seq[segCount].gapMs = BIT_GAP;
    segCount++;
  }

  seq[segCount].onMs = END_ON;
  seq[segCount].gapMs = PTT_TAIL_MS;
  segCount++;
}

void cetakFrame(uint16_t frame) {
  Serial.print("FRAME BIT (ID|TILT|VIB|CS): ");
  for (int8_t b = FRAME_BITS - 1; b >= 0; b--) {
    Serial.print((frame >> b) & 1);
    if (b == 12 || b == 7 || b == 4) Serial.print(' ');
  }
  Serial.println();
}

// =================================================
// 9. PENGIRIMAN NON-BLOCKING
// =================================================

void mulaiKirim() {
  // Snapshot: kemiringan halus + getaran puncak sejak kirim terakhir
  snapTilt = tiltEMA;
  snapVib = vibPeak;
  vibPeak = vibEMA;   // mulai jendela puncak baru

  frameKirim = buatFrame(snapTilt, snapVib);
  bangunUrutan(frameKirim);

  segIndex = 0;
  txPhase = 3;                 // tunggu lead PTT dulu
  segStart = millis();
  transmitting = true;
  buttonState = TRANSMITTING;

  Serial.println();
  Serial.println("===== TRANSMIT START (NODE C) =====");
  Serial.print("TILT: ");
  Serial.print(snapTilt, 1);
  Serial.println(" deg");
  Serial.print("VIB PEAK: ");
  Serial.print(snapVib, 0);
  Serial.println(" mg");
  cetakFrame(frameKirim);
  Serial.println("MENUNGGU PTT LEAD...");
}

void updateKirim() {
  if (!transmitting) return;

  unsigned long sekarang = millis();

  // Tunggu PTT HT membuka pemancar
  if (txPhase == 3) {
    if (sekarang - segStart >= PTT_LEAD_MS) txPhase = 0;
    return;
  }

  if (txPhase == 0) {
    tone(BUZZER, BEEP_FREQ);
    segStart = sekarang;
    txPhase = 1;

    Serial.print("BEEP ");
    Serial.print(segIndex + 1);
    Serial.print("/");
    Serial.print(segCount);
    Serial.print(": ");
    Serial.print(seq[segIndex].onMs);
    Serial.println(" ms");
    return;
  }

  if (txPhase == 1) {
    if (sekarang - segStart >= seq[segIndex].onMs) {
      buzzerOFF();
      segStart = sekarang;
      txPhase = 2;
    }
    return;
  }

  if (txPhase == 2) {
    if (sekarang - segStart >= seq[segIndex].gapMs) {
      segIndex++;

      if (segIndex >= segCount) {
        transmitting = false;
        buzzerOFF();
        digitalWrite(LED_INFO, LOW);
        buttonState = STANDBY;

        Serial.println("===== TRANSMIT DONE: LEPAS PTT =====");
      } else {
        txPhase = 0;
      }
    }
  }
}

// =================================================
// 10. BUTTON
// =================================================

bool buttonDitekan() {
  unsigned long sekarang = millis();
  bool reading = digitalRead(BUTTON_SEND) == LOW;

  if (reading != buttonRaw) {
    buttonRaw = reading;
    buttonLastChange = sekarang;
  }

  if (sekarang - buttonLastChange >= BUTTON_DEBOUNCE_MS &&
      buttonStable != buttonRaw) {
    buttonStable = buttonRaw;
    if (buttonStable == true) return true;
  }

  return false;
}

void prosesButton() {
  if (!buttonDitekan()) return;

  if (buttonState == TRANSMITTING) return;

  if (!mpuOK) {
    Serial.println("MPU6050 TIDAK TERBACA, KIRIM DIBATALKAN");
    tone(BUZZER, 400, 400);
    return;
  }

  // TEKAN PERTAMA: bersiap, tahan PTT
  if (buttonState == STANDBY) {
    buttonState = WAIT_SECOND_PRESS;
    prepareStart = millis();

    digitalWrite(LED_INFO, HIGH);
    tone(BUZZER, 1000, 150);          // 1 bunyi pendek = siap

    Serial.println();
    Serial.println("===== SIAP KIRIM =====");
    Serial.println("TAHAN PTT HT, LALU TEKAN BUTTON LAGI");
  }

  // TEKAN KEDUA: kirim
  else if (buttonState == WAIT_SECOND_PRESS) {
    noTone(BUZZER);
    mulaiKirim();
  }
}

void updateButtonState() {
  if (buttonState == WAIT_SECOND_PRESS &&
      millis() - prepareStart >= PREPARE_TIMEOUT_MS) {
    buttonState = STANDBY;
    digitalWrite(LED_INFO, LOW);
    tone(BUZZER, 500, 300);           // bunyi rendah = batal (timeout)

    Serial.println("PERSIAPAN KIRIM TIMEOUT");
  }
}

// =================================================
// 11. SETUP DAN LOOP
// =================================================

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_SEND, INPUT_PULLUP);
  pinMode(BUZZER, OUTPUT);
  pinMode(LED_INFO, OUTPUT);

  buzzerOFF();
  digitalWrite(LED_INFO, LOW);

  Serial.println();
  Serial.println("==========================");
  Serial.println("GANTUNG SAFE NODE C (TX)");
  Serial.println("MPU6050 + BUZZER BINER");
  Serial.println("==========================");

  mpuOK = initMPU();

  if (mpuOK) {
    kalibrasiAwal();
    Serial.println("MPU6050 SIAP");
  } else {
    Serial.println("ERROR: MPU6050 TIDAK TERDETEKSI");
    Serial.println("CEK SDA=A4, SCL=A5, VCC, GND, AD0=GND");
  }

  buttonRaw = digitalRead(BUTTON_SEND) == LOW;
  buttonStable = buttonRaw;

  lastSample = millis();
  lastReport = millis();
}

void loop() {
  if (mpuOK) {
    updateMPU();
    laporSerial();
  } else {
    // Ulangi pesan error tiap 3 detik
    if (millis() - lastReport >= 3000) {
      lastReport = millis();
      Serial.println("MPU6050 BELUM TERDETEKSI");
    }
  }

  prosesButton();
  updateKirim();
  updateButtonState();
}
