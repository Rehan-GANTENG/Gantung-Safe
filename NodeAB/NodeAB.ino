#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// =================================================
// GANTUNG SAFE - NODE A / B (OTOMATIS, TANPA BUTTON)
//
// Deteksi arah : dua sensor IR berurutan di jalur jalan
//                  Luar -> Dalam = MASUK
//                  Dalam -> Luar = KELUAR
// Alur kirim   : saldo berubah -> hitung mundur 3 detik
//                (operator menekan PTT HT) -> buzzer mengirim biner
// Alur terima  : KY-037 mendeteksi amplitudo > ambang -> LCD berganti
//                "MENERIMA BINER x/14" -> checksum OK -> jumlah orang
//                diperbarui di tampilan utama
// =================================================

// =================================================
// 1. KONFIGURASI NODE
// =================================================

// NODE A
#define NODE_ID "A"
#define NODE_CODE 0
#define LCD_COLS 16
#define LCD_ROWS 4

// UNTUK NODE B, GANTI KEEMPAT BARIS DI ATAS MENJADI:
// #define NODE_ID "B"
// #define NODE_CODE 1
// #define LCD_COLS 12
// #define LCD_ROWS 2

#define OTHER_CODE (NODE_CODE == 0 ? 1 : 0)

// 1 = cetak amplitudo KY-037 ke Serial Monitor (untuk kalibrasi ambang)
#define DEBUG_AMP 0

LiquidCrystal_I2C lcd(0x27, LCD_COLS, LCD_ROWS);

// =================================================
// 2. PIN
// =================================================

// Dua sensor IR dipasang berurutan, jarak sekitar 10-20 cm:
//   LUAR ---> [IR_LUAR] ... [IR_DALAM] ---> JEMBATAN
// Kalau arah terbalik saat tes, tukar angka pin D2 dan D3.
#define IR_LUAR     2
#define IR_DALAM    3
#define BUZZER      4
#define LED_HIJAU   5
#define LED_KUNING  6
#define LED_MERAH   7
#define KY037       A0

// =================================================
// 3. PARAMETER
// =================================================

const unsigned long COUNTDOWN_MS = 3000;       // waktu menekan PTT HT

// Deteksi amplitudo KY-037 (selisih nilai ADC tertinggi - terendah per 5 ms)
const unsigned int AMP_ON_THRESHOLD  = 5;      // bunyi dianggap ada jika > ini
const unsigned int AMP_OFF_THRESHOLD = 3;      // bunyi dianggap hilang jika < ini
const unsigned int WINDOW_MS = 5;
const byte ON_CONFIRM  = 3;                    // 3 jendela berturut-turut = 15 ms
const byte OFF_CONFIRM = 2;

// Penerimaan
const unsigned int RX_PREAMBLE_MAX_MS = 220;   // bunyi <= ini dianggap pendek (pembuka)
const unsigned int RX_SYNC_GAP_MIN_MS = 350;   // jeda sinkron setelah pembuka
const unsigned int RX_DATA_GAP_MAX_MS = 400;   // jeda maksimal antar bit
const unsigned int RX_BIT_SPLIT_MS    = 200;   // < ini = bit 0, >= ini = bit 1
const unsigned int RX_END_MIN_MS      = 550;   // bunyi >= ini = penutup
const unsigned int RX_MAX_ON_MS       = 1500;  // bunyi terus-menerus = derau
const unsigned int RX_GAP_TIMEOUT_MS  = 800;   // diam terlalu lama = batal
const unsigned int RX_IGNORE_AFTER_TX_MS = 800;

// Pengiriman (bunyi buzzer)
const unsigned int BEEP_FREQ = 2000;

const unsigned int PREAMBLE_ON  = 100;
const unsigned int PREAMBLE_GAP = 100;
const unsigned int SYNC_GAP     = 500;

const unsigned int BIT0_ON = 100;
const unsigned int BIT1_ON = 300;
const unsigned int BIT_GAP = 150;

const unsigned int END_ON  = 800;

// 14 bit: 2 bit ID | 8 bit saldo | 4 bit checksum
const byte FRAME_BITS = 14;
const byte MAX_SEG = 3 + FRAME_BITS + 1;       // 18

// =================================================
// 4. VARIABEL
// =================================================

// ---- sensor IR ----
const unsigned long DEBOUNCE_MS    = 30;
const unsigned long SEQ_TIMEOUT_MS = 1500;     // maks. jeda antara sensor 1 dan 2
const unsigned long CLEAR_MS       = 300;      // kedua sensor harus bebas selama ini

struct SensorIR {
  bool rawState;
  bool stableState;
  unsigned long lastChange;
};

SensorIR sensorLuar;
SensorIR sensorDalam;

enum SeqState { SEQ_IDLE, SEQ_WAIT_2, SEQ_CLEARING };
SeqState seqState = SEQ_IDLE;
byte seqFirst = 0;                 // 1 = luar duluan, 2 = dalam duluan
unsigned long seqT = 0;
unsigned long clearSince = 0;

int16_t saldoLokal = 0;            // boleh negatif
uint8_t remoteByte = 0;            // saldo node lain (modulo 256)

// Penghitung untuk tampilan (selalu >= 0)
uint16_t hitungMasuk = 0;
uint16_t hitungKeluar = 0;

// ---- status ----
enum StatusJembatan { AMAN, WASPADA, BAHAYA };
StatusJembatan statusSaatIni = AMAN;

// ---- jadwal kirim ----
bool sendPending = false;          // ada nilai baru yang belum dikirim
bool countdownActive = false;
unsigned long countdownStart = 0;

// ---- pengirim ----
struct Segment {
  unsigned int onMs;
  unsigned int gapMs;
};

Segment seq[MAX_SEG];
byte segCount = 0;
byte segIndex = 0;
byte txPhase = 0;                  // 0=mulai bunyi, 1=bunyi, 2=jeda
unsigned long segStart = 0;
bool transmitting = false;
int16_t snapshotKirim = 0;

// ---- penerima ----
enum RxState { RX_IDLE, RX_PRE, RX_DATA };
RxState rxState = RX_IDLE;

bool soundOn = false;
byte onCount = 0;
byte offCount = 0;
unsigned long candStart = 0;
unsigned long lastOnStart = 0;
unsigned long lastOnEnd = 0;

unsigned long winStart = 0;
int winMin = 1023;
int winMax = 0;

byte preCount = 0;
byte bitCount = 0;
uint16_t rxFrame = 0;
char rxBits[FRAME_BITS + 1];

unsigned long ignoreRxUntil = 0;

// ---- layar ----
enum Screen { SCR_MAIN, SCR_COUNTDOWN, SCR_TX, SCR_RX, SCR_FAIL };
Screen screen = SCR_MAIN;

const char *failReason = "";
unsigned long failUntil = 0;
unsigned long lastRender = 0;

char lcdBuf[LCD_ROWS][LCD_COLS + 1];
char lcdShown[LCD_ROWS][LCD_COLS + 1];

// =================================================
// 5. FUNGSI DASAR
// =================================================

void buzzerOFF() {
  noTone(BUZZER);
  digitalWrite(BUZZER, LOW);
}

// Total = saldo lokal + saldo remote (modulo 256, lalu dibaca bertanda).
// Tetap benar walaupun saldo masing-masing node melewati 127,
// selama total orang di jembatan berada di antara -128 dan 127.
int16_t totalBertanda() {
  return (int8_t)((saldoLokal + remoteByte) & 0xFF);
}

int jumlahOrang() {
  int16_t t = totalBertanda();
  return t < 0 ? 0 : t;
}

const char* namaStatus() {
  if (statusSaatIni == AMAN) return "AMAN";
  if (statusSaatIni == WASPADA) return "WASPADA";
  return "BAHAYA";
}

void updateLED() {
  int j = jumlahOrang();

  if (j > 10) statusSaatIni = BAHAYA;
  else if (j >= 6) statusSaatIni = WASPADA;
  else statusSaatIni = AMAN;

  digitalWrite(LED_HIJAU,  statusSaatIni == AMAN    ? HIGH : LOW);
  digitalWrite(LED_KUNING, statusSaatIni == WASPADA ? HIGH : LOW);
  digitalWrite(LED_MERAH,  statusSaatIni == BAHAYA  ? HIGH : LOW);
}

// =================================================
// 6. LCD (BUFFER, DITULIS SATU BARIS PER LANGKAH)
// =================================================
//
// LCD ditulis hanya saat tidak ada bunyi terdeteksi, dan satu baris
// per langkah, supaya pembacaan KY-037 tidak terganggu.

void setLine(byte row, const char *text) {
  if (row >= LCD_ROWS) return;

  byte i = 0;
  while (i < LCD_COLS && text[i] != '\0') {
    lcdBuf[row][i] = text[i];
    i++;
  }
  while (i < LCD_COLS) {
    lcdBuf[row][i] = ' ';
    i++;
  }
  lcdBuf[row][LCD_COLS] = '\0';
}

void flushLCDStep() {
  for (byte r = 0; r < LCD_ROWS; r++) {
    if (memcmp(lcdBuf[r], lcdShown[r], LCD_COLS) != 0) {
      lcd.setCursor(0, r);
      lcd.print(lcdBuf[r]);
      memcpy(lcdShown[r], lcdBuf[r], LCD_COLS + 1);
      return;
    }
  }
}

void renderScreen(unsigned long now) {
  char b[24];

  updateLED();

  for (byte r = 0; r < LCD_ROWS; r++) setLine(r, "");

  switch (screen) {

    case SCR_MAIN:
      if (LCD_ROWS == 4) {
        snprintf(b, sizeof(b), "GANTUNG SAFE %s", NODE_ID);
        setLine(0, b);
        snprintf(b, sizeof(b), "ORANG: %02d", jumlahOrang());
        setLine(1, b);
        snprintf(b, sizeof(b), "STATUS: %s", namaStatus());
        setLine(2, b);
        snprintf(b, sizeof(b), "MSK:%02u KLR:%02u",
                 (unsigned int)hitungMasuk, (unsigned int)hitungKeluar);
        setLine(3, b);
      } else {
        snprintf(b, sizeof(b), "ORANG: %02d", jumlahOrang());
        setLine(0, b);
        snprintf(b, sizeof(b), "ST:%s", namaStatus());
        setLine(1, b);
      }
      break;

    case SCR_COUNTDOWN: {
      unsigned long el = now - countdownStart;
      int sisa = (el >= COUNTDOWN_MS)
                   ? 0
                   : (int)((COUNTDOWN_MS - el + 999) / 1000);

      if (LCD_ROWS == 4) {
        snprintf(b, sizeof(b), "SIAP KIRIM %s", NODE_ID);
        setLine(0, b);
        setLine(1, "TEKAN PTT HT!");
        snprintf(b, sizeof(b), "KIRIM DLM: %d", sisa);
        setLine(2, b);
        snprintf(b, sizeof(b), "ORANG: %02d", jumlahOrang());
        setLine(3, b);
      } else {
        setLine(0, "TEKAN PTT HT");
        snprintf(b, sizeof(b), "KIRIM DLM: %d", sisa);
        setLine(1, b);
      }
      break;
    }

    case SCR_TX:
      if (LCD_ROWS == 4) {
        snprintf(b, sizeof(b), "MENGIRIM %s", NODE_ID);
        setLine(0, b);
        snprintf(b, sizeof(b), "ORANG: %02d", jumlahOrang());
        setLine(1, b);
        snprintf(b, sizeof(b), "BUNYI: %02d/%02d", segIndex + 1, segCount);
        setLine(2, b);
        setLine(3, "TAHAN PTT HT");
      } else {
        snprintf(b, sizeof(b), "ORANG: %02d", jumlahOrang());
        setLine(0, b);
        snprintf(b, sizeof(b), "BUNYI %02d/%02d", segIndex + 1, segCount);
        setLine(1, b);
      }
      break;

    case SCR_RX:
      if (LCD_ROWS == 4) {
        setLine(0, "MENERIMA BINER");
        snprintf(b, sizeof(b), "BIT: %02d/%d", bitCount, FRAME_BITS);
        setLine(1, b);
        setLine(2, rxBits);
        setLine(3, "JANGAN KIRIM");
      } else {
        setLine(0, "MENERIMA");
        snprintf(b, sizeof(b), "BIT %02d/%d", bitCount, FRAME_BITS);
        setLine(1, b);
      }
      break;

    case SCR_FAIL:
      setLine(0, "DATA GAGAL");
      setLine(1, failReason);
      break;
  }
}

// =================================================
// 7. PAKET
// =================================================

uint8_t hitungCS(uint16_t payload) {
  return (((payload >> 8) & 0x03) ^
          ((payload >> 4) & 0x0F) ^
          (payload & 0x0F)) & 0x0F;
}

uint16_t buatFrame(uint8_t id, uint8_t data) {
  uint16_t payload = ((uint16_t)(id & 0x03) << 8) | data;   // 10 bit
  return (payload << 4) | hitungCS(payload);                // 14 bit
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
  seq[segCount].gapMs = 0;
  segCount++;
}

void cetakFrame(uint16_t frame) {
  Serial.print(F("FRAME BIT (ID|SALDO|CS): "));
  for (int8_t b = FRAME_BITS - 1; b >= 0; b--) {
    Serial.print((frame >> b) & 1);
    if (b == 12 || b == 4) Serial.print(' ');
  }
  Serial.println();
}

// =================================================
// 8. PENGIRIMAN (NON-BLOCKING)
// =================================================

void resetDetektor() {
  soundOn = false;
  onCount = 0;
  offCount = 0;
  rxState = RX_IDLE;
  winStart = millis();
  winMin = 1023;
  winMax = 0;
}

void mulaiKirim() {
  sendPending = false;
  snapshotKirim = saldoLokal;

  uint16_t frame = buatFrame(NODE_CODE, (uint8_t)(snapshotKirim & 0xFF));
  bangunUrutan(frame);

  segIndex = 0;
  txPhase = 0;
  transmitting = true;
  screen = SCR_TX;

  resetDetektor();

  Serial.println();
  Serial.println(F("===== TRANSMIT START ====="));
  Serial.print(F("NODE "));
  Serial.print(NODE_ID);
  Serial.print(F(" MASUK: "));
  Serial.print(hitungMasuk);
  Serial.print(F(" KELUAR: "));
  Serial.println(hitungKeluar);
  cetakFrame(frame);
}

void updateKirim() {
  if (!transmitting) return;

  unsigned long sekarang = millis();

  if (txPhase == 0) {
    tone(BUZZER, BEEP_FREQ);
    segStart = sekarang;
    txPhase = 1;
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
        screen = SCR_MAIN;
        ignoreRxUntil = sekarang + RX_IGNORE_AFTER_TX_MS;
        resetDetektor();

        Serial.println(F("===== TRANSMIT DONE: LEPAS PTT ====="));
      } else {
        txPhase = 0;
      }
    }
  }
}

// =================================================
// 9. JADWAL KIRIM (HITUNG MUNDUR 3 DETIK)
// =================================================

void updateScheduler(unsigned long now) {
  if (transmitting) return;

  // Kanal sedang dipakai node lain: tunggu sampai selesai
  if (rxState != RX_IDLE || soundOn) return;

  if (!countdownActive) {
    if (sendPending) {
      countdownActive = true;
      countdownStart = now;
      screen = SCR_COUNTDOWN;

      Serial.println();
      Serial.println(F("COUNTDOWN 3 DETIK: TEKAN PTT HT"));
    }
    return;
  }

  if (now - countdownStart >= COUNTDOWN_MS) {
    countdownActive = false;
    mulaiKirim();
  }
}

// =================================================
// 10. PENERIMAAN
// =================================================

void rxBegin() {
  rxState = RX_PRE;
  preCount = 0;
  bitCount = 0;
  rxFrame = 0;
  rxBits[0] = '\0';
  screen = SCR_RX;

  if (countdownActive) {
    countdownActive = false;
    Serial.println();
    Serial.println(F("COUNTDOWN DIBATALKAN: KANAL SIBUK"));
  }

  Serial.print(F("RX: "));
}

void rxFail(bool tampilkan, const char *alasan) {
  rxState = RX_IDLE;

  if (tampilkan) {
    Serial.print(F(" <- GAGAL: "));
    Serial.println(alasan);
    failReason = alasan;
    failUntil = millis() + 1500;
    screen = SCR_FAIL;
  } else {
    Serial.println(F(" (diabaikan)"));
    screen = SCR_MAIN;
  }
}

void rxFinish() {
  rxState = RX_IDLE;

  uint16_t payload = rxFrame >> 4;
  uint8_t cs = rxFrame & 0x0F;
  uint8_t id = (payload >> 8) & 0x03;
  uint8_t data = payload & 0xFF;

  Serial.println();
  Serial.print(F("ID: "));
  Serial.print(id);
  Serial.print(F("  DATA: "));
  Serial.print(data);
  Serial.print(F("  CS: "));
  Serial.print(cs);
  Serial.print(F(" / hitung "));
  Serial.println(hitungCS(payload));

  if (cs != hitungCS(payload)) {
    Serial.println(F("CHECKSUM SALAH, PAKET DIBUANG"));
    failReason = "CS SALAH";
    failUntil = millis() + 1500;
    screen = SCR_FAIL;
    return;
  }

  if (id == OTHER_CODE) {
    remoteByte = data;                 // timpa nilai lama, bukan menjumlahkan

    Serial.print(F("SALDO REMOTE DIGANTI. TOTAL ORANG: "));
    Serial.println(jumlahOrang());
  }
  else if (id == NODE_CODE) {
    Serial.println(F("PAKET DARI DIRI SENDIRI, DIABAIKAN"));
  }
  else {
    Serial.println(F("PAKET NODE C (BELUM DIPROSES)"));
  }

  screen = SCR_MAIN;
}

void onSoundStart(unsigned long t) {
  lastOnStart = t;

  if (rxState == RX_IDLE) {
    rxBegin();
    return;
  }

  unsigned long gap = t - lastOnEnd;

  if (rxState == RX_PRE) {
    if (gap >= RX_SYNC_GAP_MIN_MS) {
      if (preCount >= 2) {
        rxState = RX_DATA;             // bunyi ini adalah bit pertama
      } else {
        preCount = 0;                  // bunyi ini dianggap awal paket baru
      }
    }
  }
  else if (rxState == RX_DATA) {
    if (gap > RX_DATA_GAP_MAX_MS) {
      rxFail(true, "POLA SALAH");
    }
  }
}

void onSoundEnd(unsigned long t) {
  lastOnEnd = t;
  unsigned long dur = t - lastOnStart;

  if (rxState == RX_PRE) {
    if (dur > RX_PREAMBLE_MAX_MS) {
      rxFail(false, "");
      return;
    }

    preCount++;

    if (preCount > 3) {
      rxFail(false, "");
    }
  }

  else if (rxState == RX_DATA) {

    // Bunyi penutup
    if (dur >= RX_END_MIN_MS) {
      if (bitCount == FRAME_BITS) rxFinish();
      else rxFail(true, "BIT KURANG");
      return;
    }

    if (bitCount >= FRAME_BITS) {
      rxFail(true, "BIT LEBIH");
      return;
    }

    bool bit = dur >= RX_BIT_SPLIT_MS;

    rxFrame = (rxFrame << 1) | (bit ? 1 : 0);
    rxBits[bitCount] = bit ? '1' : '0';
    bitCount++;
    rxBits[bitCount] = '\0';

    Serial.print(bit ? '1' : '0');
  }
}

void prosesJendela(unsigned int amp, unsigned long tStart) {

  if (!soundOn) {
    if (amp > AMP_ON_THRESHOLD) {
      if (onCount == 0) candStart = tStart;
      onCount++;

      if (onCount >= ON_CONFIRM) {
        soundOn = true;
        onCount = 0;
        offCount = 0;
        onSoundStart(candStart);
      }
    } else {
      onCount = 0;
    }
  }

  else {
    if (amp < AMP_OFF_THRESHOLD) {
      if (offCount == 0) candStart = tStart;
      offCount++;

      if (offCount >= OFF_CONFIRM) {
        soundOn = false;
        offCount = 0;
        onCount = 0;
        onSoundEnd(candStart);
      }
    } else {
      offCount = 0;
    }
  }
}

void rxTimeoutCheck(unsigned long now) {
  if (rxState == RX_IDLE) return;

  if (soundOn) {
    if (now - lastOnStart > RX_MAX_ON_MS) {
      rxFail(rxState == RX_DATA, "POLA SALAH");
    }
  } else {
    if (now - lastOnEnd > RX_GAP_TIMEOUT_MS) {
      rxFail(rxState == RX_DATA, "TIMEOUT");
    }
  }
}

void updateRx() {
  unsigned long now = millis();

  // Saat mengirim (dan sesaat sesudahnya) mic diabaikan
  if (transmitting || now < ignoreRxUntil) {
    resetDetektor();
    return;
  }

  int v = analogRead(KY037);
  if (v < winMin) winMin = v;
  if (v > winMax) winMax = v;

  if (now - winStart >= WINDOW_MS) {
    unsigned int amp = (unsigned int)(winMax - winMin);

#if DEBUG_AMP
    static unsigned int ampMaks = 0;
    static unsigned long ampPrint = 0;
    if (amp > ampMaks) ampMaks = amp;
    if (now - ampPrint >= 250) {
      Serial.print(F("AMP maks: "));
      Serial.println(ampMaks);
      ampMaks = 0;
      ampPrint = now;
    }
#endif

    prosesJendela(amp, winStart);

    winStart = now;
    winMin = 1023;
    winMax = 0;
  }

  rxTimeoutCheck(now);
}

// =================================================
// 11. SENSOR IR (DETEKSI ARAH DARI URUTAN)
// =================================================

void initSensor(SensorIR &sensor, byte pin) {
  bool kondisi = digitalRead(pin) == LOW;
  sensor.rawState = kondisi;
  sensor.stableState = kondisi;
  sensor.lastChange = millis();
}

// true = sensor baru saja berubah menjadi terhalang (setelah debounce)
bool bacaSensor(byte pin, SensorIR &sensor) {
  unsigned long sekarang = millis();
  bool reading = digitalRead(pin) == LOW;

  if (reading != sensor.rawState) {
    sensor.rawState = reading;
    sensor.lastChange = sekarang;
  }

  if (sekarang - sensor.lastChange >= DEBOUNCE_MS &&
      sensor.stableState != sensor.rawState) {
    sensor.stableState = sensor.rawState;
    if (sensor.stableState == true) return true;
  }

  return false;
}

void setelahEvent() {
  sendPending = true;                  // nilai baru, antre untuk dikirim

  Serial.print(F("NODE "));
  Serial.print(NODE_ID);
  Serial.print(F("  MASUK: "));
  Serial.print(hitungMasuk);
  Serial.print(F("  KELUAR: "));
  Serial.print(hitungKeluar);
  Serial.print(F("   TOTAL ORANG: "));
  Serial.println(jumlahOrang());
}

void catatMasuk() {
  if (saldoLokal < 32767) saldoLokal++;
  hitungMasuk++;
  Serial.println(F("ORANG MASUK (luar -> dalam)"));
  setelahEvent();
}

void catatKeluar() {
  if (saldoLokal > -32768) saldoLokal--;
  hitungKeluar++;
  Serial.println(F("ORANG KELUAR (dalam -> luar)"));
  setelahEvent();
}

void updateSensor() {
  unsigned long now = millis();

  bool eLuar  = bacaSensor(IR_LUAR,  sensorLuar);     // true = baru terputus
  bool eDalam = bacaSensor(IR_DALAM, sensorDalam);

  bool luarBlok  = sensorLuar.stableState;            // true = sedang terhalang
  bool dalamBlok = sensorDalam.stableState;

  switch (seqState) {

    case SEQ_IDLE:
      if (eLuar && eDalam) {
        Serial.println(F("KONFLIK SENSOR, DIABAIKAN"));
        seqState = SEQ_CLEARING;
        clearSince = now;
      }
      else if (eLuar)  { seqFirst = 1; seqT = now; seqState = SEQ_WAIT_2; }
      else if (eDalam) { seqFirst = 2; seqT = now; seqState = SEQ_WAIT_2; }
      break;

    case SEQ_WAIT_2:
      if (seqFirst == 1 && eDalam) {
        catatMasuk();
        seqState = SEQ_CLEARING;
        clearSince = now;
      }
      else if (seqFirst == 2 && eLuar) {
        catatKeluar();
        seqState = SEQ_CLEARING;
        clearSince = now;
      }
      else if (now - seqT > SEQ_TIMEOUT_MS) {
        Serial.println(F("URUTAN BATAL: SENSOR KEDUA TIDAK TERPICU"));
        seqState = SEQ_CLEARING;
        clearSince = now;
      }
      break;

    case SEQ_CLEARING:
      // Tunggu kedua sensor bebas cukup lama sebelum event berikutnya
      if (luarBlok || dalamBlok) clearSince = now;
      else if (now - clearSince >= CLEAR_MS) seqState = SEQ_IDLE;
      break;
  }
}

// =================================================
// 12. SETUP DAN LOOP
// =================================================

void setup() {
  Serial.begin(115200);

  pinMode(IR_LUAR, INPUT_PULLUP);
  pinMode(IR_DALAM, INPUT_PULLUP);

  pinMode(BUZZER, OUTPUT);
  pinMode(LED_HIJAU, OUTPUT);
  pinMode(LED_KUNING, OUTPUT);
  pinMode(LED_MERAH, OUTPUT);

  buzzerOFF();

  lcd.init();
  lcd.backlight();
  Wire.setClock(400000);               // tulis LCD lebih cepat

#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);     // cegah hang bila bus I2C tersangkut
#endif

  memset(lcdBuf, 0, sizeof(lcdBuf));
  memset(lcdShown, 0, sizeof(lcdShown));
  rxBits[0] = '\0';

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("GANTUNG SAFE "));
  lcd.print(NODE_ID);
  lcd.setCursor(0, 1);
  lcd.print(F("OTOMATIS"));
  delay(1500);
  lcd.clear();

  initSensor(sensorLuar, IR_LUAR);
  initSensor(sensorDalam, IR_DALAM);

  // Jika saat boot ada sensor yang terhalang, tunggu bebas dulu
  seqState = SEQ_CLEARING;
  clearSince = millis();

  resetDetektor();
  updateLED();
  renderScreen(millis());

  Serial.println();
  Serial.println(F("=============================="));
  Serial.print(F("GANTUNG SAFE NODE "));
  Serial.print(NODE_ID);
  Serial.println(F(" (OTOMATIS)"));
  Serial.println(F("=============================="));
}

void loop() {
  unsigned long now = millis();

  updateSensor();
  updateRx();
  updateScheduler(now);
  updateKirim();

  if (screen == SCR_FAIL && now >= failUntil) {
    screen = SCR_MAIN;
  }

  if (now - lastRender >= 40) {
    lastRender = now;
    renderScreen(now);
  }

  // LCD hanya ditulis saat tidak ada bunyi (atau saat mengirim)
  if (transmitting || !soundOn) {
    flushLCDStep();
  }
}