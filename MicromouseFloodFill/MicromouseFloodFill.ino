/*
 * ============================================================================
 *  MICROMOUSE FLOOD FILL + SPEED RUN  —  MYSTERIOUS MAZE 2026 (HUTECH)
 *  Phần cứng: UKMARSBOT v1.3a + Wall Sensor ADV v1.2 + Arduino Nano (ATmega328P)
 * ============================================================================
 *  Chiến lược thi:
 *   Lượt 1 (SEARCH): Flood Fill dò từ ô (0,0) tới 4 ô giữa. Đi thẳng liên tục
 *            qua các ô (không dừng từng ô), chỉ dừng khi phải rẽ.
 *            Tới đích -> tự quay về Start, vừa đi vừa dò thêm đường mới.
 *            Bản đồ được lưu EEPROM liên tục -> rút điện vẫn còn.
 *   Lượt 2,3 (SPEED RUN): đọc bản đồ, tính đường ngắn nhất CHỈ qua các cạnh đã
 *            biết, ưu tiên ít khúc cua, chạy đoạn thẳng nhiều ô với tăng/giảm tốc.
 *
 *  CÔNG TẮC DIP (đọc lúc NHẢ nút bấm):
 *   0 = THI ĐẤU tự động: có bản đồ -> SPEED RUN nhanh; chưa có -> SEARCH
 *   1 = XÓA bản đồ + SEARCH mới (dùng ở lượt 1 trên mê cung MỚI)
 *   2 = SPEED RUN an toàn (chậm hơn, dùng khi bản nhanh bị va tường)
 *   3 = Xem cảm biến + encoder qua Serial 115200
 *   4 = Test đi thẳng 4 ô (chỉnh COUNTS_PER_MM / CELL_MM)
 *   5 = Test quay 4 lần phải + 4 lần trái (chỉnh COUNTS_PER_DEG)
 *   6 = In bản đồ đã lưu ra Serial
 *   7 = HIỆU CHUẨN cảm biến (đặt xe giữa ô có tường TRÁI + PHẢI + TRƯỚC)
 *  Đang chạy: bấm nút = DỪNG khẩn cấp.
 * ============================================================================
 */
#include <Arduino.h>
#include <EEPROM.h>

#if defined(ARDUINO_ARCH_ESP32)
  #define ISR_ATTR IRAM_ATTR
#else
  #define ISR_ATTR
#endif

/*************************** CHÂN (giữ như code cũ) ***************************/
#define LEFT_DIR   7
#define RIGHT_DIR  8
#define LEFT_PWM   9
#define RIGHT_PWM  10
#define ENC_LEFT   2
#define ENC_RIGHT  3
#define IR_LEFT    A2      // canh trai (LSS) - theo so do UKMARS
#define IR_F1      A3      // truoc-trai (LFS)
#define IR_F2      A0      // truoc-phai (RFS)
#define IR_RIGHT   A1      // canh phai (RSS)
#define EMIT_LF    11
#define EMIT_R     12
#define FUNC_PIN   A6     // nút bấm + DIP switch (mạch chia áp UKMARSBOT)
#define BAT_PIN    A7
#define LED_PIN    13

/*************************** MÊ CUNG ******************************************/
#define MAZE_SIZE  16
// Luật: ô 18cm "lọt lòng" + tường 1.2cm  => khoảng cách tâm-tâm = 192mm.
// Nếu tập trên mê cung chuẩn quốc tế (18cm tâm-tâm) thì đổi thành 180.
#define CELL_MM    180.0f   // BTC xac nhan: tam o cach nhau 180 mm
// Xe đặt ở TÂM ô start, mũi hướng lên (dọc theo tường trái ngoài cùng).
// Nếu đặt đuôi chạm tường sau thì nhập khoảng cách từ trục bánh tới tâm ô (mm).
#define START_OFFSET_MM 0.0f

/*************************** ENCODER (đã hiệu chỉnh ở code cũ) ****************/
// Các tham số này chỉnh được qua Serial (lệnh P) và lưu EEPROM -> không cần nạp lại
struct Tune { uint8_t magic; float cpmm, cpdeg, turnEarly; int16_t minPwm, trimL, trimR, encK; };
// encK (phần nghìn): đồng bộ dọc - giữ hướng sao cho xung_trái = xung_phải * encK/1000 (bù đường kính bánh)
#define EE_TUNE_MAGIC 0x7B
Tune tn = {EE_TUNE_MAGIC, 4.6096f, 3.0799f, 4.0f, 45, 100, 100, 1000};
#define COUNTS_PER_MM  (tn.cpmm)     // xung / mm
#define COUNTS_PER_DEG (tn.cpdeg)    // xung mỗi bánh / độ khi quay tại chỗ
#define TURN_EARLY_CNT (tn.turnEarly)// ngắt quay sớm (xung) bù quán tính
#define MIN_PWM        (tn.minPwm)   // PWM nhỏ nhất bánh còn quay được

/*************************** TỐC ĐỘ (PWM 0..255) *****************************/
#define SEARCH_PWM      220   // toc do do (dong co cham ~0.2 m/s nen chay gan toi da)
#define RUN_PWM_FAST    255   // speed run nhanh
#define RUN_PWM_SAFE    220   // speed run an toan
#define ACCEL_STEP      5     // tăng PWM mỗi 5ms  (0 -> 230 trong ~0.23s)
#define DECEL_K         400.0f // xe that chi ~0.1 m/s -> quang phanh ngan
#define TURN_PWM        120
#define TURN_PWM_SLOW   60
#define TURN_SLOW_DEG   25.0f // 25 độ cuối quay chậm để không lố
#define TURN_BAL_K      0.35f // can bang 2 banh khi quay (theo he so encoder that)
#define TURN_SETTLE_MS  40

/*************************** CẢM BIẾN *****************************************/
#define EMIT_SETTLE_US  150
#define SIDE_SENSE_MM   60.0f  // doc tuong CANH khi con 60mm toi tam o (tia cheo nhin truoc ~60mm -> chieu giua o)
#define SENSE_EARLY_MM  30.0f // doc tuong o moi truoc tam o 30mm (cam bien truoc tam ngan: ~10 o 120mm)
#define SIDE_WALL_RATIO 0.45f // ngưỡng có tường cạnh = 45% giá trị lúc ở giữa ô
#define FRONT_WALL_RATIO 0.06f// nguong tuong truoc ~8 (moc 136; tuong mo nhat o 120mm van doc >8, khong tuong doc 0)
#define FRONT_STOP_RATIO 1.6f // qua gan tuong truoc -> phanh khan (~218)
// Giá trị mặc định khi CHƯA hiệu chuẩn (lấy theo code cũ: TARGET 8, ON 9 / OFF 4)
#define DEF_CENTER_L    8
#define DEF_CENTER_R    8
#define DEF_FRONT_C     8
#define USE_FRONT_ALIGN 0
#define USE_WALL_STEER 0      // 0 = KHÔNG lái bám tường, chỉ giữ hướng bằng encoder
#define STEP_PAUSE_MS  80     // chờ xe hết rung trước khi đọc cảm biến
#define FRONT_STILL_TH 18
// Chỉnh vuông góc với tường trước: tỉ số F1/F2 khi xe vuông góc (đo 2026-12-19 trong ô kín).
// ln(F1/F2) - ln(RATIO0) ≈ -0.1 * góc lệch (độ, + = lệch trái)
#define FRONT_RATIO0   1.98f
#define SQUARE_MIN_F   15     // F1 (mắt mạnh) phải > mức này mới tin được tỉ số
#define SQUARE_MIN_F2  4      // F2 (mắt phải-trước, yếu hơn nhiều)
#define USE_SQUARE     1     // ngưỡng tường trước khi xe ĐỨNG YÊN ở tâm ô (có tường: 33..136, không: ~0)
#define FRONT_ALIGN_MAX_MM 15.0f  // căn tường trước: tiến/lùi tối đa 15mm     // dùng tường trước để căn lại vị trí khi dừng

/*************************** BÁM TƯỜNG ****************************************/
#define KP_WALL     30.0f   // PWM / (sai lệch chuẩn hóa)
#define KP_HEADING  0.18f   // PWM / xung lech giua 2 banh (da chia theo he so encoder that)
#define STEER_MAX   35
#define STEER_STEP  4
#define HEAD_MAX_DEG 0.0f  // lệch hướng tối đa (độ) so với đầu đoạn thẳng, quá thì kéo về

/*************************** HỆ THỐNG *****************************************/
#define TICK_US         5000UL  // chu kỳ điều khiển 5ms
#define BUTTON_ADC_TH   900
#define STALL_TICKS     80      // 0.4s
#define STALL_MIN_CNT   ((unsigned long)(2.0f * COUNTS_PER_MM * 2)) // < 2mm moi banh trong 0.4s = ket (encTotal dem ca 2 banh)
#define EE_MAP_MAGIC    0x5A
#define EE_CAL_MAGIC    0xC7
#define EE_MAP_ADDR     0       // [0]=magic [1]=size [2..]=ô
#define EE_CAL_ADDR     300
#define EE_TUNE_ADDR    340
#define EE_START_ADDR   390     // 0 = xuất phát góc dưới-TRÁI, 1 = góc dưới-PHẢI
#define EE_SIZE         512

/*************************** BIẾN TOÀN CỤC ************************************/
enum { MV_OK = 0, MV_WALL, MV_ABORT };

volatile long encL = 0, encR = 0;
volatile unsigned long encTotal = 0;
volatile int8_t dirL = 1, dirR = 1;

int sL, sR, sF1, sF2, sF;
int hL[3], hR[3], hF[3];
uint8_t hI = 0;

float centerL, centerR, frontCenter;
int sideThL, sideThR, frontWallTh, frontStopTh;
bool calibrated = false;

int curPwm = 0, steerNow = 0;
bool dbgDrive = false; uint8_t dbgK = 0;
long segL0 = 0, segR0 = 0, headRef = 0;
unsigned long lastTick = 0, stallRef = 0;
uint16_t stallCnt = 0;

#define NCELL (MAZE_SIZE * MAZE_SIZE)
#define INF   0xFF
uint8_t  maze[NCELL];   // bit0..3: có tường N E S W ; bit4..7: đã biết N E S W
uint8_t  work[2 * NCELL];            // vùng nhớ dùng chung: Flood Fill (dist+q) HOẶC A* (gCost)
uint8_t * const dist = work;         // khoảng cách tới đích (mê cung 16x16 luôn < 255)
uint8_t * const q    = work + NCELL;
bool mapDirty = false, mapLoaded = false;

const int8_t DX[4] = {0, 1, 0, -1};
const int8_t DY[4] = {1, 0, -1, 0};
const int    OFF[4] = {MAZE_SIZE, 1, -MAZE_SIZE, -1};
uint8_t startX = 0;               // cột ô xuất phát (0 hoặc MAZE_SIZE-1), lệnh B
uint8_t rx = 0, ry = 0, rh = 0;   // vị trí + hướng xe (0=Bắc 1=Đông 2=Nam 3=Tây)

struct Seg { uint8_t dir; uint8_t n; };
Seg segs[128];                    // đường quanh co có thể > 80 đoạn

/*************************** ENCODER ******************************************/
void ISR_ATTR isrL() { encL += dirL; encTotal++; }
void ISR_ATTR isrR() { encR += dirR; encTotal++; }
long readEncL() { noInterrupts(); long v = encL; interrupts(); return v; }
long readEncR() { noInterrupts(); long v = encR; interrupts(); return v; }
unsigned long readEncTotal() { noInterrupts(); unsigned long v = encTotal; interrupts(); return v; }

/*************************** ĐỘNG CƠ ******************************************/
void setMotors(int pl, int pr) {
  pl = constrain(pl, -255, 255);
  pr = constrain(pr, -255, 255);
  if (pl > 0) dirL = 1; else if (pl < 0) dirL = -1;
  if (pr > 0) dirR = 1; else if (pr < 0) dirR = -1;
  digitalWrite(LEFT_DIR, pl < 0);
  analogWrite(LEFT_PWM, abs(pl));
  digitalWrite(RIGHT_DIR, pr >= 0);      // bánh phải đảo chiều (giữ như code cũ)
  analogWrite(RIGHT_PWM, abs(pr));
}
// PWM = 0 trên TB6612 (IN1/IN2 khác mức) = phanh ngắn mạch
void brake() { setMotors(0, 0); curPwm = 0; steerNow = 0; }

/*************************** CẢM BIẾN *****************************************/
static inline int adcRead(uint8_t pin) { analogRead(pin); return analogRead(pin); }

void readSensors() {
  int oL = adcRead(IR_LEFT), oR = adcRead(IR_RIGHT);
  int o1 = adcRead(IR_F1),   o2 = adcRead(IR_F2);
  digitalWrite(EMIT_LF, HIGH);
  digitalWrite(EMIT_R, HIGH);
  delayMicroseconds(EMIT_SETTLE_US);
  int nL = adcRead(IR_LEFT), nR = adcRead(IR_RIGHT);
  int n1 = adcRead(IR_F1),   n2 = adcRead(IR_F2);
  digitalWrite(EMIT_LF, LOW);
  digitalWrite(EMIT_R, LOW);
  sL  = max(0, nL - oL);
  sR  = max(0, nR - oR);
  sF1 = max(0, n1 - o1);
  sF2 = max(0, n2 - o2);
  sF  = sF1 + sF2;
  hL[hI] = sL; hR[hI] = sR; hF[hI] = sF;
  hI = (hI + 1) % 3;
}
int avg3(const int *h) { return (h[0] + h[1] + h[2]) / 3; }
int memL = 0, memR = 0; bool memValid = false;   // cảm biến cạnh chụp sớm (tia chéo nhìn trước ~1 ô)

int readFuncAdc() { return adcRead(FUNC_PIN); }
bool buttonDown() { return readFuncAdc() > BUTTON_ADC_TH; }

// Bảng giải mã DIP của UKMARSBOT (mạch chia áp R2..R6)
const int SW_ADC[17] = {660, 647, 630, 614, 590, 570, 545, 522, 461, 429, 385, 343, 271, 212, 128, 44, 0};
int decodeSwitches(int a) {
  for (int i = 0; i < 16; i++)
    if (a > (SW_ADC[i] + SW_ADC[i + 1]) / 2) return 15 - i;
  return 0;
}
// DIP trên xe này: nhãn ON = mở mạch (ngược) và công tắc 1 là bit lớn nhất.
// Đổi về: chế độ = (CT1 ON ? 1 : 0) + (CT2 ON ? 2 : 0) + (CT3 ON ? 4 : 0); CT4 bỏ qua.
int dipMode(int a) {
  int inv = 15 - decodeSwitches(a);
  return ((inv >> 3) & 1) | (((inv >> 2) & 1) << 1) | (((inv >> 1) & 1) << 2);
}

/*************************** HIỆU CHUẨN ***************************************/
struct Calib { uint8_t magic; int16_t lc, rc, fc; };

void applyCalib(int lc, int rc, int fc) {
  centerL = lc; centerR = rc; frontCenter = fc;
  sideThL     = max(2, (int)(lc * SIDE_WALL_RATIO + 0.5f));
  sideThR     = max(2, (int)(rc * SIDE_WALL_RATIO + 0.5f));
  frontWallTh = max(2, (int)(fc * FRONT_WALL_RATIO + 0.5f));
  frontStopTh = max(frontWallTh + 3, (int)(fc * FRONT_STOP_RATIO + 0.5f));
}
void loadCalib() {
  Calib c;
  EEPROM.get(EE_CAL_ADDR, c);
  if (c.magic == EE_CAL_MAGIC && c.lc > 0 && c.rc > 0 && c.fc > 0) {
    applyCalib(c.lc, c.rc, c.fc);
    calibrated = true;
  } else {
    applyCalib(DEF_CENTER_L, DEF_CENTER_R, DEF_FRONT_C);
    calibrated = false;
  }
}
void eeCommit() {
#if defined(ARDUINO_ARCH_ESP32)
  EEPROM.commit();
#endif
}

/*************************** VÒNG ĐIỀU KHIỂN **********************************/
void waitTick() {
  while ((unsigned long)(micros() - lastTick) < TICK_US) {}
  lastTick += TICK_US;
  if ((unsigned long)(micros() - lastTick) > TICK_US) lastTick = micros();
}
void stallReset() { stallRef = readEncTotal(); stallCnt = 0; }
bool stallCheck() {
  if (++stallCnt < STALL_TICKS) return false;
  unsigned long t = readEncTotal();
  bool st = (t - stallRef) < STALL_MIN_CNT;
  stallRef = t; stallCnt = 0;
  return st;
}
bool abortReq() { return buttonDown(); }

void resetSegment() { segL0 = readEncL(); segR0 = readEncR(); headRef = 0; }
// Sang ô kế tiếp mà GIỮ hướng chuẩn: độ lệch còn lại (do phanh ở ô trước) được bù ở ô này.
void nextCellSegment() {
  long err = (readEncL() - segL0) - (readEncR() - segR0) * tn.encK / 1000 - headRef;
  long lim = (long)(2 * 5 * COUNTS_PER_DEG);       // tối đa bù 5°
  err = constrain(err, -lim, lim);
  resetSegment();
  headRef = -err;
}
float segPosMM() { return ((readEncL() - segL0) + (readEncR() - segR0)) * 0.5f / COUNTS_PER_MM; }

// Lái: bám tâm giữa 2 tường; không có tường -> giữ hướng bằng encoder
int steering(bool useWalls) {
  long hd = (readEncL() - segL0) - (readEncR() - segR0) * tn.encK / 1000;   // >0: xe đang lệch phải
  bool wl = USE_WALL_STEER && useWalls && sL > sideThL;
  bool wr = USE_WALL_STEER && useWalls && sR > sideThR;
  int target;
  if (wl || wr) {
    float eL = sL / centerL - 1.0f, eR = sR / centerR - 1.0f;
    float e = (wl && wr) ? (eL - eR) : (wl ? eL : -eR);  // >0: sát trái (1 tường: không nhân đôi)
    target = (int)(KP_WALL * e);
    headRef = hd;
  } else {
    target = (int)(-KP_HEADING * (hd - headRef));
  }
  // Giới hạn hướng: so với lúc bắt đầu đoạn (sau lần rẽ gần nhất) không cho lệch quá HEAD_MAX_DEG
  long maxHd = (long)(HEAD_MAX_DEG * 2.0f * COUNTS_PER_DEG);
  if (HEAD_MAX_DEG > 0 && hd > maxHd)  target = min(target, (int)(-KP_HEADING * (hd - maxHd)) - 4);
  if (HEAD_MAX_DEG > 0 && hd < -maxHd) target = max(target, (int)(-KP_HEADING * (hd + maxHd)) + 4);
  target = constrain(target, -STEER_MAX, STEER_MAX);
  if (target > steerNow + STEER_STEP) steerNow += STEER_STEP;
  else if (target < steerNow - STEER_STEP) steerNow -= STEER_STEP;
  else steerNow = target;
  return steerNow;
}

// Chạy thẳng tới targetMM (tính từ đầu đoạn). endPwm = 0 -> dừng tại đích.
uint8_t driveTo(float targetMM, int maxPwm, int endPwm, bool useWalls) {
  stallReset();
  while (true) {
    waitTick();
    readSensors();
    if (abortReq()) { brake(); Serial.println(F("STOP: nut bam")); return MV_ABORT; }
    if (stallCheck()) { brake(); Serial.println(F("STOP: ket banh (stall)")); return MV_ABORT; }
    float rem = targetMM - segPosMM();
    if (rem <= 0) break;
    if (sF > frontStopTh) { brake(); return MV_WALL; }
    int pwm = curPwm + ACCEL_STEP;
    if (pwm > maxPwm) pwm = maxPwm;
    float vlim = sqrtf((float)endPwm * endPwm + 2.0f * DECEL_K * rem);
    if (pwm > vlim) pwm = (int)vlim;
    if (pwm < MIN_PWM) pwm = MIN_PWM;
    curPwm = pwm;
    int c = steering(useWalls);
    setMotors((long)(pwm + c) * tn.trimL / 100, (long)(pwm - c) * tn.trimR / 100);
    if (dbgDrive && !(++dbgK & 1)) {
      Serial.print('v'); Serial.print(' '); Serial.print(segPosMM(), 0); Serial.print(' ');
      Serial.print(sL); Serial.print(' '); Serial.print(sR); Serial.print(' '); Serial.print(sF); Serial.print(' ');
      Serial.print((readEncL() - segL0) - (readEncR() - segR0)); Serial.print(' '); Serial.print(pwm); Serial.print(' '); Serial.println(c);
    }
  }
  if (endPwm == 0) brake();
  return MV_OK;
}

// Quay tại chỗ. deg > 0: quay TRÁI, deg < 0: quay PHẢI
// (Đã thử bù góc bằng đo encoder sau phanh: KHÔNG dùng được vì encoder XOR không biết chiều,
//  bánh bật ngược khi phanh vẫn bị đếm là quay tiếp -> bù sai, xoay ngày càng lệch.)
uint8_t turnInPlace(int deg) {
  brake();
  long l0 = readEncL(), r0 = readEncR();
  float target = abs(deg) * COUNTS_PER_DEG - TURN_EARLY_CNT;
  float slowZone = TURN_SLOW_DEG * COUNTS_PER_DEG;
  int s = (deg > 0) ? 1 : -1;
  int pwm = MIN_PWM;
  stallReset();
  while (true) {
    waitTick();
    if (abortReq()) { brake(); Serial.println(F("STOP: nut bam")); return MV_ABORT; }
    if (stallCheck()) { brake(); Serial.println(F("STOP: ket banh (stall)")); return MV_ABORT; }
    long dl = labs(readEncL() - l0), dr = labs(readEncR() - r0);
    float rem = target - (dl + dr) * 0.5f;
    if (rem <= 0) break;
    int want = (rem < slowZone) ? TURN_PWM_SLOW : TURN_PWM;
    if (pwm < want) pwm = min(pwm + 2 * ACCEL_STEP, want); else pwm = want;
    int bal = constrain((int)((dl - dr) * TURN_BAL_K), -20, 20);
    setMotors(-s * (pwm - bal), s * (pwm + bal));
  }
  brake();
  delay(TURN_SETTLE_MS);
  lastTick = micros();
  resetSegment();
  return MV_OK;
}

// Căn khoảng cách tới tường trước (chỉ khi đã hiệu chuẩn)
void frontAlign() {
  if (!USE_FRONT_ALIGN || !calibrated) return;
  waitTick(); readSensors();
  if (sF < frontWallTh) return;
  unsigned long t0 = millis();
  uint8_t ok = 0;
  long a0 = readEncL() + readEncR();
  long lim = (long)(2.0f * FRONT_ALIGN_MAX_MM * COUNTS_PER_MM);   // tổng 2 bánh
  while (millis() - t0 < 600) {
    waitTick();
    readSensors();
    if (abortReq()) break;
    long moved = readEncL() + readEncR() - a0;
    if (moved > lim || moved < -lim) break;       // không tiến/lùi quá FRONT_ALIGN_MAX_MM
    float e = 1.0f - (float)sF / frontCenter;     // >0: còn xa -> tiến
    if (fabsf(e) < 0.08f) { setMotors(0, 0); if (++ok >= 4) break; continue; }
    ok = 0;
    int p = constrain((int)(e * 150.0f), -70, 70);
    if (p > 0 && p < MIN_PWM) p = MIN_PWM;
    if (p < 0 && p > -MIN_PWM) p = -MIN_PWM;
    setMotors(p, p);
  }
  brake();
  resetSegment();
}

/*************************** BẢN ĐỒ *******************************************/
inline uint8_t cidx(uint8_t x, uint8_t y) { return y * MAZE_SIZE + x; }
bool isGoal(uint8_t x, uint8_t y) {
  uint8_t a = MAZE_SIZE / 2 - 1, b = MAZE_SIZE / 2;
  return (x == a || x == b) && (y == a || y == b);
}
bool inRange(int x, int y) { return x >= 0 && y >= 0 && x < MAZE_SIZE && y < MAZE_SIZE; }

// force = true: ghi đè cả cạnh đã biết (cảm biến trước / cạnh vừa đi qua)
void setWall(uint8_t x, uint8_t y, uint8_t d, bool wall, bool force) {
  uint8_t i = cidx(x, y);
  if (!force && (maze[i] & (0x10 << d))) return;
  int nx = x + DX[d], ny = y + DY[d];
  if (!inRange(nx, ny)) return;                      // tường biên: không đổi
  uint8_t o = (d + 2) & 3, j = cidx(nx, ny);
  uint8_t mi = maze[i] | (0x10 << d), mj = maze[j] | (0x10 << o);
  if (wall) { mi |= (1 << d); mj |= (1 << o); }
  else      { mi &= ~(1 << d); mj &= ~(1 << o); }
  if (mi != maze[i] || mj != maze[j]) { maze[i] = mi; maze[j] = mj; mapDirty = true; }
}
bool wallAt(uint8_t x, uint8_t y, uint8_t d) { return maze[cidx(x, y)] & (1 << d); }

void mazeInit() {
  for (int i = 0; i < NCELL; i++) maze[i] = 0;
  for (uint8_t i = 0; i < MAZE_SIZE; i++) {
    maze[cidx(i, MAZE_SIZE - 1)] |= 0x11;   // Bắc
    maze[cidx(MAZE_SIZE - 1, i)] |= 0x22;   // Đông
    maze[cidx(i, 0)]             |= 0x44;   // Nam
    maze[cidx(0, i)]             |= 0x88;   // Tây
  }
  mapDirty = true;
}
// Bản đồ mâu thuẫn: trước hết chỉ "quên" các TƯỜNG quanh xe (bán kính r ô) - chỗ dễ ghi nhầm nhất.
// Giữ nguyên tường biên và mọi cạnh mở đã biết.
void clearNear(uint8_t cx, uint8_t cy, uint8_t r) {
  for (int y = (int)cy - r; y <= (int)cy + r; y++)
    for (int x = (int)cx - r; x <= (int)cx + r; x++) {
      if (!inRange(x, y)) continue;
      for (uint8_t d = 0; d < 4; d++) {
        int nx = x + DX[d], ny = y + DY[d];
        if (!inRange(nx, ny)) continue;                // tường biên: giữ
        uint8_t i = cidx(x, y), j = cidx(nx, ny), o = (d + 2) & 3;
        if (!(maze[i] & (1 << d))) continue;            // chỉ quên cạnh đang là tường
        maze[i] &= ~((1 << d) | (0x10 << d));
        maze[j] &= ~((1 << o) | (0x10 << o));
        mapDirty = true;
      }
    }
}
void clearInterior() {          // phương án cuối: bản đồ vẫn mâu thuẫn sau clearNear
  uint8_t *keep = q;                              // mượn bộ đệm hàng đợi (tiết kiệm RAM)
  for (int i = 0; i < NCELL; i++) keep[i] = maze[i];
  mazeInit();
  for (uint8_t y = 0; y < MAZE_SIZE; y++)          // giữ lại các cạnh "mở" đã đi qua
    for (uint8_t x = 0; x < MAZE_SIZE; x++)
      for (uint8_t d = 0; d < 4; d++) {
        uint8_t m = keep[cidx(x, y)];
        if ((m & (0x10 << d)) && !(m & (1 << d))) setWall(x, y, d, false, true);
      }
}
// Chỉ ghi byte nào thay đổi (đỡ hao EEPROM, chạy được cả AVR lẫn ESP32)
void eeUpdate(int addr, uint8_t v) { if (EEPROM.read(addr) != v) EEPROM.write(addr, v); }
void saveMap() {
  if (!mapDirty) return;
  eeUpdate(EE_MAP_ADDR, EE_MAP_MAGIC);
  eeUpdate(EE_MAP_ADDR + 1, MAZE_SIZE);
  for (int i = 0; i < NCELL; i++) eeUpdate(EE_MAP_ADDR + 2 + i, maze[i]);
  eeCommit();
  mapDirty = false;
  lastTick = micros();
}
void loadMap() {
  if (EEPROM.read(EE_MAP_ADDR) == EE_MAP_MAGIC && EEPROM.read(EE_MAP_ADDR + 1) == MAZE_SIZE) {
    for (int i = 0; i < NCELL; i++) maze[i] = EEPROM.read(EE_MAP_ADDR + 2 + i);
    mapLoaded = true;
  } else {
    mazeInit();
    mapLoaded = false;
  }
}

inline bool passable(uint8_t c, uint8_t d, bool knownOnly) {
  uint8_t m = maze[c];
  if (m & (1 << d)) return false;
  if (knownOnly && !(m & (0x10 << d))) return false;
  return true;
}

// Flood Fill (BFS) từ đích ra. knownOnly = true: chỉ đi qua cạnh đã xác nhận mở
void flood(bool toGoal, bool knownOnly) {
  for (int i = 0; i < NCELL; i++) dist[i] = INF;
  int head = 0, tail = 0;
  if (toGoal) {
    for (uint8_t y = 0; y < MAZE_SIZE; y++)
      for (uint8_t x = 0; x < MAZE_SIZE; x++)
        if (isGoal(x, y)) { dist[cidx(x, y)] = 0; q[tail++] = cidx(x, y); }
  } else {
    dist[startX] = 0; q[tail++] = startX;   // ô xuất phát (startX, 0)
  }
  while (head < tail) {
    uint8_t c = q[head++];
    uint16_t nd = dist[c] + 1;
    if (nd >= INF) continue;
    for (uint8_t d = 0; d < 4; d++) {
      if (!passable(c, d, knownOnly)) continue;
      uint8_t n = c + OFF[d];
      if (dist[n] == INF) { dist[n] = nd; q[tail++] = n; }
    }
  }
}

// Chọn hướng có giá trị nhỏ nhất; bằng nhau thì ưu tiên ĐI THẲNG (ít cua = nhanh)
int8_t bestDir(uint8_t x, uint8_t y, uint8_t h, bool knownOnly) {
  static const uint8_t ord[4] = {0, 1, 3, 2};
  uint8_t c = cidx(x, y);
  uint8_t bd = INF;
  int8_t best = -1;
  for (uint8_t k = 0; k < 4; k++) {
    uint8_t d = (h + ord[k]) & 3;
    if (!passable(c, d, knownOnly)) continue;
    uint8_t n = c + OFF[d];
    if (dist[n] < bd) { bd = dist[n]; best = d; }
  }
  return best;
}

// Đọc tường khi xe ĐỨNG YÊN ở tâm ô (cảm biến cạnh chéo nhìn ~60mm trước trục -> vẫn trong ô hiện tại)
void senseAndMap() {
  int L = avg3(hL), R = avg3(hR), F = avg3(hF);
  bool wl = L > sideThL, wr = R > sideThR, wf = F > FRONT_STILL_TH;
  setWall(rx, ry, (rh + 3) & 3, wl, true);
  setWall(rx, ry, (rh + 1) & 3, wr, true);
  setWall(rx, ry, rh, wf, true);
  // LOG: o x,y huong | cam bien L R F | tuong L R F | encoder
  Serial.print(F("C ")); Serial.print(rx); Serial.print(','); Serial.print(ry);
  Serial.print(F(" h")); Serial.print(rh);
  Serial.print(F(" s ")); Serial.print(L); Serial.print(' '); Serial.print(R); Serial.print(' '); Serial.print(F);
  Serial.print(F(" w ")); Serial.print(wl); Serial.print(wr); Serial.print(wf);
  Serial.print(F(" e ")); Serial.print(readEncL()); Serial.print(' '); Serial.println(readEncR());
}
// Dừng hẳn, chờ xe hết rung rồi lấy mẫu cảm biến
void readStill() {
  brake();
  delay(STEP_PAUSE_MS);
  lastTick = micros();
  for (uint8_t i = 0; i < 4; i++) { waitTick(); readSensors(); }
}

// Xoay nhẹ tại chỗ cho tới khi vuông góc với tường trước (F1/F2 = FRONT_RATIO0). Trả về góc đã ước lượng.
float frontAngle() { return -10.0f * logf((sF1 + 1.0f) / (sF2 + 1.0f) / FRONT_RATIO0); }  // + = lệch trái
float squareToFront() {
  if (!USE_SQUARE || sF1 < SQUARE_MIN_F || sF2 < SQUARE_MIN_F2) return 0;
  float a0 = frontAngle();
  unsigned long t0 = millis();
  uint8_t ok = 0;
  lastTick = micros();
  while (millis() - t0 < 700) {
    waitTick(); readSensors();
    if (abortReq()) break;
    if (sF1 < SQUARE_MIN_F / 2 || sF2 < 2) break;
    float a = frontAngle();
    if (fabsf(a) < 0.8f) { setMotors(0, 0); if (++ok >= 3) break; continue; }
    ok = 0;
    int p = constrain((int)(fabsf(a) * 4.0f) + MIN_PWM, MIN_PWM, MIN_PWM + 25);
    if (a > 0) setMotors(p, -p); else setMotors(-p, p);   // lệch trái -> xoay phải
  }
  brake();
  delay(STEP_PAUSE_MS);
  lastTick = micros();
  for (uint8_t i = 0; i < 3; i++) { waitTick(); readSensors(); }
  resetSegment();
  Serial.print(F("SQ ")); Serial.print(a0, 1); Serial.print(F(" -> ")); Serial.println(frontAngle(), 1);
  return a0;
}

int relToDeg(uint8_t rel) { return rel == 1 ? -90 : (rel == 3 ? 90 : 180); }

/*************************** SEARCH (FLOOD FILL, TỪNG Ô) **********************/
// Mỗi bước: chạy đúng 1 ô -> DỪNG -> đọc trái/phải/trước khi đứng yên -> Flood Fill -> quyết định.
// Điều kiện: xe đang đứng yên ở tâm ô (rx,ry), hướng rh
uint8_t searchTo(bool toGoal) {
  uint8_t stuckCnt = 0;                             // số lần mâu thuẫn liên tiếp mà chưa sang được ô mới
  readStill();
  resetSegment();                                 // hướng hiện tại (vừa đặt / vừa quay) làm chuẩn
  senseAndMap();
  if (wallAt(rx, ry, rh)) squareToFront();
  while (true) {
    bool arrived = toGoal ? isGoal(rx, ry) : (rx == startX && ry == 0);
    if (arrived) { saveMap(); return MV_OK; }
    flood(toGoal, false);
    if (dist[cidx(rx, ry)] == INF) {
      if (++stuckCnt > 3) {                         // bị nhốt thật -> dừng, không lặp vô hạn
        brake(); saveMap(); Serial.println(F("BI NHOT: khong co loi ra -> DUNG")); return MV_ABORT;
      }
      Serial.println(F("MAU THUAN -> quen tuong quanh xe (r=2)"));
      clearNear(rx, ry, 2);
      flood(toGoal, false);
      if (dist[cidx(rx, ry)] == INF) {
        Serial.println(F("MAU THUAN -> xoa toan bo tuong"));
        clearInterior();
        flood(toGoal, false);
        if (dist[cidx(rx, ry)] == INF) { brake(); return MV_ABORT; }
      }
    }
    int8_t d = bestDir(rx, ry, rh, false);
    if (d < 0) { brake(); return MV_ABORT; }
    uint8_t rel = (d - rh) & 3;
    Serial.print(F("DEC ")); Serial.print(rx); Serial.print(','); Serial.print(ry);
    Serial.print(F(" h")); Serial.print(rh); Serial.print(F(" -> d")); Serial.print(d);
    Serial.print(F(" m=")); Serial.print(maze[cidx(rx, ry)], HEX);
    Serial.print(F(" dist=")); Serial.println(dist[cidx(rx, ry)]);

    if (rel != 0) {                                 // quay tại tâm ô
      saveMap();
      Serial.print(F("TURN ")); Serial.println(relToDeg(rel));
      if (turnInPlace(relToDeg(rel)) == MV_ABORT) return MV_ABORT;
      rh = d;
      readStill();
      if (sF > FRONT_STILL_TH) {                    // quay xong thấy tường trước -> ghi, chọn lại
        Serial.print(F("FIX sau quay F=")); Serial.println(sF);
        setWall(rx, ry, rh, true, true);
        squareToFront();
        continue;
      }
    }

    if (rel == 0) nextCellSegment();                // đi thẳng tiếp: giữ hướng chuẩn qua các lần dừng
    else resetSegment();                            // vừa quay/chỉnh: lấy hướng mới làm chuẩn
    uint8_t r = driveTo(CELL_MM, SEARCH_PWM, 0, true);
    if (r == MV_ABORT) { Serial.println(F("ABORT")); return MV_ABORT; }
    if (r == MV_WALL) {                             // phanh khẩn: có tường trước mà chưa ghi
      Serial.print(F("WALLSTOP F=")); Serial.println(sF);
      setWall(rx, ry, rh, true, true);
      readStill();
      continue;
    }
    setWall(rx, ry, rh, false, true);               // cạnh vừa đi qua chắc chắn mở
    stuckCnt = 0;
    rx += DX[rh];
    ry += DY[rh];
    readStill();
    senseAndMap();
    if (wallAt(rx, ry, rh)) squareToFront();       // có tường trước -> chỉnh vuông góc
  }
}

/*************************** A* THEO THỜI GIAN *******************************/
// Tìm đường NHANH NHẤT (không phải ít ô nhất) trên các cạnh ĐÃ BIẾT là mở.
// Trạng thái = (ô, trục đang đi): trục 0 = dọc (Bắc/Nam), 1 = ngang (Đông/Tây) -> 512 trạng thái.
// Chi phí (đơn vị 0.2 s): mỗi ô thẳng AS_CELL, mỗi lần quay 90° thêm AS_TURN.
// Heuristic = chi phí chính xác khi KHÔNG có tường -> nhất quán, A* cho kết quả tối ưu.
#define AS_CELL 4        // 1 ô 180mm ở PWM 255 ≈ 0.8 s
#define AS_TURN 5        // giảm tốc + quay 90° + tăng tốc ≈ 1.0 s
#define NSTATE (2 * NCELL)
uint8_t * const fMod = work;         // f mod 256 cho 512 trạng thái, dùng chung vùng nhớ với Flood Fill
uint8_t openB[NSTATE / 8], closedB[NSTATE / 8];
inline bool bGet(const uint8_t *b, uint16_t i) { return b[i >> 3] & (1 << (i & 7)); }
inline void bSet(uint8_t *b, uint16_t i) { b[i >> 3] |= (1 << (i & 7)); }

uint8_t heurCost(uint8_t c, uint8_t ax) {
  uint8_t x = c % MAZE_SIZE, y = c / MAZE_SIZE;
  uint8_t a = MAZE_SIZE / 2 - 1, b = MAZE_SIZE / 2;
  uint8_t dx = x < a ? a - x : (x > b ? x - b : 0);
  uint8_t dy = y < a ? a - y : (y > b ? y - b : 0);
  bool turn = (dx && dy) || (dx && ax == 0) || (dy && ax == 1);
  return (dx + dy) * AS_CELL + (turn ? AS_TURN : 0);
}

// Kết quả ghi vào segs[]. Trả về số đoạn (0 = không có đường). cost = tổng chi phí (đơn vị 0.2 s).
// Lưu f = g + h theo MODULO 256 (1 byte/trạng thái, đủ RAM): với heuristic nhất quán, mọi nút đang mở
// có f trong [fCur, fCur + 18] nên so sánh "(f - fCur) & 255" vẫn chính xác; đường dài > 51 s vẫn đúng.
uint16_t astarPlan(uint16_t &cost) {
  memset(openB, 0, sizeof(openB)); memset(closedB, 0, sizeof(closedB));
  uint16_t s = startX;                               // xuất phát mũi hướng Bắc -> trục dọc
  uint16_t fCur = heurCost(s, 0);
  fMod[s] = fCur & 0xFF; bSet(openB, s);
  int16_t goal = -1;
  while (true) {
    uint16_t best = 0xFFFF; uint8_t br = 0xFF;      // trạng thái mở có f nhỏ nhất
    for (uint16_t i = 0; i < NSTATE; i++) {
      if (!bGet(openB, i) || bGet(closedB, i)) continue;
      uint8_t r = (uint8_t)(fMod[i] - fCur);
      if (best == 0xFFFF || r < br) { br = r; best = i; }
    }
    if (best == 0xFFFF) return 0;
    fCur += br;
    bSet(closedB, best);
    uint8_t c = best & 0xFF, ax = best >> 8;
    if (isGoal(c % MAZE_SIZE, c / MAZE_SIZE)) { goal = best; break; }
    uint16_t gb = fCur - heurCost(c, ax);
    for (uint8_t d = 0; d < 4; d++) {
      if (!passable(c, d, true)) continue;
      uint8_t na = d & 1, n = (uint8_t)(c + OFF[d]);
      uint16_t ni = (uint16_t)na * NCELL + n;
      if (bGet(closedB, ni)) continue;
      uint16_t nf = gb + AS_CELL + (na != ax ? AS_TURN : 0) + heurCost(n, na);
      if (!bGet(openB, ni) || nf < fCur + (uint8_t)(fMod[ni] - fCur)) {
        fMod[ni] = nf & 0xFF; bSet(openB, ni);
      }
    }
  }
  cost = fCur;                                       // h(đích) = 0 -> f = g
  // Lần ngược từ đích về start (g = f - h, so sánh modulo 256), gom các ô cùng hướng thành đoạn
  uint16_t nSeg = 0;
  uint16_t cur = goal;
  while (cur != s) {
    uint8_t c = cur & 0xFF, ax = cur >> 8, x = c % MAZE_SIZE, y = c / MAZE_SIZE;
    uint8_t gc = fMod[cur] - heurCost(c, ax);
    bool found = false;
    for (uint8_t d = ax; d < 4 && !found; d += 2) {   // hướng đến: cùng trục với ax
      int px = x - DX[d], py = y - DY[d];
      if (!inRange(px, py)) continue;
      uint8_t p = cidx(px, py);
      if (!passable(p, d, true)) continue;
      for (uint8_t pa = 0; pa < 2 && !found; pa++) {
        uint16_t pi = (uint16_t)pa * NCELL + p;
        if (!bGet(closedB, pi)) continue;
        uint8_t gp = fMod[pi] - heurCost(p, pa);
        if ((uint8_t)(gp + AS_CELL + (pa != ax ? AS_TURN : 0)) != gc) continue;
        if (nSeg == 0 || segs[nSeg - 1].dir != d) {
          if (nSeg >= sizeof(segs) / sizeof(segs[0])) return 0;
          segs[nSeg].dir = d; segs[nSeg].n = 0; nSeg++;
        }
        segs[nSeg - 1].n++;
        cur = pi; found = true;
      }
    }
    if (!found) return 0;
  }
  for (uint16_t i = 0; i < nSeg / 2; i++) { Seg t = segs[i]; segs[i] = segs[nSeg - 1 - i]; segs[nSeg - 1 - i] = t; }
  return nSeg;
}

// In kế hoạch chạy nhanh (lệnh R, và trước mỗi speed run)
void printPlan(uint16_t nSeg, uint16_t cost) {
  uint16_t cells = 0, turns = 0; uint8_t h = 0;
  for (uint16_t i = 0; i < nSeg; i++) { cells += segs[i].n; if (segs[i].dir != h) turns++; h = segs[i].dir; }
  Serial.print(F("A*: ")); Serial.print(cells); Serial.print(F(" o, ")); Serial.print(turns);
  Serial.print(F(" cua, ")); Serial.print(nSeg); Serial.print(F(" doan, ~")); Serial.print(cost * 0.2f, 1);
  Serial.println(F(" s"));
  static const char DN[4] = {'B', 'D', 'N', 'T'};
  for (uint16_t i = 0; i < nSeg; i++) { Serial.print(DN[segs[i].dir]); Serial.print(segs[i].n); Serial.print(' '); }
  Serial.println();
}

// Lệnh thử Z: sinh mê cung giả lập (giống script Python kiểm thử), chạy A*, rồi nạp lại map thật
uint32_t lcgS;
uint16_t lcg() { lcgS = lcgS * 1103515245UL + 12345UL; return (lcgS >> 16) & 0x7FFF; }
void carve(uint8_t c, uint8_t d) {
  uint8_t n = c + OFF[d];
  maze[c] &= ~(1 << d); maze[n] &= ~(1 << ((d + 2) & 3));
}
void genTestMaze(uint16_t seed, uint16_t extra) {
  lcgS = seed;
  for (int i = 0; i < NCELL; i++) { maze[i] = 0xFF; dist[i] = 0; }
  uint16_t sp = 0; q[sp++] = 0; dist[0] = 1;
  while (sp) {
    uint8_t c = q[sp - 1], x = c % MAZE_SIZE, y = c / MAZE_SIZE, nb[4], k = 0;
    for (uint8_t d = 0; d < 4; d++)
      if (inRange(x + DX[d], y + DY[d]) && !dist[(uint8_t)(c + OFF[d])]) nb[k++] = d;
    if (!k) { sp--; continue; }
    uint8_t d = nb[lcg() % k], n = c + OFF[d];
    carve(c, d); dist[n] = 1; q[sp++] = n;
  }
  for (uint16_t i = 0; i < extra; i++) {
    uint8_t c = lcg() % NCELL, d = lcg() % 4;
    if (inRange(c % MAZE_SIZE + DX[d], c / MAZE_SIZE + DY[d])) carve(c, d);
  }
}

/*************************** SPEED RUN ****************************************/
uint8_t speedRun(int maxPwm) {
  uint16_t cost = 0;
  uint16_t nSeg = astarPlan(cost);                  // đường NHANH NHẤT trên cạnh đã biết
  if (nSeg == 0) return MV_WALL;                   // chưa có đường đã biết
  Serial.print(F("Speed run "));
  printPlan(nSeg, cost);

  rx = startX; ry = 0; rh = 0;
  brake();
  resetSegment();
  lastTick = micros();
  float carry = START_OFFSET_MM;
  for (uint16_t i = 0; i < nSeg; i++) {
    uint8_t rel = (segs[i].dir - rh) & 3;
    if (rel != 0) {
      if (wallAt(rx, ry, rh)) frontAlign();
      if (turnInPlace(relToDeg(rel)) == MV_ABORT) return MV_ABORT;
      rh = segs[i].dir;
      carry = 0;
    }
    float len = segs[i].n * CELL_MM + carry;
    carry = 0;
    uint8_t r = driveTo(len, maxPwm, 0, true);
    if (r == MV_ABORT) return MV_ABORT;
    if (r == MV_WALL) {                            // bản đồ sai -> chuyển sang dò
      uint8_t k = (uint8_t)((segPosMM() + 0.3f * CELL_MM) / CELL_MM);
      if (k > segs[i].n) k = segs[i].n;
      rx += DX[rh] * k; ry += DY[rh] * k;
      setWall(rx, ry, rh, true, true);
      frontAlign();
      return MV_WALL;
    }
    rx += DX[rh] * segs[i].n;
    ry += DY[rh] * segs[i].n;
  }
  if (wallAt(rx, ry, rh)) frontAlign();
  return MV_OK;
}

/*************************** TIỆN ÍCH *****************************************/
void blink(uint8_t n, int ms) {
  for (uint8_t i = 0; i < n; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW);  delay(ms);
  }
}
void faceNorth() {
  uint8_t rel = (0 - rh) & 3;
  if (rel) { turnInPlace(relToDeg(rel)); rh = 0; }
}
void reportOptimal() {
  flood(true, true);  uint8_t known = dist[startX];
  flood(true, false); uint8_t best  = dist[startX];
  Serial.print(F("Duong da biet: ")); Serial.print(known);
  Serial.print(F(" o | toi uu co the: ")); Serial.println(best);
  if (known == best) { Serial.println(F("=> Da chac chan DUONG NGAN NHAT")); blink(6, 80); }
  else blink(2, 400);
}

void printMap() {
  for (int y = MAZE_SIZE - 1; y >= 0; y--) {
    for (uint8_t x = 0; x < MAZE_SIZE; x++) {
      uint8_t m = maze[cidx(x, y)];
      Serial.print('+');
      Serial.print((m & 0x01) ? F("---") : ((m & 0x10) ? F("   ") : F(" . ")));
    }
    Serial.println('+');
    for (uint8_t x = 0; x < MAZE_SIZE; x++) {
      uint8_t m = maze[cidx(x, y)];
      Serial.print((m & 0x08) ? '|' : ((m & 0x80) ? ' ' : ':'));
      if (x == startX && y == 0) Serial.print(F(" S "));
      else if (isGoal(x, y)) Serial.print(F(" G "));
      else Serial.print(F("   "));
    }
    Serial.println('|');
  }
  for (uint8_t x = 0; x < MAZE_SIZE; x++) Serial.print(F("+---"));
  Serial.println('+');
}

void printSensorsLine() {
  Serial.print(F("L=")); Serial.print(sL);
  Serial.print(F(" R=")); Serial.print(sR);
  Serial.print(F(" F1=")); Serial.print(sF1);
  Serial.print(F(" F2=")); Serial.print(sF2);
  Serial.print(F(" F=")); Serial.print(sF);
  Serial.print(F(" | tuong L/R/F: "));
  Serial.print(sL > sideThL); Serial.print(sR > sideThR); Serial.print(sF > frontWallTh);
  Serial.print(F(" | encL=")); Serial.print(readEncL());
  Serial.print(F(" encR=")); Serial.print(readEncR());
  Serial.print(F(" | DIP=")); Serial.print(dipMode(readFuncAdc()));
  Serial.print(F(" | A6=")); Serial.print(readFuncAdc());
  Serial.print(F(" A7=")); Serial.println(adcRead(BAT_PIN));
}

/*************************** CÁC CHẾ ĐỘ ***************************************/
void runCompetition(bool forceSearch, int runPwm) {
  rx = startX; ry = 0; rh = 0;
  uint8_t r;
  flood(true, true);
  bool havePath = !forceSearch && dist[startX] != INF;
  if (havePath) {
    Serial.println(F("== SPEED RUN =="));
    r = speedRun(runPwm);
    if (r == MV_WALL) { Serial.println(F("Ban do sai -> chuyen sang SEARCH")); r = searchTo(true); }
  } else {
    Serial.println(F("== SEARCH (Flood Fill) =="));
    r = searchTo(true);
  }
  if (r == MV_ABORT) { brake(); saveMap(); Serial.println(F("DUNG (nut bam / ket)")); printMap(); return; }
  Serial.println(F("TOI DICH!"));
  digitalWrite(LED_PIN, HIGH);
  delay(400);
  digitalWrite(LED_PIN, LOW);
  lastTick = micros();
  r = searchTo(false);                            // quay về Start, dò thêm đường
  if (r == MV_OK) { faceNorth(); Serial.println(F("Da ve Start")); }
  brake();
  saveMap();
  reportOptimal();
  printMap();
}

void modeMonitor() {
  Serial.println(F("== MONITOR (bam nut de thoat) =="));
  delay(300);
  while (!buttonDown()) {
    readSensors();
    printSensorsLine();
    delay(100);
  }
  while (buttonDown()) delay(10);
}

void modeTestStraight() {
  resetSegment(); lastTick = micros();
  uint8_t r = driveTo(4 * CELL_MM, SEARCH_PWM, 0, true);
  delay(200);
  Serial.print(F("Ket qua=")); Serial.print(r);
  Serial.print(F(" | encoder do duoc: ")); Serial.print(segPosMM());
  Serial.print(F(" mm (lenh ")); Serial.print(4 * CELL_MM); Serial.println(F(" mm)"));
  Serial.println(F("Thuoc do thuc te > encoder -> GIAM COUNTS_PER_MM; nho hon -> TANG"));
}

void modeTestTurns() {
  for (uint8_t i = 0; i < 4; i++) { if (turnInPlace(-90) == MV_ABORT) return; delay(250); }
  delay(1000);
  for (uint8_t i = 0; i < 4; i++) { if (turnInPlace(90) == MV_ABORT) return; delay(250); }
  Serial.println(F("Quay thieu -> TANG COUNTS_PER_DEG ; quay du -> GIAM"));
}

void modeCalibrate() {
  Serial.println(F("== HIEU CHUAN: xe o GIUA o, co tuong TRAI + PHAI + TRUOC =="));
  delay(500);
  long a = 0, b = 0, c = 0;
  for (int i = 0; i < 64; i++) { readSensors(); a += sL; b += sR; c += sF; delay(5); }
  int lc = a / 64, rc = b / 64, fc = c / 64;
  Serial.print(F("Giua o: L=")); Serial.print(lc);
  Serial.print(F(" R=")); Serial.print(rc);
  Serial.print(F(" F=")); Serial.println(fc);
  if (lc < 4 || rc < 4 || fc < 4) {
    Serial.println(F("LOI: tin hieu qua yeu (<4). Kiem tra den phat / vi tri xe. KHONG luu."));
    blink(15, 60);
    return;
  }
  Calib cal = {EE_CAL_MAGIC, (int16_t)lc, (int16_t)rc, (int16_t)fc};
  EEPROM.put(EE_CAL_ADDR, cal);
  eeCommit();
  applyCalib(lc, rc, fc);
  calibrated = true;
  Serial.print(F("Da luu. Nguong: canh trai>")); Serial.print(sideThL);
  Serial.print(F(" canh phai>")); Serial.print(sideThR);
  Serial.print(F(" truoc>")); Serial.print(frontWallTh);
  Serial.print(F(" phanh khan>")); Serial.println(frontStopTh);
  blink(3, 300);
}

void printMenu() {
  Serial.println();
  Serial.println(F("=== MICROMOUSE FLOOD FILL - MYSTERIOUS MAZE 2026 ==="));
  Serial.print(F("Hieu chuan: ")); Serial.println(calibrated ? F("CO") : F("CHUA (dung mac dinh)"));
  Serial.print(F("Xuat phat: goc duoi-")); Serial.println(startX ? F("PHAI (B 1)") : F("TRAI (B 0, chuan luat thi)"));
  Serial.print(F("Ban do EEPROM: ")); Serial.println(mapLoaded ? F("CO") : F("TRONG"));
  Serial.println(F("DIP: 0=Thi 1=Search moi 2=Run an toan 3=Monitor 4=Test thang 5=Test quay 6=In map 7=Hieu chuan"));
  Serial.println(F("Chinh DIP roi BAM + NHA nut de chay."));
}

/*************************** TUNE + LỆNH SERIAL ******************************/
void loadTune() {
  Tune t;
  EEPROM.get(EE_TUNE_ADDR, t);
  if (t.magic == EE_TUNE_MAGIC && t.cpmm > 1 && t.cpmm < 50 && t.cpdeg > 0.5f && t.cpdeg < 20) { tn = t; if (tn.encK < 900 || tn.encK > 1100) tn.encK = 1000; }
}
void saveTune() { tn.magic = EE_TUNE_MAGIC; EEPROM.put(EE_TUNE_ADDR, tn); eeCommit(); }
void printTune() {
  Serial.print(F("P m=")); Serial.print(tn.cpmm, 4);
  Serial.print(F(" d=")); Serial.print(tn.cpdeg, 4);
  Serial.print(F(" e=")); Serial.print(tn.turnEarly, 2);
  Serial.print(F(" p=")); Serial.print(tn.minPwm);
  Serial.print(F(" l=")); Serial.print(tn.trimL);
  Serial.print(F(" r=")); Serial.print(tn.trimR);
  Serial.print(F(" k=")); Serial.println(tn.encK);
}

// Lệnh (1 dòng, kết thúc '\n'), mọi phản hồi kết thúc bằng dòng "OK":
//  S                 : đọc cảm biến + encoder
//  M pl pr ms        : chạy động cơ hở vòng (kê bánh lên!), báo số xung
//  T deg             : quay tại chỗ (+ trái / - phải)
//  D mm pwm          : đi thẳng mm rồi dừng
//  W pwm deg         : quay chậm, ghi log từng chu kỳ (để tự tìm COUNTS_PER_DEG)
//  C                 : hiệu chuẩn cảm biến (như DIP 7)
//  B 0|1             : o xuat phat goc duoi-TRAI (0) / duoi-PHAI (1), luu EEPROM
//  P / P k v         : xem / đặt tham số (m=cpmm d=cpdeg e=early p=minpwm l=trimL r=trimR)
char cmdBuf[40];
uint8_t cmdLen = 0;

void cmdMotor(int pl, int pr, int ms) {
  ms = constrain(ms, 0, 3000);
  long l0 = readEncL(), r0 = readEncR();
  setMotors(pl, pr);
  delay(ms / 2);
  long lh = readEncL(), rh2 = readEncR();
  delay(ms - ms / 2);
  long l1 = readEncL(), r1 = readEncR();
  brake();
  delay(400);
  long l2 = readEncL(), r2 = readEncR();
  Serial.print(F("M ")); Serial.print(l1 - l0); Serial.print(' '); Serial.print(r1 - r0);
  Serial.print(' '); Serial.print(l1 - lh); Serial.print(' '); Serial.print(r1 - rh2);
  Serial.print(' '); Serial.print(l2 - l1); Serial.print(' '); Serial.println(r2 - r1);
}

// G mm pwm: chạy thẳng liên tục (giữ hướng bằng encoder, KHÔNG bám tường), log mỗi 2 tick:
// "g pos_mm dL-dR F1 F2 L R". Dừng khi đủ quãng, F1+F2 > 300, nút bấm hoặc kẹt.
void cmdStraightLog(int mm, int pwm) {
  long l0 = readEncL(), r0 = readEncR();
  long target = (long)(mm * COUNTS_PER_MM);
  lastTick = micros(); stallCnt = 0; stallRef = readEncTotal();
  uint8_t k = 0;
  while (true) {
    waitTick(); readSensors();
    if (abortReq() || stallCheck()) break;
    long dl = readEncL() - l0, dr = readEncR() - r0;
    if ((dl + dr) / 2 >= target || sF > 300) break;
    int c = constrain((int)((dl - dr * tn.encK / 1000) * KP_HEADING), -25, 25);
    setMotors((long)(pwm - c) * tn.trimL / 100, (long)(pwm + c) * tn.trimR / 100);
    if (++k & 1) continue;
    Serial.print('g'); Serial.print(' '); Serial.print((dl + dr) * 0.5f / COUNTS_PER_MM, 1);
    Serial.print(' '); Serial.print(dl - dr); Serial.print(' '); Serial.print(sF1); Serial.print(' '); Serial.print(sF2);
    Serial.print(' '); Serial.print(sL); Serial.print(' '); Serial.println(sR);
  }
  brake();
}

void cmdSpinLog(int pwm, int deg) {
  int s = deg > 0 ? 1 : -1;
  long l0 = readEncL(), r0 = readEncR();
  float target = abs(deg) * COUNTS_PER_DEG;
  lastTick = micros();
  while (true) {
    waitTick();
    readSensors();
    if (abortReq()) break;
    long dl = labs(readEncL() - l0), dr = labs(readEncR() - r0);
    if ((dl + dr) * 0.5f >= target) break;
    int bal = constrain((int)((dl - dr) * TURN_BAL_K), -20, 20);
    setMotors(-s * (pwm - bal), s * (pwm + bal));
    Serial.print('w'); Serial.print(' '); Serial.print(dl); Serial.print(' '); Serial.print(dr);
    Serial.print(' '); Serial.print(sF1); Serial.print(' '); Serial.print(sF2);
    Serial.print(' '); Serial.print(sL); Serial.print(' '); Serial.println(sR);
  }
  brake();
}

void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') { if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = ch; continue; }
    cmdBuf[cmdLen] = 0; cmdLen = 0;
    char *tok = strtok(cmdBuf, " ");
    if (!tok) continue;
    char c = toupper(tok[0]);
    char *a1 = strtok(NULL, " "), *a2 = strtok(NULL, " "), *a3 = strtok(NULL, " ");
    lastTick = micros();
    switch (c) {
      case 'S': readSensors(); printSensorsLine(); break;
      case 'M': if (a1 && a2 && a3) cmdMotor(atoi(a1), atoi(a2), atoi(a3)); break;
      case 'T': if (a1) { long l0 = readEncL(), r0 = readEncR(); uint8_t r = turnInPlace(atoi(a1));
                  Serial.print(F("T ")); Serial.print(r); Serial.print(' '); Serial.print(readEncL() - l0);
                  Serial.print(' '); Serial.println(readEncR() - r0); } break;
      case 'D': if (a1 && a2) { resetSegment(); uint8_t r = driveTo(atof(a1), atoi(a2), 0, true); delay(300);
                  Serial.print(F("D ")); Serial.print(r); Serial.print(' '); Serial.print(segPosMM());
                  Serial.print(' '); Serial.print(readEncL() - segL0); Serial.print(' '); Serial.println(readEncR() - segR0); } break;
      case 'W': if (a1 && a2) cmdSpinLog(atoi(a1), atoi(a2)); break;
      case 'B': if (a1) {   // B 0 = xuat phat goc duoi-trai, B 1 = goc duoi-phai (xoa map cu)
          uint8_t v = atoi(a1) ? 1 : 0; eeUpdate(EE_START_ADDR, v); eeCommit();
          startX = v ? MAZE_SIZE - 1 : 0; mazeInit(); saveMap(); }
        Serial.print(F("B=")); Serial.println(startX ? 1 : 0); break;
      case 'V': dbgDrive = a1 && atoi(a1); Serial.print(F("V=")); Serial.println(dbgDrive); break;
      case 'G': if (a1 && a2) cmdStraightLog(atoi(a1), atoi(a2)); break;
      case 'C': modeCalibrate(); break;
      case 'Q': if (a1 && a2 && a3) {   // đặt thẳng mốc hiệu chuẩn: Q lc rc fc
        int lc = atoi(a1), rc = atoi(a2), fc = atoi(a3);
        if (lc > 3 && rc > 3 && fc > 3) {
          Calib cal = {EE_CAL_MAGIC, (int16_t)lc, (int16_t)rc, (int16_t)fc};
          EEPROM.put(EE_CAL_ADDR, cal); eeCommit(); applyCalib(lc, rc, fc); calibrated = true;
        }
        Serial.print(F("Q: L>")); Serial.print(sideThL); Serial.print(F(" R>")); Serial.print(sideThR);
        Serial.print(F(" truoc>")); Serial.print(frontWallTh); Serial.print(F(" phanh>")); Serial.println(frontStopTh);
      } break;
      case 'K': {  // hiệu chuẩn RIÊNG cảm biến cạnh: xe giữa ô trong HÀNH LANG (tường 2 bên)
        long a = 0, b = 0;
        for (int i = 0; i < 64; i++) { readSensors(); a += sL; b += sR; delay(5); }
        int lc = a / 64, rc = b / 64;
        if (lc < 4 || rc < 4) { Serial.println(F("LOI: tin hieu canh qua yeu, KHONG luu")); break; }
        int fc = calibrated ? (int)frontCenter : 50;
        Calib cal = {EE_CAL_MAGIC, (int16_t)lc, (int16_t)rc, (int16_t)fc};
        EEPROM.put(EE_CAL_ADDR, cal); eeCommit();
        applyCalib(lc, rc, fc); calibrated = true;
        Serial.print(F("K: canh L=")); Serial.print(lc); Serial.print(F(" R=")); Serial.print(rc);
        Serial.print(F(" -> nguong L>")); Serial.print(sideThL); Serial.print(F(" R>")); Serial.println(sideThR);
      } break;
      case 'X': brake(); break;
      case 'A': {  // in bản đồ + độ dài đường đã biết / tối ưu có thể
        printMap();
        flood(true, true);  uint8_t kn = dist[startX];
        flood(true, false); uint8_t be = dist[startX];
        Serial.print(F("start=")); Serial.print(startX);
        Serial.print(F(" duong da biet=")); Serial.print(kn);
        Serial.print(F(" toi uu co the=")); Serial.println(be);
      } break;
      case 'Z': if (a1 && a2) {   // Z seed extra: thử A* trên mê cung giả lập
        genTestMaze(atoi(a1), atoi(a2));
        unsigned long t0 = millis(); uint16_t cost = 0, n = astarPlan(cost); unsigned long t1 = millis();
        Serial.print(F("Z ")); Serial.print(a1); Serial.print(' '); Serial.print(cost);
        Serial.print(' '); Serial.print(n); Serial.print(F(" ms=")); Serial.println(t1 - t0);
        loadMap(); } break;
      case 'J': readStill(); { float a = frontAngle(); Serial.print(F("goc truoc=")); Serial.println(a, 1); } squareToFront(); break;
      case 'H': if (a1) {   // H n: chạy n ô kiểu dừng từng ô (như lúc dò), in L R F + lệch encoder mỗi lần dừng
        resetSegment();
        for (int i = 0; i < atoi(a1); i++) {
          if (i) nextCellSegment();
          uint8_t r = driveTo(CELL_MM, SEARCH_PWM, 0, true);
          readStill();
          Serial.print(F("h ")); Serial.print(i + 1); Serial.print(' '); Serial.print(avg3(hL)); Serial.print(' ');
          Serial.print(avg3(hR)); Serial.print(' '); Serial.print(avg3(hF)); Serial.print(' ');
          Serial.print((readEncL() - segL0) - (readEncR() - segR0) * tn.encK / 1000 - headRef); Serial.print(' ');
          Serial.println(segPosMM(), 1);
          if (r != MV_OK) break;
        }
      } break;
      case 'R': {  // xem trước đường A* sẽ chạy (không chạy)
        uint16_t cost = 0, n = astarPlan(cost);
        if (n) printPlan(n, cost); else Serial.println(F("A*: chua co duong da biet"));
      } break;
      case 'P':
        if (a1 && a2) {
          float v = atof(a2);
          switch (a1[0]) {
            case 'm': if (v > 1 && v < 50) tn.cpmm = v; break;
            case 'd': if (v > 0.5f && v < 20) tn.cpdeg = v; break;
            case 'e': if (v >= 0 && v < 30) tn.turnEarly = v; break;
            case 'p': if (v >= 0 && v < 150) tn.minPwm = (int)v; break;
            case 'l': if (v >= 70 && v <= 130) tn.trimL = (int)v; break;
            case 'r': if (v >= 70 && v <= 130) tn.trimR = (int)v; break;
            case 'k': if (v >= 900 && v <= 1100) tn.encK = (int)v; break;
          }
          saveTune();
        }
        printTune();
        break;
    }
    brake();
    Serial.println(F("OK"));
  }
}

/*************************** SETUP / LOOP *************************************/
void setup() {
  Serial.begin(115200);
  pinMode(LEFT_DIR, OUTPUT);  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(EMIT_LF, OUTPUT);   pinMode(EMIT_R, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(EMIT_LF, LOW); digitalWrite(EMIT_R, LOW);
  brake();
  pinMode(ENC_LEFT, INPUT_PULLUP);
  pinMode(ENC_RIGHT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT), isrR, RISING);
#if defined(ARDUINO_ARCH_AVR)
  ADCSRA = (ADCSRA & 0xF8) | 0x05;     // ADC prescaler 32 -> đọc cảm biến nhanh x4
#elif defined(ARDUINO_ARCH_ESP32)
  analogReadResolution(10);
  EEPROM.begin(EE_SIZE);
#endif
  loadCalib();
  loadTune();
  startX = EEPROM.read(EE_START_ADDR) == 1 ? MAZE_SIZE - 1 : 0;
  loadMap();
  printMenu();
}

void loop() {
  // Chờ bấm nút (đèn nháy chậm)
  while (!buttonDown()) {
    handleSerial();
    digitalWrite(LED_PIN, (millis() / 500) & 1);
    delay(10);
  }
  digitalWrite(LED_PIN, HIGH);
  delay(30);
  while (buttonDown()) delay(10);
  delay(30);
  int adc = readFuncAdc();
  int mode = dipMode(adc);
  Serial.print(F("A6=")); Serial.print(adc);
  Serial.print(F(" -> che do ")); Serial.println(mode);
  digitalWrite(LED_PIN, LOW);
  delay(200);
  blink(mode + 1, 120);                // nháy (mode+1) lần để xác nhận
  delay(700);                          // thời gian rút tay ra
  lastTick = micros();

  switch (mode) {
    case 0: runCompetition(false, RUN_PWM_FAST); break;
    case 1: mazeInit(); saveMap(); mapLoaded = true; runCompetition(true, RUN_PWM_FAST); break;
    case 2: runCompetition(false, RUN_PWM_SAFE); break;
    case 3: modeMonitor(); break;
    case 4: modeTestStraight(); break;
    case 5: modeTestTurns(); break;
    case 6: printMap(); break;
    case 7: modeCalibrate(); break;
  }
  brake();
  digitalWrite(EMIT_LF, LOW);
  digitalWrite(EMIT_R, LOW);
  printMenu();
}
