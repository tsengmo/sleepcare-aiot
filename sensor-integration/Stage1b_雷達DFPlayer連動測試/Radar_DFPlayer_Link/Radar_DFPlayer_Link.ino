/*
  SleepCare AIoT - 雷達與 DFPlayer 連動測試（第 1 階段與第 2 階段之間）
  ------------------------------------------------------------
  目的：驗證 R60ABD1 與 DFPlayer Mini 可在同一塊 ESP32 上同時工作，
        並以雷達資料即時控制音訊。

  連動規則：
    1. 呼吸率 → 音量：呼吸率越快音量越大，越慢音量越小
       （BREATH_MIN~BREATH_MAX 線性對應 VOL_MIN~VOL_MAX，並限制在 VOL_MAX 以下）
    2. 動作狀態 → 播放／暫停：活動(2) → 播放；靜止(1) → 暫停
       （無人(0) 預設視同暫停，可由 NONE_AS_PAUSE 調整）

  防抖與平滑（避免音量忽大忽小、頻繁暫停）：
    - 呼吸率先做指數平滑，音量每 VOL_STEP_MS 只移動 1 格
    - 動作狀態需維持 MOTION_DEBOUNCE_MS 才會切換播放／暫停

  接線（與第 1 階段相同）：
    R60ABD1 TX -> GPIO25   R60ABD1 RX -> GPIO26   R60ABD1 5V / GND
    DFPlayer TX -> GPIO16  DFPlayer RX -> 1kΩ -> GPIO17   VCC 5V / GND
    喇叭接 SPK_1 / SPK_2，microSD 內放 0001.mp3

  函式庫：DFRobotDFPlayerMini
  序列埠（115200）指令：
    a 切換自動／手動   p 播放   u 暫停   + - 手動音量（手動模式）
    v 切換逐幀顯示     i 狀態   ? 說明
*/

#include <Arduino.h>
#include <DFRobotDFPlayerMini.h>
#include <math.h>

// ---------- 腳位 ----------
#define RADAR_RX_PIN 25
#define RADAR_TX_PIN 26
#define RADAR_BAUD   115200
#define DF_RX_PIN    16
#define DF_TX_PIN    17

// ---------- 連動參數（可依實測調整）----------
#define BREATH_MIN          10      // 呼吸率下限（次/分）→ 對應 VOL_MIN
#define BREATH_MAX          25      // 呼吸率上限（次/分）→ 對應 VOL_MAX
#define VOL_MIN             5       // 最小音量
#define VOL_MAX             25      // 最大音量（硬上限，DFPlayer 最大為 30）
#define BREATH_EMA_ALPHA    0.3f    // 呼吸率平滑係數（0~1，越小越平滑）
#define VOL_STEP_MS         400UL   // 音量每次移動 1 格的最短間隔
#define MOTION_DEBOUNCE_MS  2000UL  // 動作狀態需維持多久才切換播放／暫停
#define NONE_AS_PAUSE       true    // 無人時是否視同暫停
#define BREATH_STALE_MS     10000UL // 超過此時間沒有呼吸資料 → 保持目前音量
#define RADAR_ALIVE_MS      5000UL
#define TRACK_NO            1       // 播放的曲目編號（0001.mp3）

#define FRAME_H1 0x53
#define FRAME_H2 0x59
#define FRAME_T1 0x54
#define FRAME_T2 0x43
#define MAX_DATA_LEN 64

HardwareSerial radarSerial(1);
HardwareSerial dfSerial(2);
DFRobotDFPlayerMini myDFPlayer;

// ---------- 狀態 ----------
int      motion = -1;               // 0 無人, 1 靜止, 2 活動, -1 未知
uint32_t tMotionChange = 0;
int      breathRaw = -1;
float    breathEma = NAN;
uint32_t tBreath = 0;
int      volCur = VOL_MIN, volTarget = VOL_MIN;
uint32_t tVolStep = 0, lastFrameMs = 0, lastStatusMs = 0;
bool     playing = false, everPlayed = false, autoMode = true, showFrames = false;
bool     everFrame = false;
uint32_t okFrames = 0, sumErrors = 0;

// ---------- 解析狀態機 ----------
enum ParseState { S_H1, S_H2, S_CTRL, S_CMD, S_LENH, S_LENL, S_DATA, S_SUM, S_T1, S_T2 };
ParseState st = S_H1;
uint8_t  fCtrl, fCmd, fSum, runSum;
uint16_t fLen, fIdx;
uint8_t  fData[MAX_DATA_LEN];

// ---------- 函式宣告 ----------
bool initDFPlayer();
void pumpRadar();
void waitMs(uint32_t ms);
void sendFrame(uint8_t ctrl, uint8_t cmd, uint8_t data);
void feedByte(uint8_t b);
void applyFrame(uint8_t ctrl, uint8_t cmd, const uint8_t* d, uint16_t len);
void computeVolumeTarget();
void updateVolume(uint32_t now);
void updatePlayback(uint32_t now);
void startPlayback();
void pausePlayback();
void setVolumeNow(int v);
void handleDf(uint8_t type, int value);
void printStatus();
void printMenu();

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println(F("# === 雷達 + DFPlayer 連動測試 ==="));

  radarSerial.setRxBufferSize(1024);     // DFPlayer 指令可能阻塞數百毫秒，加大接收緩衝
  radarSerial.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  dfSerial.begin(9600, SERIAL_8N1, DF_RX_PIN, DF_TX_PIN);

  while (!initDFPlayer()) {
    Serial.println(F("# [錯誤] 無法連接 DFPlayer：檢查 TX/RX、SD 卡(FAT32)、5V 與共地。3 秒後重試"));
    delay(3000);
  }
  Serial.println(F("# [OK] DFPlayer 初始化成功"));
  setVolumeNow(VOL_MIN);

  // 啟用雷達的人體存在（動作狀態）與呼吸功能，並查詢目前動作狀態
  sendFrame(0x80, 0x00, 0x01); waitMs(80);
  sendFrame(0x81, 0x00, 0x01); waitMs(80);
  sendFrame(0x80, 0x82, 0x0F); waitMs(80);

  lastFrameMs = lastStatusMs = millis();
  printMenu();
}

bool initDFPlayer() {
  if (!myDFPlayer.begin(dfSerial, true, true)) return false;
  myDFPlayer.setTimeOut(500);
  myDFPlayer.outputDevice(DFPLAYER_DEVICE_SD);
  myDFPlayer.EQ(DFPLAYER_EQ_NORMAL);
  return true;
}

void loop() {
  pumpRadar();
  uint32_t now = millis();

  // 手動指令
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;
    switch (c) {
      case 'a':
        autoMode = !autoMode;
        Serial.printf("# 模式 = %s\n", autoMode ? "自動（雷達連動）" : "手動");
        break;
      case 'p': startPlayback(); Serial.println(F("# 手動：播放")); break;
      case 'u': pausePlayback(); Serial.println(F("# 手動：暫停")); break;
      case '+': if (!autoMode) setVolumeNow(volCur + 1); else Serial.println(F("# 自動模式下音量由呼吸率控制，輸入 a 切換手動")); break;
      case '-': if (!autoMode) setVolumeNow(volCur - 1); else Serial.println(F("# 自動模式下音量由呼吸率控制，輸入 a 切換手動")); break;
      case 'v': showFrames = !showFrames; Serial.printf("# 逐幀顯示 = %s\n", showFrames ? "開" : "關"); break;
      case 'i': printStatus(); break;
      case '?': printMenu(); break;
      default:  Serial.printf("# 未知指令 '%c'\n", c);
    }
  }

  if (autoMode) {
    updatePlayback(now);
    updateVolume(now);
  }

  // DFPlayer 事件
  if (myDFPlayer.available()) handleDf(myDFPlayer.readType(), myDFPlayer.read());

  // 狀態列與雷達斷線警告
  if (now - lastStatusMs >= 2000UL) {
    lastStatusMs = now;
    printStatus();
    if (!everFrame || now - lastFrameMs > RADAR_ALIVE_MS) {
      Serial.println(F("# [警告] 超過 5 秒沒有雷達資料：檢查雷達 TX/RX 交叉、5V 與共地"));
    }
  }
}

// ======================= 連動邏輯 =======================
// 呼吸率 → 目標音量（線性對應並限幅）
void computeVolumeTarget() {
  float t = (breathEma - BREATH_MIN) / (float)(BREATH_MAX - BREATH_MIN);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  int v = VOL_MIN + (int)lroundf(t * (VOL_MAX - VOL_MIN));
  if (v > VOL_MAX) v = VOL_MAX;
  if (v < 0) v = 0;
  volTarget = v;
}

// 音量每次只移動 1 格，避免突然變大聲
void updateVolume(uint32_t now) {
  if (volCur == volTarget) return;
  if (now - tVolStep < VOL_STEP_MS) return;
  tVolStep = now;
  setVolumeNow(volCur + (volTarget > volCur ? 1 : -1));
}

// 動作狀態 → 播放／暫停（需維持 MOTION_DEBOUNCE_MS）
void updatePlayback(uint32_t now) {
  if (motion < 0) return;
  bool wantPlay = (motion == 2) || (motion == 0 && !NONE_AS_PAUSE);
  if (wantPlay == playing) return;
  if (now - tMotionChange < MOTION_DEBOUNCE_MS) return;
  if (wantPlay) { startPlayback(); Serial.println(F("# [連動] 活動 → 播放")); }
  else          { pausePlayback(); Serial.println(F("# [連動] 靜止／無人 → 暫停")); }
}

void startPlayback() {
  if (!everPlayed) { myDFPlayer.play(TRACK_NO); everPlayed = true; }
  else myDFPlayer.start();
  playing = true;
}

void pausePlayback() {
  myDFPlayer.pause();
  playing = false;
}

void setVolumeNow(int v) {
  if (v < 0) v = 0;
  if (v > VOL_MAX) v = VOL_MAX;
  volCur = v;
  myDFPlayer.volume(volCur);
}

void handleDf(uint8_t type, int value) {
  switch (type) {
    case DFPlayerPlayFinished:
      Serial.printf("# [DF] 第 %d 首播完\n", value);
      if (playing) myDFPlayer.play(TRACK_NO);   // 播放中則重複播放
      break;
    case DFPlayerError:
      Serial.printf("# [DF 錯誤] 代碼 %d（6=找不到曲目 0001.mp3，1=找不到 SD 卡）\n", value);
      break;
    default: break;
  }
}

// ======================= 雷達 =======================
void pumpRadar() {
  while (radarSerial.available()) feedByte(radarSerial.read());
}

void waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { pumpRadar(); delay(1); }
}

void sendFrame(uint8_t ctrl, uint8_t cmd, uint8_t data) {
  uint8_t f[10] = { FRAME_H1, FRAME_H2, ctrl, cmd, 0x00, 0x01, data, 0, FRAME_T1, FRAME_T2 };
  uint8_t sum = 0;
  for (int i = 0; i < 7; i++) sum += f[i];
  f[7] = sum;
  radarSerial.write(f, sizeof(f));
}

void feedByte(uint8_t b) {
  switch (st) {
    case S_H1: if (b == FRAME_H1) { runSum = b; st = S_H2; } break;
    case S_H2:
      if (b == FRAME_H2) { runSum += b; st = S_CTRL; }
      else st = (b == FRAME_H1) ? S_H2 : S_H1;
      break;
    case S_CTRL: fCtrl = b; runSum += b; st = S_CMD;  break;
    case S_CMD:  fCmd  = b; runSum += b; st = S_LENH; break;
    case S_LENH: fLen = (uint16_t)b << 8; runSum += b; st = S_LENL; break;
    case S_LENL:
      fLen |= b; runSum += b; fIdx = 0;
      if (fLen > MAX_DATA_LEN) st = S_H1;
      else st = (fLen == 0) ? S_SUM : S_DATA;
      break;
    case S_DATA:
      fData[fIdx++] = b; runSum += b;
      if (fIdx >= fLen) st = S_SUM;
      break;
    case S_SUM: fSum = b; st = S_T1; break;
    case S_T1: st = (b == FRAME_T1) ? S_T2 : S_H1; break;
    case S_T2:
      if (b == FRAME_T2) {
        if (fSum == runSum) {
          okFrames++; everFrame = true; lastFrameMs = millis();
          if (showFrames) {
            Serial.printf("# [%02X/%02X] len=%u data=", fCtrl, fCmd, fLen);
            for (uint16_t i = 0; i < fLen; i++) Serial.printf("%02X ", fData[i]);
            Serial.println();
          }
          applyFrame(fCtrl, fCmd, fData, fLen);
        } else sumErrors++;
      }
      st = S_H1;
      break;
  }
}

void applyFrame(uint8_t ctrl, uint8_t cmd, const uint8_t* d, uint16_t len) {
  if (len == 0) return;
  uint32_t now = millis();

  // 0x80/0x02 動作狀態（查詢回覆為 0x82）：0 無人, 1 靜止, 2 活動
  if (ctrl == 0x80 && (cmd == 0x02 || cmd == 0x82)) {
    if (d[0] != motion) {
      motion = d[0];
      tMotionChange = now;
      Serial.printf("# [雷達] 動作狀態 = %d (%s)\n", motion, motion == 2 ? "活動" : motion == 1 ? "靜止" : "無人");
    }
  }
  // 0x81/0x02 呼吸率（約每 3 秒）：1~35 次/分才採用
  else if (ctrl == 0x81 && cmd == 0x02) {
    int v = d[0];
    if (v >= 1 && v <= 35) {
      breathRaw = v;
      breathEma = isnan(breathEma) ? (float)v : BREATH_EMA_ALPHA * v + (1.0f - BREATH_EMA_ALPHA) * breathEma;
      tBreath = now;
      computeVolumeTarget();
    }
  }
}

// ======================= 顯示 =======================
void printStatus() {
  uint32_t now = millis();
  bool breathFresh = tBreath != 0 && (now - tBreath) < BREATH_STALE_MS;
  Serial.printf("# [%s] 呼吸:%d(平滑%.1f%s) 動作:%s 播放:%s 音量:%d→%d | 有效幀=%lu 檢查碼錯=%lu\n",
                autoMode ? "自動" : "手動",
                breathRaw, isnan(breathEma) ? 0.0f : breathEma, breathFresh ? "" : ",過期",
                motion == 2 ? "活動" : motion == 1 ? "靜止" : motion == 0 ? "無人" : "?",
                playing ? "播放中" : "暫停",
                volCur, volTarget,
                (unsigned long)okFrames, (unsigned long)sumErrors);
}

void printMenu() {
  Serial.println(F("# ========== 指令 =========="));
  Serial.println(F("# a 自動/手動  p 播放  u 暫停  + - 手動音量  v 逐幀  i 狀態  ? 說明"));
  Serial.printf("# 呼吸率 %d~%d → 音量 %d~%d；活動→播放，靜止→暫停（防抖 %lu ms）\n",
                BREATH_MIN, BREATH_MAX, VOL_MIN, VOL_MAX, (unsigned long)MOTION_DEBOUNCE_MS);
  Serial.println(F("# =========================="));
}
