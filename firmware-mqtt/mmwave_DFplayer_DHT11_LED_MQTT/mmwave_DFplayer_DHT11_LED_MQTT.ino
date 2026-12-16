/*
  SleepCare AIoT - 雷達 + DFPlayer + DHT11 + LED 整合測試（MQTT 版）
  ------------------------------------------------------------
  與原版 mmwave_DFplayer_DHT11_LED.ino 連動邏輯完全相同，
  差別只多 Wi-Fi + MQTT：每 2 秒把狀態 JSON 發布到
  broker.emqx.io:1883 的 stage2/sleepcare/room01，
  供儀表板 https://tsengmo.github.io/stage2-sensor-integration/ 即時顯示。
  使用前把下方 WIFI_SSID / WIFI_PASS 換成自己的 Wi-Fi 再燒錄。
  Wi-Fi / MQTT 連不上不會卡住主迴圈，連動照常運作、背景重連。
  連動規則：
    1. 呼吸率 → 音量控制
    2. 動作狀態 → 播放／暫停，同步 控制 LED 燈泡 (活動 → 點亮，靜止/無人 → 關閉)
    3. 背景定時讀取 DHT11 溫濕度
*/

#include <Arduino.h>
#include <DFRobotDFPlayerMini.h>
#include <DHT.h>
#include <math.h>
#include <WiFi.h>
#include <PubSubClient.h>

// ---------- Wi-Fi / MQTT 設定（燒錄前換成自己的 Wi-Fi） ----------
const char* WIFI_SSID   = "YOUR_WIFI_SSID";
const char* WIFI_PASS   = "YOUR_WIFI_PASSWORD";
const char* MQTT_BROKER = "broker.emqx.io";
const int   MQTT_PORT   = 1883;
const char* MQTT_TOPIC  = "stage2/sleepcare/room01";
const char* MQTT_CLIENT = "stage2-sleepcare-room01";

WiFiClient   netClient;
PubSubClient mqtt(netClient);
uint32_t tNetRetry = 0;

// ---------- 腳位設定 ----------
#define RADAR_RX_PIN 25
#define RADAR_TX_PIN 26
#define RADAR_BAUD   115200
#define DF_RX_PIN    16
#define DF_TX_PIN    17

#define DHTPIN       4       // DHT11 DATA 接至 GPIO 4
#define DHTTYPE      DHT11   

#define LED_PIN      5       // LED 燈泡控制腳位接至 GPIO 5

// ---------- 連動參數 ----------
#define BREATH_MIN          10      
#define BREATH_MAX          25      
#define VOL_MIN             5       
#define VOL_MAX             25      
#define BREATH_EMA_ALPHA    0.3f    
#define VOL_STEP_MS         400UL   
#define MOTION_DEBOUNCE_MS  2000UL  
#define NONE_AS_PAUSE       true    
#define BREATH_STALE_MS     10000UL 
#define RADAR_ALIVE_MS      5000UL
#define TRACK_NO            1       

#define FRAME_H1 0x53
#define FRAME_H2 0x59
#define FRAME_T1 0x54
#define FRAME_T2 0x43
#define MAX_DATA_LEN 64

HardwareSerial radarSerial(1);
HardwareSerial dfSerial(2);
DFRobotDFPlayerMini myDFPlayer;
DHT dht(DHTPIN, DHTTYPE);

// ---------- 狀態變數 ----------
int      motion = -1;               
uint32_t tMotionChange = 0;
int      breathRaw = -1;
float    breathEma = NAN;
uint32_t tBreath = 0;
int      volCur = VOL_MIN, volTarget = VOL_MIN;
uint32_t tVolStep = 0, lastFrameMs = 0, lastStatusMs = 0;
bool     playing = false, everPlayed = false, autoMode = true, showFrames = false;
bool     everFrame = false;
uint32_t okFrames = 0, sumErrors = 0;

// DHT11 溫濕度變數
float    temperature = 0.0;
float    humidity = 0.0;
uint32_t tDhtRead = 0;
const uint32_t DHT_INTERVAL = 2000UL;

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
void updatePlaybackAndLed(uint32_t now);
void startPlayback();
void pausePlayback();
void setVolumeNow(int v);
void handleDf(uint8_t type, int value);
void readEnvironment(uint32_t now);
void printStatus();
void printMenu();
void serviceNetwork(uint32_t now);
void publishStatus();

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println(F("# === 雷達 + DFPlayer + DHT11 + LED 整合測試 ==="));

  // 初始化 LED 腳位
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW); // 預設關閉

  radarSerial.setRxBufferSize(1024);     
  radarSerial.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  dfSerial.begin(9600, SERIAL_8N1, DF_RX_PIN, DF_TX_PIN);

  dht.begin();

  while (!initDFPlayer()) {
    Serial.println(F("# [錯誤] 無法連接 DFPlayer：檢查 TX/RX、SD 卡(FAT32)、5V 與共地。3 秒後重試"));
    delay(3000);
  }
  Serial.println(F("# [OK] DFPlayer 初始化成功"));
  setVolumeNow(VOL_MIN);

  // 啟用雷達人體存在與呼吸功能
  sendFrame(0x80, 0x00, 0x01); waitMs(80);
  sendFrame(0x81, 0x00, 0x01); waitMs(80);
  sendFrame(0x80, 0x82, 0x0F); waitMs(80);

  // Wi-Fi 非阻塞啟動：連不上也不等，serviceNetwork() 背景重連
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  Serial.println(F("# Wi-Fi 連線中（背景），MQTT topic = stage2/sleepcare/room01"));

  lastFrameMs = lastStatusMs = tDhtRead = millis();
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

  serviceNetwork(now);
  readEnvironment(now);

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;
    switch (c) {
      case 'a':
        autoMode = !autoMode;
        Serial.printf("# 模式 = %s\n", autoMode ? "自動（雷達連動）" : "手動");
        break;
      case 'p': 
        startPlayback(); 
        digitalWrite(LED_PIN, HIGH); // 手動播放同步點亮 LED
        Serial.println(F("# 手動：播放並點亮 LED")); 
        break;
      case 'u': 
        pausePlayback(); 
        digitalWrite(LED_PIN, LOW);  // 手動暫停同步關閉 LED
        Serial.println(F("# 手動：暫停並關閉 LED")); 
        break;
      case '+': if (!autoMode) setVolumeNow(volCur + 1); else Serial.println(F("# 自動模式下音量由呼吸率控制")); break;
      case '-': if (!autoMode) setVolumeNow(volCur - 1); else Serial.println(F("# 自動模式下音量由呼吸率控制")); break;
      case 'v': showFrames = !showFrames; Serial.printf("# 逐幀顯示 = %s\n", showFrames ? "開" : "關"); break;
      case 'i': printStatus(); break;
      case '?': printMenu(); break;
      default:  Serial.printf("# 未知指令 '%c'\n", c);
    }
  }

  if (autoMode) {
    updatePlaybackAndLed(now);
    updateVolume(now);
  }

  if (myDFPlayer.available()) handleDf(myDFPlayer.readType(), myDFPlayer.read());

  if (now - lastStatusMs >= 2000UL) {
    lastStatusMs = now;
    printStatus();
    publishStatus();
    if (!everFrame || now - lastFrameMs > RADAR_ALIVE_MS) {
      Serial.println(F("# [警告] 超過 5 秒沒有雷達資料：檢查雷達 TX/RX、5V 與共地"));
    }
  }
}

// ======================= 溫濕度讀取 =======================
void readEnvironment(uint32_t now) {
  if (now - tDhtRead < DHT_INTERVAL) return;
  tDhtRead = now;

  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if (!isnan(h)) humidity = h;
  if (!isnan(t)) temperature = t;
}

// ======================= 連動邏輯 =======================
void computeVolumeTarget() {
  float t = (breathEma - BREATH_MIN) / (float)(BREATH_MAX - BREATH_MIN);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  int v = VOL_MIN + (int)lroundf(t * (VOL_MAX - VOL_MIN));
  if (v > VOL_MAX) v = VOL_MAX;
  if (v < 0) v = 0;
  volTarget = v;
}

void updateVolume(uint32_t now) {
  if (volCur == volTarget) return;
  if (now - tVolStep < VOL_STEP_MS) return;
  tVolStep = now;
  setVolumeNow(volCur + (volTarget > volCur ? 1 : -1));
}

// 動作狀態 → 播放／暫停與 LED 點亮／熄滅（具備防抖機制）
void updatePlaybackAndLed(uint32_t now) {
  if (motion < 0) return;
  bool wantPlay = (motion == 2) || (motion == 0 && !NONE_AS_PAUSE);
  if (wantPlay == playing) return;
  if (now - tMotionChange < MOTION_DEBOUNCE_MS) return;
  
  if (wantPlay) { 
    startPlayback(); 
    digitalWrite(LED_PIN, HIGH); // 活動 → 點亮 LED
    Serial.println(F("# [連動] 活動 → 播放，點亮 LED")); 
  } else {          
    pausePlayback(); 
    digitalWrite(LED_PIN, LOW);  // 靜止／無人 → 關閉 LED
    Serial.println(F("# [連動] 靜止／無人 → 暫停，關閉 LED")); 
  }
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
      if (playing) myDFPlayer.play(TRACK_NO);   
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

  if (ctrl == 0x80 && (cmd == 0x02 || cmd == 0x82)) {
    if (d[0] != motion) {
      motion = d[0];
      tMotionChange = now;
      Serial.printf("# [雷達] 動作狀態 = %d (%s)\n", motion, motion == 2 ? "活動" : motion == 1 ? "靜止" : "無人");
    }
  }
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
  Serial.printf("# [%s] 溫濕度:%.1f°C/%.1f%% | 呼吸:%d(平滑%.1f%s) 動作:%s 播放:%s LED:%s 音量:%d→%d\n",
                autoMode ? "自動" : "手動",
                temperature, humidity,
                breathRaw, isnan(breathEma) ? 0.0f : breathEma, breathFresh ? "" : ",過期",
                motion == 2 ? "活動" : motion == 1 ? "靜止" : motion == 0 ? "無人" : "?",
                playing ? "播放中" : "暫停",
                digitalRead(LED_PIN) ? "亮" : "滅",
                volCur, volTarget);
}

void printMenu() {
  Serial.println(F("# ========== 指令 =========="));
  Serial.println(F("# a 自動/手動  p 播放  u 暫停  + - 手動音量  v 逐幀  i 狀態  ? 說明"));
  Serial.printf("# 呼吸率 %d~%d → 音量 %d~%d；活動→播放/開燈，靜止→暫停/關燈（防抖 %lu ms）\n",
                BREATH_MIN, BREATH_MAX, VOL_MIN, VOL_MAX, (unsigned long)MOTION_DEBOUNCE_MS);
  Serial.println(F("# =========================="));
}

// ======================= Wi-Fi / MQTT（非阻塞） =======================
// 連不上只在背景每 5 秒重試一次，絕不 delay 卡住雷達/連動主迴圈。
void serviceNetwork(uint32_t now) {
  if (WiFi.status() != WL_CONNECTED) {
    if (now - tNetRetry >= 5000UL) {
      tNetRetry = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }
  if (!mqtt.connected()) {
    if (now - tNetRetry >= 5000UL) {
      tNetRetry = now;
      if (mqtt.connect(MQTT_CLIENT)) {
        Serial.println(F("# [OK] MQTT 已連線"));
      }
    }
    return;
  }
  mqtt.loop();
}

void publishStatus() {
  if (!mqtt.connected()) return;
  char payload[256];
  snprintf(payload, sizeof(payload),
    "{\"temp\":%.1f,\"humidity\":%.1f,\"breath\":%d,\"breathEma\":%.1f,"
    "\"motion\":%d,\"playing\":%s,\"led\":%s,\"volume\":%d,\"volTarget\":%d,\"auto\":%s}",
    temperature, humidity, breathRaw,
    isnan(breathEma) ? 0.0f : breathEma,
    motion,
    playing ? "true" : "false",
    digitalRead(LED_PIN) ? "true" : "false",
    volCur, volTarget,
    autoMode ? "true" : "false");
  mqtt.publish(MQTT_TOPIC, payload);
}
