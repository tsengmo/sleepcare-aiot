/*
  SleepCare AIoT - 雷達 + DFPlayer + DHT11 + LED 整合測試（MQTT 版）
  ------------------------------------------------------------
  與原版 mmwave_DFplayer_DHT11_LED.ino 連動邏輯完全相同，
  差別只多 Wi-Fi + MQTT：每 2 秒把狀態 JSON 發布到
  broker.emqx.io:1883 的 sleepcare/<配對碼>，
  供儀表板 https://tsengmo.github.io/sleepcare-aiot/ 即時顯示。
  三層配網（免改程式換 Wi-Fi）：
    1) Preferences 記住上次成功連上的 Wi-Fi（網頁切換/配網成功時寫入）
    2) DEFAULT_WIFI_LIST 預設清單（公開版只有 placeholder，會自動跳過；
       自己燒錄版可填家裡/常用熱點，但切勿把真密碼推上公開 repo）
    3) WiFiManager 熱點 SleepCare-Setup（密碼 12345678，192.168.4.1）
       手機連上選網路輸密碼，成功後存入 Preferences
  配網頁面為繁體中文介面（v1.2.0）：WiFiManager 內建語言無中文，
  以 setTitle + setCustomHeadElement 注入 JS，載入後把按鈕/標籤/訊息
  文字替換為繁中（不改函式庫、不用編譯旗標，Arduino IDE 直接燒）。
  已連網時可用儀表板「Wi-Fi 設定」經 MQTT 遠端掃描/切換
  （CMD_SCAN_WIFI / CMD_SET_WIFI:ssid|pass，失敗自動退回原 Wi-Fi）。
  長按 BOOT 鍵（GPIO0）3 秒清除所有配網紀錄並重啟。
  注意：配網熱點開啟期間（最長 180 秒）主迴圈暫停、連動停止，
  配網完成或逾時後恢復；一般開機第 1/2 層連上不會進熱點。
  Wi-Fi / MQTT 連不上不會卡住主迴圈，連動照常運作、背景重連。
  連動規則：
    1. 呼吸率 → 音量控制
    2. 動作狀態 → 播放／暫停，同步 控制 LED 燈泡 (活動 → 點亮，靜止/無人 → 關閉)
    3. 背景定時讀取 DHT11 溫濕度
  v1.1.0（往 SleepCare AIoT 目標圖推進）：
    - 心率：解析 R60ABD1 Control 0x85 / Command 0x02（v2 亦收 0x01），
      合理範圍 40~180 BPM。比照 mmwave-radar-heart-rate v1/v2 已驗證寫法，
      該兩版皆無心率啟用幀、直接解析，故此處亦不送啟用幀。
    - 情境模式：儀表板經 MQTT 下行 sleepcare/<配對碼>/cmd
      送 {"mode":"bedtime|falling|night|wake|auto"}，LED 改 PWM 亮度分級
      （睡前柔光／入睡漸暗／夜間低亮／起床漸亮）；auto 維持原連動。
    - 夜間離床：動作由靜止轉無人且持續 5 秒，JSON leaveBed=true。
    - JSON 新增 heartRate（過期/無數據 = -1）、mode、ledBrightness、leaveBed。
      睡眠階段由儀表板推估，韌體不計算。
*/

#include <Arduino.h>
#include <DFRobotDFPlayerMini.h>
#include <DHT.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiManager.h>   // tzapu/WiFiManager（Arduino 程式庫管理員安裝）
#include <Preferences.h>
#include <PubSubClient.h>

// ---------- Wi-Fi 三層配網 / MQTT 設定 ----------
// 第 2 層預設清單：公開版只放 placeholder（程式會自動跳過 YOUR_ 開頭）。
// 自己燒錄版可改成家裡路由器/常用手機熱點，多組就多加幾行；
// 真密碼只留在自己電腦的副本，切勿推上公開 repo。
struct WifiCred { const char* ssid; const char* pass; };
const WifiCred DEFAULT_WIFI_LIST[] = {
  { "YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD" },
};
const char* SETUP_AP_NAME = "SleepCare-Setup";  // 第 3 層配網熱點
const char* SETUP_AP_PASS = "12345678";

// 配網頁繁中化：只注入 <script>（不注入 <style>，避免覆蓋 WiFiManager 原 CSS）。
// 頁面載入後依英文原文對照表替換按鈕、標籤、狀態訊息與 placeholder。
const char WM_ZH_HEAD[] = R"WMZH(<script>
document.addEventListener('DOMContentLoaded',function(){
document.documentElement.lang='zh-Hant';
var exact={
'Configure WiFi':'設定 Wi-Fi','Configure WiFi (No Scan)':'設定 Wi-Fi（不掃描）',
'Info':'裝置資訊','Setup':'參數設定','Close':'關閉','Restart':'重新啟動',
'Exit':'離開','Erase':'清除設定','Erase WiFi Config':'清除 Wi-Fi 設定',
'Update':'更新韌體','Save':'儲存','Saved':'已儲存','Back':'返回','Refresh':'重新掃描',
'Password':'Wi-Fi 密碼','SSID':'Wi-Fi 名稱（SSID）','WiFiManager':'Wi-Fi 配網設定',
'Config ESP':'設定 Wi-Fi','Credentials Saved':'Wi-Fi 設定已儲存',
'Settings Saved':'設定已儲存','Setup Saved':'設定已儲存','Reset':'重置','options':'選項',
'Static IP':'固定 IP','Static Gateway':'固定閘道','Static DNS':'固定 DNS','Subnet':'子網路遮罩',
'Yes':'是','No':'否','Enabled':'已啟用','Disabled':'已停用','Unknown':'未知',
'Connected':'已連線','Not Connected':'未連線','Autoconnect':'自動連線',
'Chip Rev':'晶片版本','Last reset reason':'上次重置原因',
'Acccess Point Hostname':'熱點主機名稱','Access Point Hostname':'熱點主機名稱',
'Core Version':'核心版本','Boot Version':'開機程式版本',
'Memory - Sketch Size':'記憶體－程式大小','Memory - Free Heap':'記憶體－可用 Heap',
'Uptime':'開機時間','Chip ID':'晶片 ID','Flash Size':'Flash 大小','SDK Version':'SDK 版本',
'CPU Frequency':'CPU 頻率','Access Point IP':'熱點 IP','Access Point MAC':'熱點 MAC',
'Station IP':'裝置 IP','Station Gateway':'裝置閘道','Station Subnet':'裝置子網路遮罩',
'DNS Server':'DNS 伺服器','Hostname':'主機名稱','Station MAC':'裝置 MAC','Temperature':'溫度',
'Available Pages':'可用頁面','Page':'頁面','Function':'功能','Menu page.':'主選單頁。',
'Parameter page':'參數頁','Information page':'裝置資訊頁','Reboot the device':'重新啟動裝置'};
var phrases=[
['No networks found. Refresh to scan again.','找不到 Wi-Fi 網路，請重新整理再掃描一次。'],
['Saving Credentials','正在儲存 Wi-Fi 設定'],
['Trying to connect ESP to network.','正在連線到該網路…'],
['If it fails reconnect to AP to try again','若失敗，請重新連上配網熱點再試一次。'],
['Authentication Failure','密碼驗證失敗'],['AP not found','找不到該 Wi-Fi 熱點'],
['Could not Connect','無法連線'],['No AP set','尚未設定 Wi-Fi'],
['Module will reset in a few seconds.','裝置將在幾秒後重新啟動。'],
['You can close the page, portal will continue to run','可以關閉此頁面，配網熱點會繼續運作。'],
['An Error Occured','發生錯誤'],['Exiting','正在離開配網…'],
['Used / Total bytes','已使用 / 總容量（bytes）'],['bytes available','bytes 可用']];
if(exact[document.title])document.title=exact[document.title];
var walker=document.createTreeWalker(document.body,NodeFilter.SHOW_TEXT);
var node;
while(node=walker.nextNode()){
  var t=node.nodeValue,trim=t.trim();
  if(exact[trim]){node.nodeValue=t.replace(trim,exact[trim]);continue;}
  var v=t;
  for(var i=0;i<phrases.length;i++)v=v.split(phrases[i][0]).join(phrases[i][1]);
  if(node.parentElement&&node.parentElement.closest&&node.parentElement.closest('.msg')){
    v=v.replace(/^\s*to\s+/,'：').replace('with IP','IP 位址：');
  }
  if(node.parentElement&&node.parentElement.tagName==='DD'){
    v=v.replace(' Mins ',' 分 ').replace(' Secs',' 秒');
  }
  if(v!==t)node.nodeValue=v;
}
var s=document.getElementById('s'),p=document.getElementById('p');
if(s)s.placeholder='請點選上方網路，或輸入 Wi-Fi 名稱';
if(p)p.placeholder='請輸入 Wi-Fi 密碼';
});
</script>)WMZH";
#define BOOT_PIN 0                              // BOOT 鍵，長按 3 秒重置配網
const char* MQTT_BROKER = "broker.emqx.io";
const int   MQTT_PORT   = 1883;
// 配對碼：裝置首次開機隨機產生 8 碼存 NVS，topic 含配對碼，
// 避免公開 broker 上固定 topic 被任何人讀取/注入。BOOT 長按重置會換新碼。
String pairCode, mqttTopic, mqttCmdTopic, mqttClientId;
void loadPairCode() {
  prefs.begin("sleepcare", false);
  pairCode = prefs.getString("pair", "");
  if (pairCode.length() != 8) {
    const char* cs = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
    pairCode = "";
    for (int i = 0; i < 8; i++) pairCode += cs[esp_random() % 32];
    prefs.putString("pair", pairCode);
  }
  prefs.end();
  mqttTopic = "sleepcare/" + pairCode;
  mqttCmdTopic = mqttTopic + "/cmd";
  mqttClientId = "sleepcare-" + pairCode + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
}

WiFiClient   netClient;
PubSubClient mqtt(netClient);
WiFiManager  wifiManager;
Preferences  prefs;
String       currentSsid = "";   // 目前（上次成功）連上的 Wi-Fi，背景重連用
String       currentPass = "";
String       pendingWifiResult = "";  // 切換結果待 MQTT 重連後回報儀表板
uint32_t tNetRetry = 0;
uint32_t tBootPress = 0;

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
int      heartRate = -1;            // 即時心率 BPM，-1 = 無數據
uint32_t tHeart = 0;
#define HEART_STALE_MS 10000UL
// 情境模式：0=auto 1=bedtime 睡前 2=falling 入睡漸暗 3=night 夜間低亮 4=wake 起床漸亮
int      sceneMode = 0;
uint32_t tSceneStart = 0;
int      ledBrightness = 0;         // 0~255 PWM
bool     leaveBed = false;
int      prevMotion = -1;
uint32_t tNoneStart = 0;            // 靜止→無人後持續計時起點，0=未觸發
#define LEAVE_BED_MS 5000UL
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
void setLedBrightness(int v);
void applyScene(uint32_t now);
const char* sceneName();
void onMqttMessage(char* topic, byte* payload, unsigned int length);
bool tryConnectWifi(const String& ssid, const String& pass, uint32_t timeoutMs);
void saveWifiCred(const String& ssid, const String& pass);
void setup_wifi();
void handleScanWifi();
void handleSetWifi(const String& arg);
void checkBootReset(uint32_t now);

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println(F("# === 雷達 + DFPlayer + DHT11 + LED 整合測試 ==="));

  // 初始化 LED 腳位（PWM 亮度分級，情境模式用；auto 模式 0/255 等同開關）
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(LED_PIN, 5000, 8);
#else
  ledcSetup(0, 5000, 8);
  ledcAttachPin(LED_PIN, 0);
#endif
  setLedBrightness(0); // 預設關閉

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

  pinMode(BOOT_PIN, INPUT_PULLUP);
  // 三層配網：記憶 → 預設清單 → WiFiManager 熱點（見 setup_wifi）
  setup_wifi();
  loadPairCode();
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(1024);  // WIFI_LIST 清單較長，預設 256 不夠
  Serial.printf("# 配對碼 = %s（儀表板即時模式輸入此碼）\n", pairCode.c_str());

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
  checkBootReset(now);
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
        setLedBrightness(255); // 手動播放同步點亮 LED
        Serial.println(F("# 手動：播放並點亮 LED")); 
        break;
      case 'u': 
        pausePlayback(); 
        setLedBrightness(0);  // 手動暫停同步關閉 LED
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

  if (sceneMode != 0) {
    applyScene(now);              // 情境模式接管 LED 亮度與播放
    if (autoMode) updateVolume(now);
  } else if (autoMode) {
    updatePlaybackAndLed(now);
    updateVolume(now);
  }
  // 夜間離床：靜止(1) → 無人(0) 且持續 LEAVE_BED_MS
  if (motion != prevMotion) {
    if (prevMotion == 1 && motion == 0) tNoneStart = now;
    if (motion != 0) { tNoneStart = 0; leaveBed = false; }
    prevMotion = motion;
  }
  if (tNoneStart != 0 && motion == 0 && now - tNoneStart >= LEAVE_BED_MS && !leaveBed) {
    leaveBed = true;
    Serial.println(F("# [離床] 靜止轉無人持續，leaveBed=true"));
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
    setLedBrightness(255); // 活動 → 點亮 LED
    Serial.println(F("# [連動] 活動 → 播放，點亮 LED")); 
  } else {          
    pausePlayback(); 
    setLedBrightness(0);  // 靜止／無人 → 關閉 LED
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
  else if (ctrl == 0x85 && (cmd == 0x02 || cmd == 0x01)) {
    // 心率（比照 mmwave-radar-heart-rate v1/v2：無啟用幀、直接解析，40~180 BPM）
    int v = d[0];
    if (v >= 40 && v <= 180) { heartRate = v; tHeart = now; }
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
                ledBrightness > 0 ? "亮" : "滅",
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
    // 背景重連上次成功的 Wi-Fi；從未配網成功（currentSsid 空）就離線運作，
    // 重開機或長按 BOOT 重置後會再進三層配網。
    if (currentSsid.length() > 0 && now - tNetRetry >= 5000UL) {
      tNetRetry = now;
      WiFi.disconnect();
      WiFi.begin(currentSsid.c_str(), currentPass.c_str());
    }
    return;
  }
  if (!mqtt.connected()) {
    if (now - tNetRetry >= 5000UL) {
      tNetRetry = now;
      if (mqtt.connect(mqttClientId.c_str())) {
        mqtt.subscribe(mqttCmdTopic.c_str());
        Serial.println(F("# [OK] MQTT 已連線，已訂閱 cmd topic"));
        if (pendingWifiResult.length() > 0) {  // Wi-Fi 切換結果補回報
          mqtt.publish(mqttTopic.c_str(), pendingWifiResult.c_str());
          pendingWifiResult = "";
        }
      }
    }
    return;
  }
  mqtt.loop();
}

void setLedBrightness(int v) {
  if (v < 0) v = 0;
  if (v > 255) v = 255;
  ledBrightness = v;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(LED_PIN, v);
#else
  ledcWrite(0, v);
#endif
}

const char* sceneName() {
  switch (sceneMode) {
    case 1: return "bedtime";
    case 2: return "falling";
    case 3: return "night";
    case 4: return "wake";
    default: return "auto";
  }
}

// 情境模式：LED PWM 分級＋播放。auto(0) 不進此函式，原連動不變。
void applyScene(uint32_t now) {
  uint32_t elapsed = now - tSceneStart;
  switch (sceneMode) {
    case 1: // 睡前：柔和暖光＋助眠音樂
      setLedBrightness(180);
      if (!playing) startPlayback();
      break;
    case 2: { // 入睡：60 秒漸暗 180→10，音樂繼續
      int b = 180 - (int)(170UL * (elapsed > 60000UL ? 60000UL : elapsed) / 60000UL);
      setLedBrightness(b);
      if (!playing) startPlayback();
      break;
    }
    case 3: // 夜間：低亮度夜燈；離床時稍微調亮導引
      setLedBrightness(leaveBed ? 90 : 20);
      if (playing) pausePlayback();
      break;
    case 4: { // 起床：60 秒漸亮 10→255＋音樂
      int b = 10 + (int)(245UL * (elapsed > 60000UL ? 60000UL : elapsed) / 60000UL);
      setLedBrightness(b);
      if (!playing) startPlayback();
      break;
    }
  }
}

// MQTT 下行指令：
//   {"mode":"bedtime|falling|night|wake|auto"}  情境模式
//   CMD_SCAN_WIFI                               掃描周遭 Wi-Fi，回 WIFI_LIST 清單
//   CMD_SET_WIFI:<ssid>|<password>              切換 Wi-Fi，失敗退回原網路
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  char buf[192];  // ssid(32) + '|' + password(63) + 指令前綴
  unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
  memcpy(buf, payload, n);
  buf[n] = '\0';
  String msg(buf);
  if (msg == "CMD_SCAN_WIFI") { handleScanWifi(); return; }
  if (msg.startsWith("CMD_SET_WIFI:")) { handleSetWifi(msg.substring(13)); return; }
  int next = -1;
  if (strstr(buf, "\"bedtime\"")) next = 1;
  else if (strstr(buf, "\"falling\"")) next = 2;
  else if (strstr(buf, "\"night\"")) next = 3;
  else if (strstr(buf, "\"wake\"")) next = 4;
  else if (strstr(buf, "\"auto\"")) next = 0;
  if (next >= 0 && next != sceneMode) {
    sceneMode = next;
    tSceneStart = millis();
    Serial.printf("# [情境] mode = %s\n", sceneName());
    if (sceneMode == 0) { // 回 auto：LED 交回原連動，下個 loop 依動作狀態決定
      setLedBrightness(playing ? 255 : 0);
    }
  }
}

// ======================= 三層配網 =======================
// 試連一組 Wi-Fi，逾時回 false。等待期間持續 pumpRadar 不漏雷達幀。
bool tryConnectWifi(const String& ssid, const String& pass, uint32_t timeoutMs) {
  if (ssid.length() == 0) return false;
  Serial.printf("# [Wi-Fi] 試連 %s ...\n", ssid.c_str());
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(ssid.c_str(), pass.c_str());
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("# [Wi-Fi] 已連上 %s，IP=%s\n", ssid.c_str(),
                    WiFi.localIP().toString().c_str());
      return true;
    }
    pumpRadar();
    delay(50);
  }
  Serial.printf("# [Wi-Fi] %s 連線逾時\n", ssid.c_str());
  return false;
}

void saveWifiCred(const String& ssid, const String& pass) {
  prefs.begin("sleepcare", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  currentSsid = ssid;
  currentPass = pass;
}

void setup_wifi() {
  WiFi.mode(WIFI_STA);
  // 第 1 層：Preferences 記住的上次成功網路（10 秒）
  prefs.begin("sleepcare", true);
  String savedSsid = prefs.getString("ssid", "");
  String savedPass = prefs.getString("pass", "");
  prefs.end();
  if (savedSsid.length() > 0 && tryConnectWifi(savedSsid, savedPass, 10000UL)) {
    currentSsid = savedSsid;
    currentPass = savedPass;
    return;
  }
  // 第 2 層：預設清單逐組試（每組 10 秒，跳過 placeholder 與已試過的）
  for (size_t i = 0; i < sizeof(DEFAULT_WIFI_LIST) / sizeof(DEFAULT_WIFI_LIST[0]); i++) {
    String ssid = DEFAULT_WIFI_LIST[i].ssid;
    if (ssid.startsWith("YOUR_") || ssid == savedSsid) continue;
    if (tryConnectWifi(ssid, DEFAULT_WIFI_LIST[i].pass, 10000UL)) {
      saveWifiCred(ssid, DEFAULT_WIFI_LIST[i].pass);
      return;
    }
  }
  // 第 3 層：WiFiManager 配網熱點（手機連 SleepCare-Setup → 192.168.4.1）
  // 此期間主迴圈暫停（最長 180 秒），配網成功或逾時後恢復連動。
  Serial.println(F("# [Wi-Fi] 進入配網模式：手機連熱點 SleepCare-Setup（密碼 12345678）"));
  wifiManager.setTitle("SleepCare AIoT 配網");
  wifiManager.setCustomHeadElement(WM_ZH_HEAD);
  wifiManager.setConfigPortalTimeout(180);
  wifiManager.setConnectTimeout(15);
  if (wifiManager.startConfigPortal(SETUP_AP_NAME, SETUP_AP_PASS)) {
    saveWifiCred(WiFi.SSID(), WiFi.psk());
    Serial.printf("# [Wi-Fi] 配網完成，已儲存 %s\n", currentSsid.c_str());
  } else {
    Serial.println(F("# [Wi-Fi] 配網逾時/失敗，離線運作；重開機或長按 BOOT 3 秒可再配網"));
    WiFi.mode(WIFI_STA);
  }
}

// 遠端掃描：回傳 "WIFI_LIST:\n<ssid1>\n<ssid2>..."（依訊號強度、去重、最多 20 個）
// 發到既有狀態 topic，儀表板以 WIFI_LIST: 前綴辨識，不影響 JSON 數據流。
void handleScanWifi() {
  Serial.println(F("# [Wi-Fi] 遠端掃描中..."));
  int n = WiFi.scanNetworks();
  String out = "WIFI_LIST:";
  int added = 0;
  // scanNetworks 結果未排序，簡單挑選：由強到弱逐輪取未加入者
  bool used[64] = { false };
  for (int round = 0; round < n && added < 20; round++) {
    int best = -1;
    for (int i = 0; i < n && i < 64; i++) {
      if (used[i] || WiFi.SSID(i).length() == 0) continue;
      if (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best)) best = i;
    }
    if (best < 0) break;
    used[best] = true;
    String ssid = WiFi.SSID(best);
    if (out.indexOf("\n" + ssid + "\n") >= 0) continue;  // 去重（同名多 AP）
    out += "\n" + ssid;
    added++;
  }
  WiFi.scanDelete();
  mqtt.publish(mqttTopic.c_str(), out.c_str());
  Serial.printf("# [Wi-Fi] 掃描回傳 %d 個網路\n", added);
}

// 遠端切換：試連新 Wi-Fi 15 秒，成功寫 Preferences；失敗退回原 Wi-Fi。
// 切換期間 MQTT 會斷線，結果存 pendingWifiResult，MQTT 重連後補發
// WIFI_SWITCH_OK:<ssid> / WIFI_SWITCH_FAIL 給儀表板。
void handleSetWifi(const String& arg) {
  int sep = arg.indexOf('|');
  if (sep <= 0) { pendingWifiResult = "WIFI_SWITCH_FAIL"; return; }
  String newSsid = arg.substring(0, sep);
  String newPass = arg.substring(sep + 1);
  String oldSsid = currentSsid;
  String oldPass = currentPass;
  Serial.printf("# [Wi-Fi] 遠端切換到 %s ...\n", newSsid.c_str());
  if (mqtt.connected()) mqtt.disconnect();
  if (tryConnectWifi(newSsid, newPass, 15000UL)) {
    saveWifiCred(newSsid, newPass);
    pendingWifiResult = "WIFI_SWITCH_OK:" + newSsid;
    Serial.println(F("# [Wi-Fi] 切換成功，已儲存"));
  } else {
    Serial.println(F("# [Wi-Fi] 切換失敗，退回原 Wi-Fi"));
    if (oldSsid.length() > 0) tryConnectWifi(oldSsid, oldPass, 10000UL);
    pendingWifiResult = "WIFI_SWITCH_FAIL";
  }
  tNetRetry = 0;  // 讓 serviceNetwork 立刻重連 MQTT 並補發結果
}

// BOOT 鍵（GPIO0）長按 3 秒：清除 Preferences + WiFiManager 設定並重啟進配網
void checkBootReset(uint32_t now) {
  if (digitalRead(BOOT_PIN) == LOW) {
    if (tBootPress == 0) tBootPress = now;
    else if (now - tBootPress >= 3000UL) {
      Serial.println(F("# [重置] BOOT 長按 3 秒，清除配網紀錄並重啟"));
      prefs.begin("sleepcare", false);
      prefs.clear();
      prefs.end();
      wifiManager.resetSettings();
      delay(300);
      ESP.restart();
    }
  } else {
    tBootPress = 0;
  }
}

void publishStatus() {
  if (!mqtt.connected()) return;
  uint32_t now = millis();
  int hr = (tHeart != 0 && now - tHeart < HEART_STALE_MS) ? heartRate : -1;
  char payload[384];
  snprintf(payload, sizeof(payload),
    "{\"temp\":%.1f,\"humidity\":%.1f,\"breath\":%d,\"breathEma\":%.1f,"
    "\"heartRate\":%d,\"motion\":%d,\"playing\":%s,\"led\":%s,\"ledBrightness\":%d,"
    "\"volume\":%d,\"volTarget\":%d,\"auto\":%s,\"mode\":\"%s\",\"leaveBed\":%s}",
    temperature, humidity, breathRaw,
    isnan(breathEma) ? 0.0f : breathEma,
    hr, motion,
    playing ? "true" : "false",
    ledBrightness > 0 ? "true" : "false",
    ledBrightness,
    volCur, volTarget,
    autoMode ? "true" : "false",
    sceneName(),
    leaveBed ? "true" : "false");
  mqtt.publish(mqttTopic.c_str(), payload);
}
