# SleepCare AIoT 智慧睡眠監控與環境助眠系統

R60ABD1 毫米波雷達 + DFPlayer Mini + DHT11 + LED 感測整合測試，附網站儀表板、APK、EXE。

## 線上儀表板

**https://tsengmo.github.io/sleepcare-aiot/**

- 模擬模式（預設）：離線可用，模擬活動／靜止／無人、呼吸率、心率、溫濕度，連動邏輯與韌體相同（活動 → 播放＋LED 亮、呼吸率 10～25 → 音量 5～25）。
- 即時模式：透過 MQTT（`wss://broker.emqx.io:8084/mqtt`，topic `stage2/sleepcare/room01`）顯示裝置即時數據；情境模式按鈕經 `stage2/sleepcare/room01/cmd` 下行控制裝置。
- v1.1.0 往目標圖推進：心率顯示、睡眠階段推估（清醒／淺睡／深睡／離床，啟發式推估、非醫療診斷）、智慧情境模式四級（睡前柔光／入睡漸暗／夜間低亮／起床漸亮，LED PWM 亮度分級）、夜間離床提醒、今日睡眠報告（localStorage 每分鐘摘要：睡眠時長、平均呼吸／心率、離床次數、平均溫濕度，可清除）。

## 下載（v1.2.0）

- Android APK：[sleepcare-aiot-1.2.0-android.apk](https://github.com/tsengmo/sleepcare-aiot/releases/download/v1.2.0/sleepcare-aiot-1.2.0-android.apk)
- Windows EXE：[sleepcare-aiot-1.2.0-win-x64.exe](https://github.com/tsengmo/sleepcare-aiot/releases/download/v1.2.0/sleepcare-aiot-1.2.0-win-x64.exe)
- Release 頁：https://github.com/tsengmo/sleepcare-aiot/releases/tag/v1.2.0

APK／EXE 內含儀表板本體，模擬模式離線可玩；即時 MQTT 模式需要網路。

## 韌體

- `Stage2_感測整合/Stage1b_雷達DFPlayer連動測試`：驗證雷達與 DFPlayer 可在同一塊 ESP32 上同時工作，呼吸率連動音量（呼吸越快音量越大，靜止／無人時暫停）
- `Stage2_感測整合/毫米波+DFplayer+DHT11`：雷達 + DFPlayer + DHT11 溫濕度
- `Stage2_感測整合/毫米波+DFplayer+DHT11+LED`：再加上 LED 指示（原版，只有序列埠顯示）
- `firmware-mqtt/mmwave_DFplayer_DHT11_LED_MQTT`：MQTT 版，連動邏輯與原版相同，多了 Wi-Fi + MQTT 上傳。裝置每 2 秒把 JSON（temp、humidity、breath、breathEma、heartRate、motion、playing、led、ledBrightness、volume、volTarget、auto、mode、leaveBed）發布到 `broker.emqx.io:1883` 的 `stage2/sleepcare/room01`，並訂閱 `stage2/sleepcare/room01/cmd` 接收情境模式指令 `{"mode":"bedtime|falling|night|wake|auto"}` 與 Wi-Fi 指令（見下方配網）。心率解析 R60ABD1 Control 0x85（比照 mmwave-vital-signs v1/v2，無啟用幀直接解析，40～180 BPM；無數據／過期 heartRate=-1）。夜間離床：動作由靜止轉無人持續 5 秒 leaveBed=true。Wi-Fi 連不上不會卡住連動，背景自動重連。

### 三層配網（換 Wi-Fi 免重燒）

韌體開機依序嘗試連網，不會卡死：

1. **記憶優先**：Preferences 存的上次成功 Wi-Fi（試連 10 秒）。網頁切換／配網成功都會寫入，下次開機自動連。
2. **預設清單**：程式內 `DEFAULT_WIFI_LIST` 逐組試（每組 10 秒）。公開版只有 placeholder `YOUR_WIFI_SSID` / `YOUR_WIFI_PASSWORD`（自動跳過）；自己燒錄版可填家裡路由器／常用熱點，**真密碼只留在自己副本，切勿推上公開 repo**。
3. **熱點救援**：全連不上時裝置開熱點 `SleepCare-Setup`（密碼 `12345678`），手機連上後開 `192.168.4.1` 選網路輸密碼。配網期間主迴圈暫停（最長 180 秒逾時），完成或逾時後恢復連動。

配網頁面為**繁體中文介面**（設定 Wi-Fi／裝置資訊／離開／儲存／返回等）：WiFiManager 內建語言無中文，韌體以 `setTitle("SleepCare AIoT 配網")` + `setCustomHeadElement` 注入 JS，頁面載入後把按鈕、標籤、狀態訊息與密碼欄位提示替換為繁中——不改函式庫、不用編譯旗標，Arduino IDE 直接燒錄即可。

已連網時可用儀表板「Wi-Fi 設定」遠端換網路（免碰板子）：按「掃描周遭 Wi-Fi」→ 裝置回傳清單（`CMD_SCAN_WIFI`）→ 選 SSID 輸密碼按「套用切換」（`CMD_SET_WIFI:ssid|password`，試連 15 秒）；成功寫入記憶，失敗自動退回原 Wi-Fi 並回報，不會失聯。長按裝置 **BOOT 鍵（GPIO0）3 秒**清除所有配網紀錄並重啟進配網。

> ⚠ 安全註記：遠端切換的 Wi-Fi 密碼經公開 MQTT broker（broker.emqx.io）明文傳輸，展示／家用可接受；客戶正式部署建議改私有 broker 或只用熱點配網。配網熱點密碼 `12345678` 為固定值，正式產品建議每台不同。

燒錄前需在 Arduino IDE 程式庫管理員安裝：**WiFiManager**（tzapu）、PubSubClient、DHT sensor library、DFRobotDFPlayerMini。首次燒錄後若裝置連不上舊 Wi-Fi，會自動開 `SleepCare-Setup` 熱點，手機配一次即可，之後換 Wi-Fi 用儀表板切換或長按 BOOT 重配，都不用再燒錄。

### 版本紀錄

- v1.2.0：三層配網（Preferences 記憶上次 Wi-Fi → `DEFAULT_WIFI_LIST` 預設清單 → WiFiManager 熱點 `SleepCare-Setup`，配網頁繁體中文介面）、儀表板 Wi-Fi 設定區塊（遠端掃描／切換、失敗自動退回原 Wi-Fi）、長按 BOOT 鍵 3 秒清除配網紀錄重置；需安裝 WiFiManager 函式庫（tzapu）。MQTT broker／topic／JSON payload 不變，舊儀表板與新韌體相容。實機驗證通過（目前 Release）。
- v1.1.1：修正儀表板模式欄位顯示。

## 硬體接線

| 裝置 | 接腳 | 說明 |
|---|---|---|
| R60ABD1 毫米波雷達 | RX GPIO25／TX GPIO26 | 115200，人體存在＋呼吸率＋心率 |
| DFPlayer Mini | RX GPIO16／TX GPIO17 | 9600，SD 卡 0001.mp3 |
| DHT11 | DATA GPIO4 | 溫濕度，每 2 秒讀取 |
| LED | GPIO5 | PWM 亮度分級：auto 活動點亮／靜止熄滅，情境模式柔光／漸暗／低亮／漸亮 |

連動規則：活動 → 播放＋LED 亮；靜止／無人 → 暫停＋LED 滅（2 秒防抖）；呼吸率 10～25 次/分（EMA 平滑）對應音量 5～25。

碩班論文 SleepCare 相關。

## 目標理想

![SleepCare AIoT 目標理想圖](assets/SleepCare-AIoT-vision.jpg)

註：repo 原名 stage2-sensor-integration，2026-12-16 更名為 SleepCare AIoT（sleepcare-aiot）。MQTT topic 維持 `stage2/sleepcare/room01` 不變，裝置端相容。

## 展示與下載

- 下載最新版（APK／EXE）：https://github.com/tsengmo/sleepcare-aiot/releases/latest
