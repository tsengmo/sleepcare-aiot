# SleepCare AIoT 智慧睡眠監控與環境助眠系統

R60ABD1 毫米波雷達 + DFPlayer Mini + DHT11 + LED 感測整合測試，附網站儀表板、APK、EXE。

## 線上儀表板

**https://tsengmo.github.io/sleepcare-aiot/**

- 模擬模式（預設）：離線可用，模擬活動／靜止／無人、呼吸率、心率、溫濕度，連動邏輯與韌體相同（活動 → 播放＋LED 亮、呼吸率 10～25 → 音量 5～25）。
- 即時模式：透過 MQTT（`wss://broker.emqx.io:8084/mqtt`，topic `stage2/sleepcare/room01`）顯示裝置即時數據；情境模式按鈕經 `stage2/sleepcare/room01/cmd` 下行控制裝置。
- v1.1.0 往目標圖推進：心率顯示、睡眠階段推估（清醒／淺睡／深睡／離床，啟發式推估、非醫療診斷）、智慧情境模式四級（睡前柔光／入睡漸暗／夜間低亮／起床漸亮，LED PWM 亮度分級）、夜間離床提醒、今日睡眠報告（localStorage 每分鐘摘要：睡眠時長、平均呼吸／心率、離床次數、平均溫濕度，可清除）。

## 下載（v1.1.0）

- Android APK：[sleepcare-aiot-1.1.0-android.apk](https://github.com/tsengmo/sleepcare-aiot/releases/download/v1.1.0/sleepcare-aiot-1.1.0-android.apk)
- Windows EXE：[sleepcare-aiot-1.1.0-win-x64.exe](https://github.com/tsengmo/sleepcare-aiot/releases/download/v1.1.0/sleepcare-aiot-1.1.0-win-x64.exe)
- Release 頁：https://github.com/tsengmo/sleepcare-aiot/releases/tag/v1.1.0

APK／EXE 內含儀表板本體，模擬模式離線可玩；即時 MQTT 模式需要網路。

## 韌體

- `Stage2_感測整合/Stage1b_雷達DFPlayer連動測試`：驗證雷達與 DFPlayer 可在同一塊 ESP32 上同時工作，呼吸率連動音量（呼吸越快音量越大，靜止／無人時暫停）
- `Stage2_感測整合/毫米波+DFplayer+DHT11`：雷達 + DFPlayer + DHT11 溫濕度
- `Stage2_感測整合/毫米波+DFplayer+DHT11+LED`：再加上 LED 指示（原版，只有序列埠顯示）
- `firmware-mqtt/mmwave_DFplayer_DHT11_LED_MQTT`：MQTT 版，連動邏輯與原版相同，多了 Wi-Fi + MQTT 上傳。**要即時數據需把程式裡的 `YOUR_WIFI_SSID` / `YOUR_WIFI_PASSWORD` 換成自己的 Wi-Fi 後重新燒錄**；裝置每 2 秒把 JSON（temp、humidity、breath、breathEma、heartRate、motion、playing、led、ledBrightness、volume、volTarget、auto、mode、leaveBed）發布到 `broker.emqx.io:1883` 的 `stage2/sleepcare/room01`，並訂閱 `stage2/sleepcare/room01/cmd` 接收情境模式指令 `{"mode":"bedtime|falling|night|wake|auto"}`。心率解析 R60ABD1 Control 0x85（比照 mmwave-radar-heart-rate v1/v2，無啟用幀直接解析，40～180 BPM；無數據／過期 heartRate=-1）。夜間離床：動作由靜止轉無人持續 5 秒 leaveBed=true。Wi-Fi 連不上不會卡住連動，背景自動重連。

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

註：repo 原名 stage2-sensor-integration（手搓第二階段），2026-12-16 更名為 SleepCare AIoT（sleepcare-aiot）。MQTT topic 維持 `stage2/sleepcare/room01` 不變，裝置端相容。
