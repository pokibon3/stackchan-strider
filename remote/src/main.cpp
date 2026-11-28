// Stackchan Strider の専用リモコン: M5StickC Plus2(Plus も可)+ M5StickC JoyStick Hat(Hat のピン、I2C 0x38)。
//
//  - スティックの倒れを、0.1 秒ごとに ESP-NOW で本体へ送る。動かしていなくても送り続ける(本体は 0.9 秒途切れると止まる)
//  - 本体の返事が来なければ、チャンネルを 1〜13 の順に変えて本体を探す(本体は、家の Wi-Fi のチャンネルにいることがある)。
//    最後に見つけたチャンネルは覚えておき、次はそこから探す
//  - 本体を見つけたら、その本体だけに送る(近くの別の本体は動かさない)
//  - 正面のボタン(A)で顔を上へ、側面のボタン(B)で下へ、10° ずつ
//  - 起動した直後のスティックの位置を中心にする(起動するときはスティックに触れない)
//  - 歩くか旋回するかは倒れの大きいほうの軸で決め、もう一方は 0 にして送る(斜めに倒しても行き来しない)
//
// やり取りの形は firmware/src/remote_protocol.h(本体と同じファイル)。
#include <Arduino.h>
#include <M5Unified.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "remote_protocol.h"

namespace {

using strider_remote::RemoteCommand;
using strider_remote::RemoteStatus;

// M5StickC JoyStick Hat: Hat のピン G0 = SDA、G26 = SCL。レジスタ 0x02 を書いていったん止め、3 バイト読む
// (X、Y、ボタン)。X と Y は 0 を中心にした符号付きの値。レジスタを書いて続けて読む(リピーテッドスタート)と FF しか返らない
constexpr uint8_t JOY_ADDR = 0x38;
constexpr uint8_t JOY_REG = 0x02;
constexpr int JOY_SDA = 0, JOY_SCL = 26;
constexpr uint32_t JOY_FREQ = 100000;
// スティックの向き。上に倒すと前に歩かない、右に倒すと反時計回りに回る、という場合は、ここを入れ替える
constexpr bool JOY_INVERT_X = false;  // false: 読みが大きいほど右
constexpr bool JOY_INVERT_Y = false;  // false: 読みが大きいほど上
constexpr int JOY_DEAD = 8;  // 中心からの読みの差がこれ以下なら 0 とみなす
constexpr int JOY_SPAN = 100;  // 中心からの読みの差がこれだけあれば、倒れを 100 とする
// 歩くか旋回するかは、倒れの大きいほうの軸で決め、もう一方は 0 にして送る。この Hat は上下に倒すと左右にも
// 30〜60 漏れるので、そのまま送ると本体が歩きと旋回(左右が 40 以上)を行き来して、カクカクする
constexpr int TURN_MIN = 40;  // 左右の倒れがこれ以上で、上下より TURN_MARGIN 以上大きければ旋回(本体の STICK_TURN と同じ)
constexpr int TURN_MARGIN = 20;  // 歩きと旋回を切り替えるときの余裕(境目で行き来しないように)

constexpr uint32_t SEND_MS = 100;  // 送る間隔
constexpr uint32_t LINK_LOST_MS = 3000;  // 本体の返事がこの時間来なければ、見失ったとみなして探し始める(返事を少し取りこぼしたくらいでは探しに行かない)
constexpr uint32_t HOP_MS = 300;  // 探している間、1 つのチャンネルにとどまる時間
constexpr int CHANNEL_MIN = 1, CHANNEL_MAX = 13;
constexpr int LOOK_STEP = 10, LOOK_MAX = 60;  // 顔の上下 [°]

const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

Preferences prefs;
M5Canvas canvas(&M5.Display);

bool joystickFound = false;
int joyCenterX = 0, joyCenterY = 0;
int stickX = 0, stickY = 0;  // -100〜100(右と上が正)
int look = 0;  // 顔の上下 [°]
bool lookTouched = false;  // ボタンで顔の上下を変えたか(変えるまでは本体の顔を動かさない)
int channel = CHANNEL_MIN;
uint8_t seq = 0;

// 本体からの返事。受け取りは Wi-Fi のタスクで起きる
portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;
RemoteStatus lastStatus = {};
uint8_t robotMac[6] = {0};
bool robotKnown = false;  // 送り先の本体が決まっている
uint32_t lastReplyMs = 0;  // 0 = まだ一度も返事が無い

uint32_t hopAtMs = 0;  // 探している間、この時刻に次のチャンネルへ移る

// ---------------------------------------------------------------- スティック
bool readJoystick(int& x, int& y) {
    Wire.beginTransmission(JOY_ADDR);
    Wire.write(JOY_REG);
    if (Wire.endTransmission(true) != 0) {
        return false;
    }
    if (Wire.requestFrom(JOY_ADDR, static_cast<uint8_t>(3)) != 3) {
        return false;
    }
    x = static_cast<int8_t>(Wire.read());
    y = static_cast<int8_t>(Wire.read());
    Wire.read();  // ボタン(使わない)
    return true;
}

// 起動した直後の位置を中心にする
void calibrateJoystick() {
    long sumX = 0, sumY = 0;
    int count = 0;
    for (int i = 0; i < 10; i++) {
        int x, y;
        if (readJoystick(x, y)) {
            sumX += x;
            sumY += y;
            count++;
        }
        delay(10);
    }
    joystickFound = count > 0;
    if (joystickFound) {
        joyCenterX = sumX / count;
        joyCenterY = sumY / count;
    }
}

int axisValue(int raw, int center, bool invert) {
    int diff = raw - center;
    if (abs(diff) <= JOY_DEAD) {
        return 0;
    }
    diff += diff > 0 ? -JOY_DEAD : JOY_DEAD;
    const int value = constrain(diff * 100 / (JOY_SPAN - JOY_DEAD), -100, 100);
    return invert ? -value : value;
}

// 倒れの大きいほうの軸だけを残す。いまの動き(旋回か、そうでないか)は、反対側が余裕をもって上回るまで変えない
void pickAxis(int& x, int& y) {
    static bool turning = false;
    const int ax = abs(x), ay = abs(y);
    if (turning) {
        turning = ax >= TURN_MIN && ax + TURN_MARGIN > ay;
    } else {
        turning = ax >= TURN_MIN && ax > ay + TURN_MARGIN;
    }
    if (turning) {
        y = 0;
    } else {
        x = 0;
    }
}

void updateStick() {
    int x, y;
    if (joystickFound && readJoystick(x, y)) {
        int sx = axisValue(x, joyCenterX, JOY_INVERT_X);
        int sy = axisValue(y, joyCenterY, JOY_INVERT_Y);
        pickAxis(sx, sy);
        stickX = sx;
        stickY = sy;
    } else {
        stickX = stickY = 0;  // 読めなければ止める
    }
}

// ---------------------------------------------------------------- ESP-NOW
void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (!strider_remote::isStatus(data, len)) {
        return;
    }
    portENTER_CRITICAL(&statusMux);
    // 見失っている間は、最初に返事をくれた本体を送り先にする
    if (!robotKnown || memcmp(robotMac, info->src_addr, 6) == 0 || millis() - lastReplyMs > LINK_LOST_MS) {
        memcpy(&lastStatus, data, sizeof(lastStatus));
        memcpy(robotMac, info->src_addr, 6);
        robotKnown = true;
        lastReplyMs = millis();
        if (lastReplyMs == 0) {
            lastReplyMs = 1;
        }
    }
    portEXIT_CRITICAL(&statusMux);
}

void addPeer(const uint8_t* mac) {
    if (esp_now_is_peer_exist(mac)) {
        return;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;  // いまのチャンネル(チャンネルを変えても付いてくる)
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

void setChannel(int value) {
    channel = value;
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
}

bool linked(uint32_t now) {
    portENTER_CRITICAL(&statusMux);
    const bool ok = lastReplyMs && now - lastReplyMs <= LINK_LOST_MS;
    portEXIT_CRITICAL(&statusMux);
    return ok;
}

void sendCommand(bool toRobot) {
    RemoteCommand command = {};
    memcpy(command.magic, "STRC", 4);
    command.version = strider_remote::VERSION;
    command.x = static_cast<int8_t>(stickX);
    command.y = static_cast<int8_t>(stickY);
    command.look = lookTouched ? static_cast<uint8_t>(look) : strider_remote::LOOK_KEEP;
    command.seq = seq++;
    uint8_t mac[6];
    if (toRobot) {
        portENTER_CRITICAL(&statusMux);
        memcpy(mac, robotMac, 6);
        portEXIT_CRITICAL(&statusMux);
        addPeer(mac);
    } else {
        memcpy(mac, BROADCAST, 6);
    }
    esp_now_send(mac, reinterpret_cast<const uint8_t*>(&command), sizeof(command));
}

// ---------------------------------------------------------------- 画面(縦 240 × 横 135)
const char* driveName(int drive) {
    switch (drive) {
        case 1: return "前進";
        case -1: return "後退";
        case 2: return "右に回る";
        case -2: return "左に回る";
        case 3: return "旋回の調整中";
        default: return "止まっている";
    }
}

void drawScreen(uint32_t now, bool isLinked) {
    RemoteStatus status;
    uint32_t replyMs;
    portENTER_CRITICAL(&statusMux);
    status = lastStatus;
    replyMs = lastReplyMs;
    portEXIT_CRITICAL(&statusMux);

    canvas.fillSprite(TFT_BLACK);
    canvas.setFont(&fonts::lgfxJapanGothic_16);
    canvas.setTextDatum(textdatum_t::top_left);

    // 1 行目: つながり
    canvas.fillRect(0, 0, 135, 22, isLinked ? TFT_DARKGREEN : TFT_MAROON);
    canvas.setTextColor(TFT_WHITE);
    char line[40];
    snprintf(line, sizeof(line), isLinked ? "接続 ch%d" : "探す ch%d", channel);
    canvas.drawString(line, 4, 3);

    int y = 28;
    if (isLinked) {
        canvas.setTextColor(TFT_WHITE);
        canvas.drawString(driveName(status.drive), 4, y);
        y += 20;
        snprintf(line, sizeof(line), "本体 %.2fV", status.millivolt / 1000.0f);
        canvas.drawString(line, 4, y);
        y += 20;
        // 左右に倒しているのに旋回の調整がまだなら、そう出す(本体は止まったまま)
        if (status.calib == 0 || status.calib == 3) {
            canvas.setTextColor(abs(stickX) >= 40 ? TFT_YELLOW : TFT_DARKGREY);
            canvas.drawString("旋回は未調整", 4, y);
        }
    } else {
        canvas.setTextColor(TFT_LIGHTGREY);
        canvas.drawString(replyMs ? "本体を見失った" : "本体を探して", 4, y);
        canvas.drawString(replyMs ? "探しています" : "います", 4, y + 20);
    }

    // スティック
    const int cx = 67, cy = 140, r = 38;
    canvas.drawCircle(cx, cy, r, TFT_DARKGREY);
    canvas.drawCircle(cx, cy, r * 15 / 100, TFT_DARKGREY);  // これより内側は歩かない
    canvas.drawFastVLine(cx, cy - r, r * 2, TFT_DARKGREY);
    canvas.drawFastHLine(cx - r, cy, r * 2, TFT_DARKGREY);
    if (!joystickFound) {
        canvas.setTextColor(TFT_RED);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.drawString("スティック", cx, cy - 10);
        canvas.drawString("が無い", cx, cy + 10);
        canvas.setTextDatum(textdatum_t::top_left);
    } else {
        canvas.fillCircle(cx + stickX * r / 100, cy - stickY * r / 100, 7, isLinked ? TFT_CYAN : TFT_DARKGREY);
    }

    // 顔の上下と、リモコンの電池
    canvas.setTextColor(TFT_WHITE);
    snprintf(line, sizeof(line), "顔 %d°", look);
    canvas.drawString(line, 4, 188);
    canvas.setTextColor(TFT_DARKGREY);
    canvas.drawString("A:上 B:下", 70, 188);
    const int battery = M5.Power.getBatteryLevel();
    snprintf(line, sizeof(line), "電池 %d%%", constrain(battery, 0, 100));
    canvas.setTextColor(battery >= 0 && battery < 20 ? TFT_RED : TFT_LIGHTGREY);
    canvas.drawString(line, 4, 214);
    canvas.pushSprite(0, 0);
}

}  // namespace

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setRotation(0);
    M5.Display.setBrightness(80);
    canvas.setColorDepth(16);
    canvas.createSprite(M5.Display.width(), M5.Display.height());
    Serial.begin(115200);

    Wire.begin(JOY_SDA, JOY_SCL, JOY_FREQ);  // Hat のピン(Grove ではない)
    calibrateJoystick();
    Serial.printf("[remote] joystick=%d center=%d,%d\n", joystickFound, joyCenterX, joyCenterY);

    prefs.begin("remote", false);
    const int saved = prefs.getInt("ch", CHANNEL_MIN);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    setChannel(constrain(saved, CHANNEL_MIN, CHANNEL_MAX));
    esp_wifi_set_ps(WIFI_PS_NONE);  // 省電力で受信を間引かない(本体の返事を取りこぼさない)
    if (esp_now_init() != ESP_OK) {
        Serial.println("[remote] ESP-NOW init failed");
    }
    esp_now_register_recv_cb(onReceive);
    addPeer(BROADCAST);
    hopAtMs = millis() + HOP_MS;
}

void loop() {
    M5.update();
    const uint32_t now = millis();

    if (M5.BtnA.wasPressed()) {
        look = min(look + LOOK_STEP, LOOK_MAX);
        lookTouched = true;
    }
    if (M5.BtnB.wasPressed()) {
        look = max(look - LOOK_STEP, 0);
        lookTouched = true;
    }

    static uint32_t sendAtMs = 0;
    static bool wasLinked = false;
    const bool isLinked = linked(now);
    if (isLinked && !wasLinked && prefs.getInt("ch", -1) != channel) {
        prefs.putInt("ch", channel);  // 見つけたチャンネルを覚える
    }
    if (!isLinked && wasLinked) {
        hopAtMs = now + HOP_MS;  // 見失ったら、まずいまのチャンネルでもう少し待つ
    }
    wasLinked = isLinked;

    // 探している間は、とどまる時間が過ぎたら次のチャンネルへ
    if (!isLinked && now >= hopAtMs) {
        setChannel(channel >= CHANNEL_MAX ? CHANNEL_MIN : channel + 1);
        hopAtMs = now + HOP_MS;
        sendAtMs = now;  // 移ったらすぐ送る
    }

    if (now >= sendAtMs) {
        sendAtMs = now + SEND_MS;
        updateStick();
        sendCommand(isLinked);
        drawScreen(now, isLinked);
    }
    delay(5);
}
