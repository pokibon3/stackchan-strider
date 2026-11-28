// Stackchan Strider の専用リモコン: M5StickC Plus2(Plus も可)+ M5StickC JoyStick Hat(Hat のピン、I2C 0x38)。
//
//  - スティックの倒れを、0.1 秒ごとに ESP-NOW で本体へ送る。動かしていなくても送り続ける(本体は 0.9 秒途切れると止まる)
//  - 本体の返事が来なければ、チャンネルを 1〜13 の順に変えて本体を探す(本体は、家の Wi-Fi のチャンネルにいることがある)。
//    最後に見つけたチャンネルは覚えておき、次はそこから探す
//  - 本体を見つけたら、その本体だけに送る(近くの別の本体は動かさない)
//  - 正面のボタン(A)で顔を上へ、側面のボタン(B)で下へ、10° ずつ
//  - A を長押しすると設定モード。A / B で歩く速さの上限を 10% ずつ変える(本体に保存される)。もう一度長押しで戻る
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
constexpr uint32_t HOLD_MS = 800;  // A をこの時間押し続けると、設定モードに入る / 戻る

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
bool setupMode = false;  // 設定モード(歩く速さの上限を変える)。この間は本体を動かさない
int pendingLimit = -1;  // 本体へ送っている途中の上限 [%](-1 = なし)。本体の返事がこの値になったら -1 に戻す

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
    command.x = static_cast<int8_t>(setupMode ? 0 : stickX);  // 設定モードの間は止めておく
    command.y = static_cast<int8_t>(setupMode ? 0 : stickY);
    command.look = lookTouched ? static_cast<uint8_t>(look) : strider_remote::LOOK_KEEP;
    command.limit = pendingLimit > 0 ? static_cast<uint8_t>(pendingLimit) : strider_remote::LIMIT_KEEP;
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
// 色(RGB565)
constexpr uint16_t C_BG = 0x0861;  // 背景(濃い紺)
constexpr uint16_t C_CARD = 0x18C3;  // カード
constexpr uint16_t C_LINE = 0x39E7;  // 枠・目盛り
constexpr uint16_t C_DIM = 0x7BEF;  // 補足の文字
constexpr uint16_t C_TEXT = 0xFFFF;
constexpr uint16_t C_ACCENT = 0x2D7F;  // 水色
constexpr uint16_t C_GO = 0x2E8B;  // 緑(つながっている、前進)
constexpr uint16_t C_BACK = 0xFD20;  // 橙(後退)
constexpr uint16_t C_TURN = 0xB2BF;  // 紫(旋回)
constexpr uint16_t C_WARN = 0xFE60;  // 黄
constexpr uint16_t C_BAD = 0xF8A6;  // 赤
constexpr int W = 135;

struct Snapshot {
    RemoteStatus status;
    uint32_t replyMs;
};

Snapshot snapshot() {
    Snapshot snap;
    portENTER_CRITICAL(&statusMux);
    snap.status = lastStatus;
    snap.replyMs = lastReplyMs;
    portEXIT_CRITICAL(&statusMux);
    return snap;
}

// 電池マーク(枠と、残りに応じた中身)と %。right は右端の x
void drawBattery(int right, int y, int level) {
    level = constrain(level, 0, 100);
    const uint16_t color = level <= 15 ? C_BAD : level <= 35 ? C_WARN : C_GO;
    char text[8];
    snprintf(text, sizeof(text), "%d%%", level);
    canvas.setFont(&fonts::lgfxJapanGothic_12);
    canvas.setTextDatum(textdatum_t::middle_right);
    canvas.setTextColor(C_TEXT);
    canvas.drawString(text, right, y);
    const int bw = 20, bh = 10;
    const int bx = right - canvas.textWidth(text) - 4 - bw - 2;
    const int by = y - bh / 2;
    canvas.drawRoundRect(bx, by, bw, bh, 2, C_TEXT);
    canvas.fillRect(bx + bw, by + 3, 2, bh - 6, C_TEXT);  // 端子
    const int fill = (bw - 4) * level / 100;
    if (fill > 0) {
        canvas.fillRect(bx + 2, by + 2, fill, bh - 4, color);
    }
}

// 上の帯: つながり(左)と、リモコンの電池(右)
void drawHeader(uint32_t now, bool isLinked, const char* title) {
    canvas.fillRect(0, 0, W, 20, C_CARD);
    canvas.setFont(&fonts::lgfxJapanGothic_12);
    canvas.setTextDatum(textdatum_t::middle_left);
    char text[24];
    if (title) {
        canvas.setTextColor(C_ACCENT);
        canvas.drawString(title, 6, 10);
    } else {
        const bool blink = (now / 400) % 2 == 0;
        canvas.fillCircle(9, 10, 4, isLinked ? C_GO : (blink ? C_WARN : C_LINE));
        snprintf(text, sizeof(text), isLinked ? "ch%d" : "探索 ch%d", channel);
        canvas.setTextColor(isLinked ? C_TEXT : C_WARN);
        canvas.drawString(text, 17, 10);
    }
    drawBattery(W - 4, 10, M5.Power.getBatteryLevel());
}

// 動きのアイコン(三角や矢印)。cx, cy は中心
void drawDriveIcon(int drive, int cx, int cy, uint16_t color) {
    switch (drive) {
        case 1:
            canvas.fillTriangle(cx, cy - 9, cx - 9, cy + 7, cx + 9, cy + 7, color);
            break;
        case -1:
            canvas.fillTriangle(cx, cy + 9, cx - 9, cy - 7, cx + 9, cy - 7, color);
            break;
        case 2:
        case -2: {
            // 上半分の円弧と、端の下向きの矢じり(2 = 時計回りなので右端、-2 は左端)。角度は 3 時が 0 で時計回り
            canvas.fillArc(cx, cy + 3, 9, 6, 180, 360, color);
            const int tx = drive == 2 ? cx + 7 : cx - 7;
            canvas.fillTriangle(tx - 5, cy + 2, tx + 5, cy + 2, tx, cy + 9, color);
            break;
        }
        case 3:
            canvas.drawCircle(cx, cy, 8, color);
            canvas.drawLine(cx, cy, cx, cy - 6, color);
            canvas.drawLine(cx, cy, cx + 4, cy + 3, color);
            break;
        default:
            canvas.fillRoundRect(cx - 7, cy - 7, 14, 14, 2, color);
            break;
    }
}

const char* driveName(int drive) {
    switch (drive) {
        case 1: return "前進";
        case -1: return "後退";
        case 2: return "右に回る";
        case -2: return "左に回る";
        case 3: return "旋回の調整中";
        default: return "停止";
    }
}

uint16_t driveColor(int drive) {
    switch (drive) {
        case 1: return C_GO;
        case -1: return C_BACK;
        case 2:
        case -2: return C_TURN;
        case 3: return C_WARN;
        default: return C_DIM;
    }
}

// 下の段の小さなカード(見出しと値)
void drawTile(int x, int y, int w, const char* label, const char* value, uint16_t valueColor) {
    canvas.fillRoundRect(x, y, w, 34, 5, C_CARD);
    canvas.setTextDatum(textdatum_t::top_center);
    canvas.setFont(&fonts::lgfxJapanGothic_12);
    canvas.setTextColor(C_DIM);
    canvas.drawString(label, x + w / 2, y + 3);
    canvas.setFont(&fonts::lgfxJapanGothic_16);
    canvas.setTextColor(valueColor);
    canvas.drawString(value, x + w / 2, y + 16);
}

// スティックのパッド。歩かない範囲(中心の丸)と、旋回になる帯(左右)を色分けする
void drawPad(int cx, int cy, int r, bool isLinked) {
    canvas.fillCircle(cx, cy, r, C_CARD);
    const int band = r * 40 / 100;  // 左右の倒れ 40 から旋回
    canvas.fillArc(cx, cy, r, r - 6, 135, 225, 0x3015);  // 左の帯(薄い紫)
    canvas.fillArc(cx, cy, r, r - 6, 315, 360, 0x3015);  // 右の帯(0° をまたがないよう 2 つに分ける)
    canvas.fillArc(cx, cy, r, r - 6, 0, 45, 0x3015);
    canvas.drawCircle(cx, cy, r, C_LINE);
    canvas.drawFastVLine(cx, cy - r + 4, (r - 4) * 2, C_LINE);
    canvas.drawFastHLine(cx - r + 4, cy, (r - 4) * 2, C_LINE);
    canvas.drawFastVLine(cx - band, cy - 4, 9, C_LINE);
    canvas.drawFastVLine(cx + band, cy - 4, 9, C_LINE);
    canvas.drawCircle(cx, cy, r * 15 / 100, C_LINE);  // これより内側は歩かない
    if (!joystickFound) {
        canvas.setFont(&fonts::lgfxJapanGothic_12);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(C_BAD);
        canvas.drawString("スティックが", cx, cy - 8);
        canvas.drawString("見つからない", cx, cy + 8);
        return;
    }
    const int dx = cx + stickX * (r - 7) / 100, dy = cy - stickY * (r - 7) / 100;
    const uint16_t dot = isLinked ? C_ACCENT : C_DIM;
    if (stickX || stickY) {
        canvas.drawLine(cx, cy, dx, dy, dot);
    }
    canvas.fillCircle(dx, dy, 7, dot);
    canvas.drawCircle(dx, dy, 7, C_TEXT);
}

void drawMainScreen(uint32_t now, bool isLinked) {
    const Snapshot snap = snapshot();
    const RemoteStatus& st = snap.status;
    canvas.fillSprite(C_BG);
    drawHeader(now, isLinked, nullptr);
    char text[32];

    // 動き(大きく)
    const int drive = isLinked ? st.drive : 0;
    const uint16_t color = isLinked ? driveColor(drive) : C_DIM;
    drawDriveIcon(drive, 18, 42, color);
    canvas.setFont(&fonts::lgfxJapanGothic_20);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(isLinked ? C_TEXT : C_DIM);
    canvas.drawString(isLinked ? driveName(drive) : (snap.replyMs ? "見失いました" : "本体を探しています"), 34, 42);
    // 注意の行
    canvas.setFont(&fonts::lgfxJapanGothic_12);
    canvas.setTextDatum(textdatum_t::middle_center);
    if (!isLinked) {
        canvas.setTextColor(C_DIM);
        canvas.drawString("本体の電源と選択を確認", W / 2, 64);
    } else if (st.calib == 0 || st.calib == 3) {
        canvas.setTextColor(abs(stickX) >= 40 ? C_WARN : C_DIM);
        canvas.drawString("旋回は未調整(スマホで調整)", W / 2, 64);
    }

    drawPad(W / 2, 124, 48, isLinked);

    // 下の段: 本体の電池・顔・上限
    const int tw = 41, gap = 3, tx = (W - tw * 3 - gap * 2) / 2, ty = 182;
    if (isLinked) {
        snprintf(text, sizeof(text), "%.1fV", st.millivolt / 1000.0f);
        drawTile(tx, ty, tw, "本体", text, C_TEXT);
    } else {
        drawTile(tx, ty, tw, "本体", "--", C_DIM);
    }
    snprintf(text, sizeof(text), "%d°", look);
    drawTile(tx + tw + gap, ty, tw, "顔", text, C_TEXT);
    if (isLinked) {
        snprintf(text, sizeof(text), "%d%%", st.limit);
        drawTile(tx + (tw + gap) * 2, ty, tw, "上限", text, st.limit >= 100 ? C_WARN : C_TEXT);
    } else {
        drawTile(tx + (tw + gap) * 2, ty, tw, "上限", "--", C_DIM);
    }

    // 操作の案内
    canvas.setFont(&fonts::lgfxJapanGothic_12);
    canvas.setTextDatum(textdatum_t::bottom_center);
    canvas.setTextColor(C_DIM);
    canvas.drawString("A/B 顔の上下  A長押し 設定", W / 2, 239);
    canvas.pushSprite(0, 0);
}

void drawSetupScreen(uint32_t now, bool isLinked) {
    const Snapshot snap = snapshot();
    canvas.fillSprite(C_BG);
    drawHeader(now, isLinked, "設定");
    canvas.setTextDatum(textdatum_t::top_center);
    canvas.setFont(&fonts::lgfxJapanGothic_16);
    canvas.setTextColor(C_TEXT);
    canvas.drawString("歩く速さの上限", W / 2, 32);

    if (!isLinked) {
        canvas.setFont(&fonts::lgfxJapanGothic_12);
        canvas.setTextColor(C_WARN);
        canvas.drawString("本体とつながって", W / 2, 96);
        canvas.drawString("いません", W / 2, 112);
    } else {
        const int value = pendingLimit > 0 ? pendingLimit : snap.status.limit;
        char text[8];
        snprintf(text, sizeof(text), "%d", value);
        canvas.setFont(&fonts::FreeSansBold24pt7b);
        canvas.setTextDatum(textdatum_t::middle_right);
        canvas.setTextColor(value >= 100 ? C_WARN : C_ACCENT);
        canvas.drawString(text, W / 2 + 22, 86);
        canvas.setFont(&fonts::lgfxJapanGothic_20);
        canvas.setTextDatum(textdatum_t::middle_left);
        canvas.drawString("%", W / 2 + 26, 92);

        // 20〜100 のバー(10 ごとの目盛り)
        const int bx = 12, bw = W - 24, by = 122, bh = 10;
        canvas.fillRoundRect(bx, by, bw, bh, 5, C_CARD);
        const int fill = bw * (value - strider_remote::LIMIT_MIN) / (strider_remote::LIMIT_MAX - strider_remote::LIMIT_MIN);
        canvas.fillRoundRect(bx, by, max(fill, bh), bh, 5, value >= 100 ? C_WARN : C_ACCENT);
        for (int v = strider_remote::LIMIT_MIN; v <= strider_remote::LIMIT_MAX; v += strider_remote::LIMIT_STEP) {
            const int x = bx + bw * (v - strider_remote::LIMIT_MIN) / (strider_remote::LIMIT_MAX - strider_remote::LIMIT_MIN);
            canvas.drawFastVLine(x, by + bh + 2, 4, C_LINE);
        }
        canvas.setFont(&fonts::lgfxJapanGothic_12);
        canvas.setTextColor(C_DIM);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.drawString("20", bx - 4, by + 18);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString("100", bx + bw + 6, by + 18);
        canvas.setTextDatum(textdatum_t::top_center);
        if (pendingLimit > 0) {
            canvas.setTextColor(C_WARN);
            canvas.drawString("本体に送っています", W / 2, 152);
        } else {
            canvas.setTextColor(C_GO);
            canvas.drawString("本体に保存済み", W / 2, 152);
        }
    }

    // ボタンの案内
    const int y = 180;
    canvas.fillRoundRect(8, y, W - 16, 44, 6, C_CARD);
    canvas.setFont(&fonts::lgfxJapanGothic_12);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(C_TEXT);
    canvas.drawString("A  +10%", 16, y + 12);
    canvas.drawString("B  -10%", 74, y + 12);
    canvas.setTextColor(C_DIM);
    canvas.drawString("A長押しで戻る", 16, y + 31);
    canvas.setTextDatum(textdatum_t::bottom_center);
    canvas.drawString("設定中は本体を止めています", W / 2, 239);
    canvas.pushSprite(0, 0);
}

// 上限を 1 段変える。送っている途中なら、その値から変える
void stepLimit(int delta, bool isLinked) {
    if (!isLinked) {
        return;
    }
    const int base = pendingLimit > 0 ? pendingLimit : snapshot().status.limit;
    pendingLimit = constrain(base + delta, static_cast<int>(strider_remote::LIMIT_MIN), static_cast<int>(strider_remote::LIMIT_MAX));
}

}  // namespace

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setRotation(0);
    M5.Display.setBrightness(80);
    M5.BtnA.setHoldThresh(HOLD_MS);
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

    static uint32_t sendAtMs = 0;
    static bool wasLinked = false;
    const bool isLinked = linked(now);

    // A の長押しで設定モードに入る / 戻る。短く押したときは、通常は顔の上下、設定モードでは上限を変える
    if (M5.BtnA.wasHold()) {
        setupMode = !setupMode;
        sendAtMs = now;  // すぐ描き直す
    } else if (M5.BtnA.wasClicked()) {
        if (setupMode) {
            stepLimit(strider_remote::LIMIT_STEP, isLinked);
        } else {
            look = min(look + LOOK_STEP, LOOK_MAX);
            lookTouched = true;
        }
        sendAtMs = now;
    }
    if (M5.BtnB.wasClicked()) {
        if (setupMode) {
            stepLimit(-strider_remote::LIMIT_STEP, isLinked);
        } else {
            look = max(look - LOOK_STEP, 0);
            lookTouched = true;
        }
        sendAtMs = now;
    }
    // 本体の返事の上限が送った値になったら、送るのをやめる
    if (pendingLimit > 0 && isLinked && snapshot().status.limit == pendingLimit) {
        pendingLimit = -1;
    }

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
        if (setupMode) {
            drawSetupScreen(now, isLinked);
        } else {
            drawMainScreen(now, isLinked);
        }
    }
    delay(5);
}
