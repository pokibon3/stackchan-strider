// Stackchan Strider と専用リモコン(remote/)の間の ESP-NOW のやり取り。本体とリモコンの両方がこのファイルを使う。
//
//  - リモコン → 本体(RemoteCommand): 0.1 秒ごとに送る。スティックを動かしていなくても送り続ける
//    (本体は 0.9 秒途切れると止まる)。本体を見つけるまでは全員宛て、見つけたらその本体宛てに送る
//  - 本体 → リモコン(RemoteStatus): 指令を受け取るたびに、送ってきたリモコンへ返す(0.2 秒に 1 回まで)。
//    リモコンは返事が来なければ、チャンネルを 1〜13 の順に変えて本体を探す
//
// どちらも ESP-NOW のデータをそのまま送る(Espressif の esp-now コンポーネントのヘッダーは付けない)。
#pragma once
#include <stdint.h>

namespace strider_remote {

constexpr uint8_t VERSION = 2;
constexpr uint8_t LOOK_KEEP = 0xFF;  // RemoteCommand::look がこの値なら、顔の上下は変えない
constexpr uint8_t LIMIT_KEEP = 0;  // RemoteCommand::limit がこの値なら、歩く速さの上限は変えない
constexpr uint8_t LIMIT_MIN = 20, LIMIT_MAX = 100, LIMIT_STEP = 10;  // 歩く速さの上限 [%](本体の設定と同じ範囲)

struct __attribute__((packed)) RemoteCommand {
    char magic[4];  // "STRC"
    uint8_t version;
    int8_t x;  // スティックの倒れ(-100〜100。右が正)
    int8_t y;  // スティックの倒れ(-100〜100。上が正)
    uint8_t look;  // 顔の上下 [°](0〜60)。LOOK_KEEP なら変えない
    uint8_t limit;  // 歩く速さの上限 [%](LIMIT_MIN〜LIMIT_MAX)。LIMIT_KEEP なら変えない。
                    // リモコンは、本体の返事の limit がこの値になるまで送り続ける(本体は、変わったときだけ保存する)
    uint8_t seq;  // 送るたびに 1 増やす
};

struct __attribute__((packed)) RemoteStatus {
    char magic[4];  // "STRS"
    uint8_t version;
    int8_t drive;  // 0 停止 / 1 前進 / -1 後退 / 2 右に旋回 / -2 左に旋回 / 3 旋回の調整中
    uint8_t calib;  // 旋回の調整(0 まだ / 1 調整中 / 2 済み / 3 失敗)
    uint8_t limit;  // 歩く速さの上限 [%]
    uint16_t millivolt;  // 本体の電池の電圧 [mV]
    uint8_t channel;  // 本体がいま使っているチャンネル
};

inline bool isCommand(const uint8_t* data, int len) {
    return len == sizeof(RemoteCommand) && data[0] == 'S' && data[1] == 'T' && data[2] == 'R' && data[3] == 'C' && data[4] == VERSION;
}

inline bool isStatus(const uint8_t* data, int len) {
    return len == sizeof(RemoteStatus) && data[0] == 'S' && data[1] == 'T' && data[2] == 'R' && data[3] == 'S' && data[4] == VERSION;
}

}  // namespace strider_remote
