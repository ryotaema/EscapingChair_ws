// 指令 → ドライバ入力 の判断（ハードに依存しない．PC 上でテストする）．
// Pico が自分で守ること（protocol.md）:
//   入力の切り替え間隔，方向は止まってから切り替える，速度指令のクランプ，
//   アラーム中は運転しない，通信断で止める，復帰後は 0 の指令が来るまで動かない．
#pragma once
#include <stdbool.h>
#include <stdint.h>

// モーターの番号（STATUS の並びと同じ）
enum { M_DRV_L = 0, M_DRV_R = 1, M_SHT_A = 2, M_SHT_B = 3, M_COUNT = 4 };

// 時間のしきい値 [ms]（protocol.md で [未定] のもの．実機で決める）
#define CTL_CMD_TIMEOUT_MS 200    // CMD_DRIVE が来なければ減速停止
#define CTL_SWITCH_GAP_MS 10      // 入力を切り替える間隔
#define CTL_DIR_STOP_MS 100       // SPEED がこの時間来なければ「止まった」（方向切り替え用）
#define CTL_RESET_STOP_MS 200     // アラーム解除を受け付ける条件
#define CTL_RESET_PULSE_MS 20     // ALARM-RESET を ON にしておく時間
#define CTL_MV_MAX 4700           // 速度指令の上限．BLH は 3000 r/min まで（約 4.7 V）．5 V を超えるとドライバが壊れるおそれ
#define CTL_INT_VR_MV 3300        // 左右ともこれを超える指令なら，ドライバの内部速度設定器（つまみ）の速さで走る
#define CTL_SERVO_MIN_US 500
#define CTL_SERVO_MAX_US 2500
#define CTL_CYL_GAP_MS 100       // 電動シリンダの向きを変えるときに止めておく時間
#define CTL_CYL_BRAKE_MS 300     // 止めたあとブレーキ（H/H）にしておく時間．そのあと停止（L/L）

// 電圧のしきい値 [mV]（仮）
#define CTL_ESTOP_BAT_MIN_MV 15000  // 遮断の前がこれ以上で
#define CTL_ESTOP_SW_MAX_MV 5000    // 後ろがこれ未満なら非常停止中
#define CTL_POWER_ON_MV 18000       // 後ろがこれ以上ならドライバに電源が来ている

// STATUS の state ビット
#define ST_ESTOP (1u << 0)
#define ST_DRIVE_POWER (1u << 1)
#define ST_CMD_TIMEOUT (1u << 2)
#define ST_WAIT_ZERO (1u << 3)
#define ST_DIR_CHANGING (1u << 4)
#define ST_PZ (1u << 5)
#define ST_ALARM_RESETTING (1u << 6)
#define ST_CYL_MOVING (1u << 7)   // 電動シリンダを動かしている

#define DRIVE_FLAG_BRAKE 0x01

#define SHOOT_STOP 0   // 減速停止
#define SHOOT_RUN 1
#define SHOOT_BRAKE 2  // 瞬時停止．シューターの RUN/BRAKE は基板で常に ON なので減速停止と同じ

// 毎周期の入力（ハードから読んだもの）
typedef struct {
    uint32_t now_ms;
    bool alarm[M_COUNT];        // true = アラーム（または断線・電源なし）
    uint32_t idle_ms[M_COUNT];  // 最後の SPEED パルスからの時間（飽和）
    uint16_t v_sw_mv;           // 駆動電池（遮断の後ろ）
    uint16_t v_bat_mv;          // 駆動電池（遮断の前）
    bool pz;                    // PZ-M11 が検出中
} ctl_in_t;

// 毎周期の出力（true = ドライバ入力 ON）
typedef struct {
    bool start[2], run[2], cw[2];  // 走行 L，R
    uint16_t dac_mv[2];
    bool sht_start;                // シューター 2 台共通（RUN/BRAKE は基板で常に ON）
    bool int_vr;                   // 走行 2 台の INT.VR/EXT（true = つまみの速さ）
    bool alarm_reset;              // 4 台共通
    uint16_t servo_us;             // 0 = パルスを出さない
    bool cyl_in1, cyl_in2;         // 電動シリンダ（TB6643KQ の入力）．片方だけ true = その向きに動かす，両方 = ブレーキ
    uint8_t cyl_duty;              // 動かすときの速さ [%]（100 = いっぱい）．駆動とブレーキを交互にする
} ctl_out_t;

typedef struct {
    bool start, cw, dir_changing;
    uint32_t t_start_off;  // START を最後に OFF にした時刻
    uint32_t t_cw;         // CW/CCW を最後に切り替えた時刻
    uint32_t t_start_on;   // START を最後に ON にした時刻
} ctl_motor_t;

typedef struct {
    // 受けた指令
    bool have_cmd;
    uint32_t t_last_cmd;
    uint8_t ack_seq;
    int16_t cmd_mv[2];
    bool brake;
    uint8_t shoot_mode;
    uint16_t servo_us;
    uint8_t cyl_want;      // CYL_STOP / CYL_EXTEND / CYL_RETRACT
    uint16_t cyl_ms;       // 動かす時間（0 = 次の指令まで．端では自動で止まる）
    bool cyl_restart;      // 新しい指令が来た（時間を測り直す）
    uint8_t cyl_duty;      // 速さ [%]
    uint8_t cyl_dir;       // 今出している向き
    uint32_t cyl_t_end, cyl_t_stop;
    // 状態
    bool timeout, wait_zero, estop, drive_power, pz;
    uint8_t alarm_bits;
    ctl_motor_t m[2];
    bool sht_start;
    bool int_vr;
    uint32_t t_int_vr;     // INT.VR/EXT を最後に切り替えた時刻
    uint32_t t_sht_off;
    uint8_t rst_phase;  // 0 = なし，1 = START OFF 待ち，2 = RESET ON，3 = 後の待ち
    uint32_t t_rst;
    uint32_t last_idle_ms[M_COUNT];
} ctl_t;

void ctl_init(ctl_t *c, uint32_t now_ms);
void ctl_on_drive(ctl_t *c, uint32_t now_ms, uint8_t seq, int16_t l_mv, int16_t r_mv, uint8_t flags);
void ctl_on_shoot(ctl_t *c, uint8_t mode);
void ctl_on_servo(ctl_t *c, uint16_t pulse_us);
// 電動シリンダ．伸ばす量は時間で決める（約 100 mm/s）．
#define CYL_STOP 0
#define CYL_EXTEND 1
#define CYL_RETRACT 2
// action の向きに ms だけ，duty [%] の速さで動かす（ms = 0 は次の指令まで，duty = 0 は 100 と同じ）．
// 通信断・非常停止で止める．
void ctl_on_cyl(ctl_t *c, uint8_t action, uint16_t ms, uint8_t duty);
// 4 台とも止まっていれば受け付けて true．
bool ctl_on_alarm_reset(ctl_t *c, uint32_t now_ms);
void ctl_step(ctl_t *c, const ctl_in_t *in, ctl_out_t *out);
uint8_t ctl_state_bits(const ctl_t *c);
