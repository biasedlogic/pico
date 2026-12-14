/*
  keypad.c - 串口手轮 (MPG)

  PI_CNC 私有实现, 走第二串口流 (KEYPAD_STREAM, 见 my_machine.h)。
  链路是单向 RS232, 发送端 STM32F030F4P6, 板端只收。帧格式见 mpg_proto.h。

  分两层:

    链路层  keypad_enqueue_keycode()  UART1 中断里逐字节调用。拆帧、校 CRC,
            再和上一帧比: 连续就把格数差累加起来; 不连续 (断线恢复、手轮复位、
            换轴/倍率/ON 档、数据不可信) 就开一个新 epoch, 从零重新累加。
            发送端发的是绝对计数, 前台只要最新的累计值, 所以不需要字节队列,
            中断里也不挂任务。

    运动层  mpg_poll()  systick 任务, 每 1ms 一次: 取格数 -> 更新目标 -> 下发 jog。

  运动的做法参考 LinuxCNC motion/axis.c 的 jogwheel:

    手轮格数累加成一个绝对目标 (机床坐标, 单位: 步), 每次把规划器终点到目标
    之间的一段用 "$J=G91G21<轴><增量>F<速度>" 经 grbl.enqueue_gcode() 下发。
    目标记在插件里, 被取消、被截断之后都能从规划器终点重新对齐。
    发增量而不发 G53 绝对目标: 主循环先处理完上位机的输入才执行这条命令, 万一
    上位机的运动 (G0、$J、$H 等) 先进了规划器, 绝对目标会把机床拉回旧位置,
    增量最多多走这一小段。上位机输入缓冲里有数据时也先不发。
    不能在这里直接调 gc_execute_block()/mc_line(): 本任务是从
    protocol_execute_realtime() 里调进来的, 而 mc_line() 自己也会调它, 会重入。
    enqueue_gcode() 只是把命令放进单槽 xcommand, 由主循环在两行之间执行。

    规划器里只放 "刹车距离 + 约 100ms 行程", 剩下的分批补发。100ms 是 grblHAL
    步进段缓冲提前定稿的运动 (9 段 x 10ms), 放少了中高速会一顿一顿。
    这样反转或松手时最多走完这一小段就停, 不需要 jog cancel。

    $1001 = 0  速度模式 (默认): 目标最多领先当前位置 vmax²/2a + vmax x 100ms,
                                多转的格数丢掉, 手轮一停机床就停。
            1  位置模式: 每格都走完, 跟不上的部分记在这里分批补发。

    断线、OFF 档、换轴、换倍率、手轮复位: 还没发下去的部分全部丢掉。
    只在 Idle、手轮自己发起的 Jog、手动换刀时动作。规划器终点被别人改了
    (上位机 jog、jog 取消、复位) 就让出, 过后重新对齐。
    从 Cycle/Hold/Alarm 等状态回到 Idle 后, 要连续 Idle 500ms 才响应手轮:
    程序中途短暂回到 Idle 时手轮被碰一下会插进一段 jog, 下一行 G 代码
    报 error:9, 而 $1000=0 时这一行会被静默跳过。
*/

#include "driver.h"

#if KEYPAD_ENABLE == 2

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "keypad.h"
#include "mpg_proto.h"

#include "grbl/hal.h"
#include "grbl/gcode.h"
#include "grbl/nuts_bolts.h"
#include "grbl/planner.h"
#include "grbl/report.h"
#include "grbl/state_machine.h"
#include "grbl/task.h"

#define KEYPAD_VERSION "2.0"

#define MPG_LINK_TIMEOUT_MS  200    // 这么久收不到有效帧算断线
#define MPG_MAX_GAP_FRAMES   20     // 前后两帧有效帧之间最多丢这么多帧, 再多就重设基准
#define MPG_MAX_CLICKS_FRAME 60     // 每 10ms 超过 60 格 (每秒 60 圈) 不可能, 当作坏数据
#define MPG_IDLE_GUARD_MS    500    // 离开 Cycle 等状态后要连续 Idle 这么久才响应手轮
#define MPG_CMD_TIMEOUT_MS   100    // jog 发出后这么久还没进规划器, 当作被拒绝
#define MPG_CMD_INTERVAL_MS  5      // 两条 jog 之间的最小间隔
#define MPG_PLANNER_RESERVE  8      // 规划器空块少于这个数就不发, 保证 mc_line() 不会卡住主循环
#define MPG_VEL_WINDOW       8      // 手轮速度取最近 8 帧 (约 80ms) 平均
#define MPG_K_FF             1.25f  // 进给 = 手轮速度 x 1.25, 让机床追得上手轮
#define MPG_T_CATCH_S        0.1f   // 欠下的距离按 0.1s 追完来定进给
#define MPG_F_MIN_CPS        100.0f // 进给下限按每秒 100 格算, 单格一帧内走完

// 步进段缓冲提前定稿的时长 (9 段 x 10ms) 再加一帧
#define MPG_T_COMMIT_S ((float)(SEGMENT_BUFFER_SIZE - 1) / (float)ACCELERATION_TICKS_PER_SECOND + MPG_FRAME_PERIOD_MS / 1000.0f)

// 倍率档 -> 每格距离, mm, 旋转轴为度。3 = 发送端没读到倍率档, 按最细档
static const float step_mm[4] = { 1.0f, 0.1f, 0.01f, 0.01f };

static on_report_options_ptr on_report_options;

// ---------------- 链路层, UART1 中断 ----------------

// 中断写、前台读, 前台用 serial 前后比对拿一致的副本, 见 link_read()
typedef struct {
    uint32_t serial;  // 每收到一帧有效帧 +1
    uint32_t last_ms; // 最近一帧有效帧的时刻
    uint32_t epoch;   // 每次不连续 +1
    int32_t  clicks;  // 本 epoch 累计的格数
    uint32_t frames;  // 本 epoch 经过的帧数, 按帧序号算, 含丢掉的帧
    uint8_t  state;   // 最近一帧的 STATE 字节
} link_t;

static volatile link_t mpg_link;

static struct {
    uint8_t buf[MPG_FRAME_LEN];
    uint_fast8_t len;
    bool prev_ok;     // 下面三个是上一帧有效帧的内容
    uint8_t seq;
    uint8_t state;
    uint16_t count;
} rx;

// 缓冲里的 8 字节是不是一帧有效帧
static inline __attribute__((always_inline)) bool rx_frame_ok (void)
{
    uint8_t state = rx.buf[5];

    return mpg_crc16(rx.buf, MPG_FRAME_LEN - 2) == (rx.buf[6] | (rx.buf[7] << 8)) &&
            !(state & MPG_ST_RESERVED) && (state & MPG_ST_AXIS_MASK) <= MPG_AXIS_MAX;
}

// 和上一帧比: 连续就累加格数, 否则开新 epoch
static ISR_CODE void ISR_FUNC(rx_frame)(void)
{
    uint32_t now = hal.get_elapsed_ticks();
    uint8_t seq = rx.buf[2], state = rx.buf[5];
    uint16_t count = rx.buf[3] | (rx.buf[4] << 8);
    uint8_t dseq = seq - rx.seq;
    int16_t dcnt = (int16_t)(count - rx.count);
    uint32_t acnt = dcnt < 0 ? -dcnt : dcnt;

    if(rx.prev_ok && now - mpg_link.last_ms <= MPG_LINK_TIMEOUT_MS &&
        dseq >= 1 && dseq <= MPG_MAX_GAP_FRAMES &&
         state == rx.state && !(state & MPG_ST_BOOT) &&
          acnt <= (uint32_t)MPG_MAX_CLICKS_FRAME * dseq) {
        mpg_link.clicks += dcnt;
        mpg_link.frames += dseq;
    } else {
        mpg_link.epoch++;
        mpg_link.clicks = 0;
        mpg_link.frames = 0;
    }

    rx.prev_ok = true;
    rx.seq = seq;
    rx.count = count;
    rx.state = state;

    mpg_link.state = state;
    mpg_link.last_ms = now;
    mpg_link.serial++;
}

// 帧头或 CRC 不对: 扔掉第一个字节, 往后找下一个 0xA5 重新对齐, 剩下的字节不丢
static ISR_CODE void ISR_FUNC(rx_resync)(void)
{
    uint_fast8_t i, n;

    do {
        for(i = 1; i < rx.len && rx.buf[i] != MPG_SYNC; i++);
        for(n = 0; i < rx.len; i++)
            rx.buf[n++] = rx.buf[i];
        rx.len = n;
    } while(rx.len >= 2 && rx.buf[1] != MPG_VERSION);
}

/*
   返回 true 表示这个字节已被吃掉, 不再交给 grblHAL 的实时命令处理器。
   二进制协议必须这样, 否则载荷里出现的 0x18(软复位)、0x85(jog cancel)
   之类会被误当成命令执行。
*/
static ISR_CODE bool ISR_FUNC(keypad_enqueue_keycode)(char c)
{
    if(rx.len || (uint8_t)c == MPG_SYNC) {

        rx.buf[rx.len++] = (uint8_t)c;

        if(rx.len == 2 && rx.buf[1] != MPG_VERSION)
            rx_resync();
        else if(rx.len == MPG_FRAME_LEN) {
            if(rx_frame_ok()) {
                rx_frame();
                rx.len = 0;
            } else
                rx_resync();
        }
    }

    return true;
}

// 拿一份一致的 mpg_link 副本: 读的过程中被中断改过就重读
static void link_read (link_t *l)
{
    uint32_t serial;

    do {
        serial = mpg_link.serial;
        l->last_ms = mpg_link.last_ms;
        l->epoch = mpg_link.epoch;
        l->clicks = mpg_link.clicks;
        l->frames = mpg_link.frames;
        l->state = mpg_link.state;
    } while(serial != mpg_link.serial);

    l->serial = serial;
}

// ---------------- 运动层, systick 任务 ----------------

static struct {
    uint32_t epoch;           // 已处理到的 epoch
    int32_t  clicks;          // 本 epoch 已处理的格数
    uint32_t frames;          // 本 epoch 已处理的帧数
    uint32_t busy_ms;         // 最近一次处在手轮不能动的状态的时刻
    int_fast8_t axis;         // 当前轴, -1 = 无
    bool     valid;           // 目标已和规划器对齐
    bool     own_jog;         // 当前的 Jog 状态是手轮发起的
    int32_t  origin;          // 目标 = origin + sum 格 x 每格步数, 格数单独存, 避免小数累积误差
    int32_t  sum;
    int32_t  target;          // 目标, 步, 机床坐标
    int32_t  sent;            // 最后一条已进规划器的 jog 终点
    bool     pending;         // 有一条 jog 还在 xcommand 里没执行
    uint8_t  pending_axis;
    int32_t  pending_end;
    uint32_t cmd_ms;          // 最后一次发 jog 的时刻
    int16_t  vel_clicks[MPG_VEL_WINDOW];
    uint8_t  vel_frames[MPG_VEL_WINDOW];
    uint_fast8_t vel_idx;
} mpg = { .axis = -1 };

// 规划器里排队运动的终点, 步
static int32_t plan_end (uint_fast8_t axis)
{
    return lroundf(plan_get_position()[axis] * settings.axis[axis].steps_per_mm);
}

static void wheel_speed_add (int32_t clicks, uint32_t frames)
{
    mpg.vel_clicks[mpg.vel_idx] = (int16_t)constrain(clicks, INT16_MIN, INT16_MAX);
    mpg.vel_frames[mpg.vel_idx] = (uint8_t)min(frames, 255);
    mpg.vel_idx = (mpg.vel_idx + 1) % MPG_VEL_WINDOW;
}

// 手轮速度, 格/秒, 最近 MPG_VEL_WINDOW 帧的平均
static float wheel_speed (void)
{
    int32_t clicks = 0;
    uint32_t frames = 0;

    for(uint_fast8_t i = 0; i < MPG_VEL_WINDOW; i++) {
        clicks += mpg.vel_clicks[i];
        frames += mpg.vel_frames[i];
    }

    return frames ? fabsf((float)clicks) * 1000.0f / (float)(frames * MPG_FRAME_PERIOD_MS) : 0.0f;
}

// 重新对齐: 目标 = 规划器终点, 之前没发下去的全部丢掉
static void mpg_resync (uint_fast8_t axis)
{
    mpg.sent = mpg.target = mpg.origin = plan_end(axis);
    mpg.sum = 0;
    memset(mpg.vel_clicks, 0, sizeof(mpg.vel_clicks));
    memset(mpg.vel_frames, 0, sizeof(mpg.vel_frames));
    mpg.valid = true;
}

// 轴已回零且启用了软限位或 jog 限位时, 目标钳在工作范围内, 两头各往里留 1 步防舍入越界
static int32_t soft_limit (uint_fast8_t axis, int32_t target, float spm)
{
    if((sys.homed.mask & bit(axis)) && settings.axis[axis].max_travel < -0.0f &&
        ((sys.soft_limits.mask & bit(axis)) || settings.limits.flags.jog_soft_limited)) {

        int32_t lo = (int32_t)ceilf(sys.work_envelope.min.values[axis] * spm) + 1;
        int32_t hi = (int32_t)floorf(sys.work_envelope.max.values[axis] * spm) - 1;

        if(lo <= hi)
            target = constrain(target, lo, hi);
    }

    return target;
}

// $J=G91G21X-0.1250F1500: 增量 jog。增量 = 目标 - G 代码解析器当前位置,
// 解析器 (gcode.c 里 G91 的处理) 把增量加回去正好落在目标步上。
// 小数部分用整数运算格式化, 不经过 float
static bool send_jog (uint_fast8_t axis, int32_t end, float spm, float feed)
{
    char cmd[48];
    int64_t v = llround(((double)end / (double)spm - (double)gc_state.position[axis]) * 10000.0);
    uint64_t u = v < 0 ? -v : v;
    uint32_t f = (uint32_t)ceilf(feed * 60.0f);

    snprintf(cmd, sizeof(cmd), "$J=G91G21%s%s%lu.%04luF%lu", axis_letter[axis], v < 0 ? "-" : "",
              (unsigned long)(u / 10000), (unsigned long)(u % 10000), (unsigned long)max(f, 1));

    return grbl.enqueue_gcode(cmd);
}

static void mpg_poll (void *data)
{
    link_t l;
    uint32_t now = hal.get_elapsed_ticks();

    link_read(&l);

    // 自上次以来的格数和帧数。基准不连续时没发下去的部分丢掉
    if(l.epoch != mpg.epoch) {
        mpg.epoch = l.epoch;
        mpg.clicks = 0;
        mpg.frames = 0;
        mpg.valid = false;
    }

    int32_t clicks = l.clicks - mpg.clicks;
    uint32_t frames = l.frames - mpg.frames;

    mpg.clicks = l.clicks;
    mpg.frames = l.frames;

    // 选中的轴。断线、OFF 档、手轮刚复位、没选轴都算没有
    int_fast8_t axis = -1;

    if(l.serial && now - l.last_ms <= MPG_LINK_TIMEOUT_MS && (l.state & (MPG_ST_ON|MPG_ST_BOOT)) == MPG_ST_ON) {
        uint_fast8_t code = l.state & MPG_ST_AXIS_MASK;
        if(code != MPG_AXIS_NONE && code <= N_AXIS)
            axis = code - 1;
    }

    if(axis != mpg.axis) {
        mpg.axis = axis;
        mpg.valid = false;
    }

    // 上一条 jog 进规划器了没有
    if(mpg.pending) {
        if(plan_end(mpg.pending_axis) == mpg.pending_end) {
            mpg.pending = false;
            mpg.sent = mpg.pending_end;
        } else if(now - mpg.cmd_ms > MPG_CMD_TIMEOUT_MS) {
            mpg.pending = false;
            mpg.valid = false; // 被拒绝了, 或者主循环一直没空执行: 重新对齐
        }
    }

    // 除了 Idle、手动换刀、手轮自己发起的 Jog, 其余状态手轮都不能动。
    // sys.suspend: jog 正被取消, 这时再发 jog 会在取消完成后照旧执行
    sys_state_t state = state_get();

    if((state == STATE_IDLE || state == STATE_TOOL_CHANGE) && !mpg.pending)
        mpg.own_jog = false;

    if(sys.suspend || !(state == STATE_IDLE || state == STATE_TOOL_CHANGE || (state == STATE_JOG && mpg.own_jog))) {
        mpg.busy_ms = now;
        mpg.valid = false;
    }

    if(axis < 0 || now - mpg.busy_ms < MPG_IDLE_GUARD_MS)
        return; // 这段时间转的格数丢掉

    float spm = settings.axis[axis].steps_per_mm;
    float vmax = settings.axis[axis].max_rate / 60.0f;          // mm/s
    float accel = settings.axis[axis].acceleration / 3600.0f;   // mm/s², 设置里存的是 mm/min²

    if(!(spm > 0.0f && vmax > 0.0f && accel > 0.0f))
        return;

    if(!mpg.valid) {
        if(!mpg.pending)
            mpg_resync(axis); // 从规划器终点重新起算, 这一次的格数丢掉
        return;
    }

    int32_t end = plan_end(axis), pos = sys.position[axis];

    // 规划器终点被别人改了 (上位机 jog、jog 取消、复位): 让出, 过后重新对齐
    if(!mpg.pending && end != mpg.sent) {
        mpg.valid = false;
        mpg.busy_ms = now;
        return;
    }

    // 格数 -> 目标
    float step = step_mm[(l.state & MPG_ST_MULT_MASK) >> MPG_ST_MULT_SHIFT];

    if(frames)
        wheel_speed_add(clicks, frames);

    if(clicks) {

        mpg.sum += clicks;

        int32_t target = mpg.origin + (int32_t)lround((double)mpg.sum * step * spm);
        int32_t t = soft_limit(axis, target, spm);

        if(settings.my_shezhi_1001 == 0) { // 速度模式: 最多领先当前位置这么多, 多转的丢掉
            int32_t lead = (int32_t)((vmax * vmax / (2.0f * accel) + vmax * MPG_T_COMMIT_S) * spm);
            t = constrain(t, pos - lead, pos + lead);
        }

        if(t != target) { // 被截掉的格数丢掉, 这样反转时立刻有反应
            mpg.origin = t;
            mpg.sum = 0;
        }

        mpg.target = t;
    }

    // 下发。规划器里最多放 "刹车距离 + 定稿时长内的行程", 剩下的以后再补。
    // 上位机输入缓冲里有数据时先不发: 主循环会先执行上位机的命令, 等它进了规划器,
    // 上面的 "规划器终点被别人改了" 就会让出
    if(mpg.pending || mpg.target == end || now - mpg.cmd_ms < MPG_CMD_INTERVAL_MS ||
        plan_get_block_buffer_available() < MPG_PLANNER_RESERVE ||
         (hal.stream.get_rx_buffer_count && hal.stream.get_rx_buffer_count()))
        return;

    float backlog = fabsf((float)(mpg.target - pos)) / spm;
    float feed = max(MPG_K_FF * wheel_speed() * step, backlog / MPG_T_CATCH_S);

    feed = min(max(feed, MPG_F_MIN_CPS * step), vmax);

    int32_t queue = max((int32_t)((feed * feed / (2.0f * accel) + feed * MPG_T_COMMIT_S) * spm), 1);
    int32_t next;

    if(mpg.target > end) {
        if((next = min(mpg.target, pos + queue)) <= end)
            return;
    } else if((next = max(mpg.target, pos - queue)) >= end)
        return;

    if(send_jog(axis, next, spm, feed)) {
        mpg.pending = mpg.own_jog = true;
        mpg.pending_axis = axis;
        mpg.pending_end = next;
        mpg.cmd_ms = now;
    }
}

static void onReportOptions (bool newopt)
{
    on_report_options(newopt);

    if(!newopt)
        report_plugin("MPG handwheel", KEYPAD_VERSION);
}

bool keypad_init (void)
{
    if(stream_open_instance(KEYPAD_STREAM, MPG_BAUDRATE, keypad_enqueue_keycode, "MPG handwheel") == NULL)
        return false;

    on_report_options = grbl.on_report_options;
    grbl.on_report_options = onReportOptions;

    return task_add_systick(mpg_poll, NULL);
}

#endif // KEYPAD_ENABLE == 2
