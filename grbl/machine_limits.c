/*
  machine_limits.c - 限位开关处理与回零循环执行相关代码

  grblHAL 的组成部分

  版权所有 (c) 2017-2025 Terje Io
  版权所有 (c) 2012-2016 Sungeun K. Jeon，代表 Gnea Research LLC
  版权所有 (c) 2009-2011 Simen Svale Skogsrud

  grblHAL 是自由软件：你可以依据自由软件基金会发布的
  GNU 通用公共许可证的条款，重新分发和/或修改本软件。
  你可以选择遵循该许可证的第 3 版，
  或任何后续版本。

  发布 grblHAL 是希望它能发挥作用，
  但不提供任何担保，甚至不包含
  适销性或特定用途适用性的默示担保。
  详情请参阅 GNU 通用公共许可证。

  你应当已随 grblHAL 收到一份 GNU 通用公共许可证副本。
  如果没有，请参阅 <http://www.gnu.org/licenses/>。
*/

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "hal.h"
#include "nuts_bolts.h"
#include "protocol.h"
#include "motion_control.h"
#include "machine_limits.h"
#include "tool_change.h"
#include "state_machine.h"
#ifdef KINEMATICS_API
#include "kinematics.h"
#endif

#include "config.h"

static coord_data_t homing_pulloff = {0};

// 将所有限位开关输入按位或合并。
ISR_CODE axes_signals_t ISR_FUNC(limit_signals_merge)(limit_signals_t signals)
{
    axes_signals_t state;

    state.mask = signals.min.mask | signals.min2.mask | signals.max.mask | signals.max2.mask;

    return state;
}

// 将回零开关输入按位或合并（通常取自 limits.min 和 limits.min2）。
ISR_CODE static axes_signals_t ISR_FUNC(homing_signals_select)(home_signals_t signals, axes_signals_t auto_square, squaring_mode_t mode)
{
    axes_signals_t state;

    switch(mode) {

        case SquaringMode_A:
            signals.a.mask &= ~auto_square.mask;
            break;

        case SquaringMode_B:
            signals.b.mask &= ~auto_square.mask;
            break;

        default:
            break;
    }

    state.mask = signals.a.mask | signals.b.mask;

    return state;
}

// 这是用于处理硬限位功能的限位引脚电平变化中断。限位开关的触点抖动
// 可能引发误读、重复触发中断等问题。
// 只要开关触发，就应视为发生了异常并进行处理，
// 即使此时限位开关实际上正在释放。无法可靠判断抖动引脚的状态，
// 因为微控制器检测到引脚电平变化时并不会保留相应的状态信息。
// 如果在中断服务程序中轮询引脚，
// 开关抖动可能导致无法读到正确状态。
ISR_CODE void ISR_FUNC(limit_interrupt_handler)(limit_signals_t state) // 默认的限位引脚电平变化中断处理程序。
{
    // 如果已处于报警状态，或正在处理报警，则忽略限位开关。
    // 进入报警状态时，grblHAL 应已复位或即将强制复位，因此运动规划器
    // 和输入流缓冲区中的待执行运动都会被清除，新发送的程序块也会被禁止执行，
    // 直到执行回零循环或解除锁定命令。这样，当限位开关在复位后仍持续触发时，
    // 用户可以禁用硬限位设置，再移动相应轴。

#if N_AXIS > 3
    if((limit_signals_merge(state).value & sys.hard_limits.mask) == 0)
        return;
#endif

    memcpy(&sys.last_event.limits, &state, sizeof(limit_signals_t));

    if (!(state_get() & (STATE_ALARM|STATE_ESTOP)) && !sys.rt_exec_alarm) {

      #if HARD_LIMIT_FORCE_STATE_CHECK
        // 检查限位引脚状态。
        if (limit_signals_merge(state).value) {
            mc_reset(); // 立即中止系统运行。
            system_set_exec_alarm(Alarm_HardLimit); // 标记硬限位严重异常事件。
        }
      #else
        mc_reset(); // 立即中止系统运行。
        system_set_exec_alarm(Alarm_HardLimit); // 标记硬限位严重异常事件。
      #endif
    }
}

// 为已回零的轴建立工作范围，用于软限位和点动限位处理。
// 启用硬限位时，将可用行程缩减相应的回退距离，以免触发限位开关。
void limits_set_work_envelope (void)
{
    uint_fast8_t idx = N_AXIS;

    do {
        if(sys.homed.mask & bit(--idx)) {

            float pulloff = settings.limits.flags.hard_enabled && bit_istrue(sys.homing.mask, bit(idx)) ? homing_pulloff.values[idx] : 0.0f;

            if(settings.homing.flags.force_set_origin) {
                if(bit_isfalse(settings.homing.dir_mask.value, bit(idx))) {
                    sys.work_envelope.min.values[idx] = settings.axis[idx].max_travel + pulloff;
                    sys.work_envelope.max.values[idx] = 0.0f;
                } else {
                    sys.work_envelope.min.values[idx] = 0.0f;
                    sys.work_envelope.max.values[idx] = - (settings.axis[idx].max_travel + pulloff);
                }
            } else {
                sys.work_envelope.min.values[idx] = settings.axis[idx].max_travel + pulloff;
                sys.work_envelope.max.values[idx] = - pulloff;
            }
        } else
            sys.work_envelope.min.values[idx] = sys.work_envelope.max.values[idx] = 0.0f;
    } while(idx);
}

#ifndef KINEMATICS_API

// 根据已完成回零的限位开关设置对应轴的机器坐标，不更新未回零的轴。
// 注意：settings.axis[].max_travel 以负值存储。
void limits_set_machine_positions (axes_signals_t cycle, bool add_pulloff)
{
    uint_fast8_t idx = N_AXIS;

    if(settings.homing.flags.force_set_origin) {
        do {
            if(cycle.mask & bit(--idx)) {
                sys.position[idx] = 0;
                sys.home_position[idx] = 0.0f;
            }
        } while(idx);
    } else do {
        if(cycle.mask & bit(--idx)) {
            sys.home_position[idx] = bit_istrue(settings.homing.dir_mask.value, bit(idx))
                                      ? settings.axis[idx].max_travel + (add_pulloff ? homing_pulloff.values[idx] : -0.0f)
                                      : -(add_pulloff ? homing_pulloff.values[idx] : -0.0f);
            sys.position[idx] = lroundf(sys.home_position[idx] * settings.axis[idx].steps_per_mm);
        }
    } while(idx);
}

#endif

// 设置或获取回零回退距离。
coord_data_t *limits_homing_pulloff (coord_data_t *distance)
{
    if(distance)
        memcpy(&homing_pulloff, distance, sizeof(coord_data_t));

    return &homing_pulloff;
}

// PI_CNC: 回零中的停止请求 (Ctrl-Y, 来自复位键或 ioSender 的停止按钮)
// 原版回零循环不响应 EXEC_STOP, 只能用复位立即切断脉冲.
// 这里改成: 先按暂停的方式强制减速, 停稳后再按"复位导致回零失败" (Alarm 6) 收尾.

// 收到停止请求时启动强制减速, 只启动一次. 写法同暂停 (state_machine.c)
static inline void homing_check_stop (bool *stopping)
{
    if(!*stopping && (sys.rt_exec_state & EXEC_STOP)) {
        *stopping = true;
        st_update_plan_block_parameters(false);
        sys.step_control.execute_hold = On;
    }
}

// 减速停稳后收尾
static bool homing_stopped (void)
{
    system_set_exec_alarm(Alarm_HomingFailReset);
    mc_reset();
    protocol_execute_realtime();
    return false;
}

// 在开始回零前，让轴回退以脱离已触发的回零开关。
// 目前仅用于自动校方轴。
static bool limits_pull_off (axes_signals_t axis, coord_data_t *distance, float scaling)
{
    uint_fast8_t n_axis = 0, idx = N_AXIS;
    coord_data_t target = {0};
    plan_line_data_t plan_data;

    plan_data_init(&plan_data);
    plan_data.condition.system_motion = On;
    plan_data.condition.no_feed_override = On;
    plan_data.line_number = DEFAULT_HOMING_CYCLE_LINE_NUMBER;

    system_convert_array_steps_to_mpos(target.values, sys.position);

    do {
        idx--;
        if(bit_istrue(axis.mask, bit(idx))) {
            n_axis++;
            if(bit_istrue(settings.homing.dir_mask.value, bit(idx)))
                target.values[idx] += distance->values[idx] * scaling;
            else
                target.values[idx] -= distance->values[idx] * scaling;
        }
    } while(idx);

    plan_data.feed_rate = settings.axis[0].homing_seek_rate * sqrtf(n_axis); // 调整合成速度，使各轴均以回退速度运动。
    plan_data.condition.coolant = gc_state.modal.coolant;

#ifdef KINEMATICS_API
    coord_data_t k_target;
    plan_buffer_line(kinematics.transform_from_cartesian(k_target.values, target.values), &plan_data);    // 绕过 mc_line()，直接规划回零运动。
#else
    plan_buffer_line(target.values, &plan_data);    // 绕过 mc_line()，直接规划回零运动。
#endif

    sys.step_control.flags = 0;                 // 清除现有标志，并
    sys.step_control.execute_sys_motion = On;   // 设置为执行回零运动。
    sys.homing_axis_lock.mask = axis.mask;

    st_prep_buffer();   // 根据新规划的运动块准备并填充步进段缓冲区。
    st_wake_up();       // 启动运动。

    bool stopping = false; // PI_CNC: 已收到停止请求, 正在减速

    while(true) {

        st_prep_buffer(); // 检查并准备步进段缓冲区。

        homing_check_stop(&stopping); // PI_CNC

        // 退出处理：此循环没有足够时间执行 protocol_execute_realtime()。
        if (sys.rt_exec_state & (EXEC_SAFETY_DOOR | EXEC_RESET | EXEC_CYCLE_COMPLETE)) {

            uint_fast16_t rt_exec = sys.rt_exec_state;

            // PI_CNC: 停止请求已减速停稳, 不能当成"退离完成"接着回零
            if (stopping && !(rt_exec & (EXEC_RESET | EXEC_SAFETY_DOOR)))
                return homing_stopped();

            // 回零失败条件：回零循环期间收到复位命令。
            if (rt_exec & EXEC_RESET)
                system_set_exec_alarm(Alarm_HomingFailReset);

            // 回零失败条件：安全门被打开。
            if (rt_exec & EXEC_SAFETY_DOOR)
                system_set_exec_alarm(Alarm_HomingFailDoor);

            // 回零失败条件：回退运动完成后，仍有回零开关处于触发状态。
            if (homing_signals_select(hal.homing.get_state(), (axes_signals_t){0}, SquaringMode_Both).mask & axis.mask)
                system_set_exec_alarm(Alarm_FailPulloff);

            if (sys.rt_exec_alarm) {
                mc_reset(); // 如果电机仍在运行，则停止电机。
                protocol_execute_realtime();
                return false;
            } else {
                // 回退运动完成，清除运动完成标志，避免再次处理。
                system_clear_exec_state_flag(EXEC_CYCLE_COMPLETE);
                break;
            }
        }

        grbl.on_execute_realtime(STATE_HOMING);
    }

    st_reset(); // 立即强制停止步进电机，并重置步进段缓冲区。

    sys.step_control.flags = 0; // 将步进控制恢复为正常运行模式。

    return true; // 注意：若运动失败，上面的代码已返回失败结果。
}

// 对本次回零循环中指定的轴执行回零，设置机器坐标位置，并在完成后执行回退动作，
// 使轴脱离限位开关。回零是一种特殊的运动过程，需要通过快速、非受控的停止
// 来确定限位开关的触发点。这些快速停止由系统级轴锁定掩码实现，
// 该掩码会阻止步进控制算法输出相应轴的步进脉冲。
// 回零运动通常会绕过正常运行时的运动执行流程。
// 注意：只有实时中止（abort）命令才能中断此过程。
static bool homing_cycle (axes_signals_t cycle, axes_signals_t auto_square)
{
    if (ABORTED) // 若已发出系统复位命令，则不执行回零。
        return false;

    int32_t initial_trigger_position = 0, autosquare_fail_distance = 0;
    uint_fast8_t n_cycle = (2 * settings.homing.locate_cycles + 1);
    uint_fast8_t step_pin[N_AXIS], n_active_axis, dual_motor_axis = 0;
    bool autosquare_check = false;
    float max_travel = 0.0f, homing_rate;
    homing_mode_t mode = HomingMode_Seek;
    axes_signals_t axislock, homing_state;
    home_signals_t signals_state;
    squaring_mode_t squaring_mode = SquaringMode_Both;
    coord_data_t distance, target;
    plan_line_data_t plan_data;
    rt_exec_t rt_exec, rt_exec_states = EXEC_SAFETY_DOOR|EXEC_RESET|EXEC_CYCLE_COMPLETE;
    bool stopping = false; // PI_CNC: 已收到停止请求, 正在减速

    // 初始化回零运动使用的规划数据结构。

    plan_data_init(&plan_data);
    plan_data.condition.system_motion = On;
    plan_data.condition.no_feed_override = On;
    plan_data.line_number = DEFAULT_HOMING_CYCLE_LINE_NUMBER;
    plan_data.condition.coolant = gc_state.modal.coolant;

    uint_fast8_t idx = N_AXIS;
    do {
        idx--;
        // 初始化步进引脚掩码。
#ifdef KINEMATICS_API
        step_pin[idx] = kinematics.limits_get_axis_mask(idx);
#else
        step_pin[idx] = bit(idx);
#endif
        // 根据 max_travel 设置目标距离，并乘以搜索倍率，确保能触发回零开关。
        // 注意：settings.axis[].max_travel 以负值存储。
        if(bit_istrue(cycle.mask, bit(idx))) {
#if N_AXIS > 3
            if(bit_istrue(settings.steppers.is_rotary.mask, bit(idx)))
                distance.values[idx] = (settings.axis[idx].max_travel < -0.0f ? settings.axis[idx].max_travel : -360.0f) * (-HOMING_AXIS_SEARCH_SCALAR);
            else
#endif
            distance.values[idx] = settings.axis[idx].max_travel * (-HOMING_AXIS_SEARCH_SCALAR);

            max_travel = max(max_travel, distance.values[idx]);

            if(bit_istrue(auto_square.mask, bit(idx)))
                dual_motor_axis = idx;
        }
    } while(idx);

    if(max_travel == 0.0f)
        return true;

    if((homing_rate = hal.homing.get_feedrate(cycle, HomingMode_Seek)) == 0.0f)
        return false;

    if(auto_square.mask) {
        float fail_distance = (-settings.homing.dual_axis.fail_length_percent / 100.0f) * settings.axis[dual_motor_axis].max_travel;
        fail_distance = min(fail_distance, settings.homing.dual_axis.fail_distance_max);
        fail_distance = max(fail_distance, settings.homing.dual_axis.fail_distance_min);
        autosquare_fail_distance = truncf(fail_distance * settings.axis[dual_motor_axis].steps_per_mm);
    }

    if(settings.status_report.when_homing)
        rt_exec_states |= EXEC_STATUS_REPORT;

    // 设置为搜索模式，以搜索速度接近并快速触发 cycle.mask 指定轴的限位开关。
    do {

        // 初始化并声明回零过程所需的变量。
        system_convert_array_steps_to_mpos(target.values, sys.position);
        axislock = (axes_signals_t){0};
        n_active_axis = 0;

        idx = N_AXIS;
        do {
            // 设置本次参与运动的轴的目标位置，并为计算回零速度做准备。
            if (bit_istrue(cycle.mask, bit(--idx))) {
                n_active_axis++;

#ifdef KINEMATICS_API
                kinematics.limits_set_target_pos(idx);
#else
                sys.position[idx] = 0;
#endif
                // 根据回零循环的轴掩码以及当前处于接近还是回退阶段，设置目标方向。
                if (bit_istrue(settings.homing.dir_mask.value, bit(idx)))
                    target.values[idx] = mode == HomingMode_Pulloff ? distance.values[idx] : - distance.values[idx];
                else
                    target.values[idx] = mode == HomingMode_Pulloff ? - distance.values[idx] : distance.values[idx];

                // 将本次循环使用的步进端口引脚加入 axislock 掩码。
                axislock.mask |= step_pin[idx];
            }
        } while(idx);

#ifdef KINEMATICS_API
        if(kinematics.homing_cycle_get_feedrate)
            homing_rate = kinematics.homing_cycle_get_feedrate(cycle, homing_rate, mode);
#endif

        if(grbl.on_homing_rate_set)
            grbl.on_homing_rate_set(cycle, homing_rate, mode);

        homing_rate *= sqrtf(n_active_axis); // 乘以参与运动轴数的平方根，使各轴均以回零速度运动。

        // 执行回零循环。启动回零循环前，运动规划缓冲区必须为空。
        plan_data.feed_rate = homing_rate;      // 设置当前回零速度。
        sys.homing_axis_lock.mask = axislock.mask;

#ifdef KINEMATICS_API
        coord_data_t k_target;
        plan_buffer_line(kinematics.transform_from_cartesian(k_target.values, target.values), &plan_data);    // 绕过 mc_line()，直接规划回零运动。
#else
        plan_buffer_line(target.values, &plan_data);    // 绕过 mc_line()，直接规划回零运动。
#endif

        sys.step_control.flags = 0;
        sys.step_control.execute_sys_motion = On; // 清除原有标志后，设置为执行回零运动。
        st_prep_buffer();   // 根据新规划的运动块准备并填充步进段缓冲区。
        st_wake_up();       // 启动运动。

        do {

            if (mode != HomingMode_Pulloff) {

                // 检查回零开关状态，开关触发时锁定本次循环中的对应轴，停止其运动。
                homing_state = homing_signals_select(signals_state = hal.homing.get_state(), auto_square, squaring_mode);

                // 自动校方检查。
                if((homing_state.mask & auto_square.mask) && squaring_mode == SquaringMode_Both) {
                    if((autosquare_check = (signals_state.a.mask & auto_square.mask) != (signals_state.b.mask & auto_square.mask))) {
                        initial_trigger_position = sys.position[dual_motor_axis];
                        homing_state.mask &= ~auto_square.mask;
                        squaring_mode = (signals_state.a.mask & auto_square.mask) ? SquaringMode_A : SquaringMode_B;
                        hal.stepper.disable_motors(auto_square, squaring_mode);
                    }
                }

                idx = N_AXIS;
                do {
                    idx--;
                    if ((axislock.mask & step_pin[idx]) && (homing_state.mask & bit(idx))) {
#ifdef KINEMATICS_API
                        axislock.mask &= ~kinematics.limits_get_axis_mask(idx);
#else
                        axislock.mask &= ~bit(idx);
#endif
                        if(idx == dual_motor_axis)
                            autosquare_check = false;
                    }
                } while(idx);

                sys.homing_axis_lock.mask = axislock.mask;

                if (autosquare_check && abs(initial_trigger_position - sys.position[dual_motor_axis]) > autosquare_fail_distance) {
                    system_set_exec_alarm(Alarm_HomingFailAutoSquaringApproach);
                    mc_reset();
                    protocol_execute_realtime();
                    return false;
                }
            }

            st_prep_buffer(); // 检查并准备步进段缓冲区。

            homing_check_stop(&stopping); // PI_CNC

            // 退出处理：此循环没有足够时间执行 protocol_execute_realtime()。
            if((rt_exec = (sys.rt_exec_state & rt_exec_states))) {

                if(rt_exec == EXEC_STATUS_REPORT) {
                    system_clear_exec_state_flag(EXEC_STATUS_REPORT);
                    report_realtime_status();
                } else if(stopping && !(rt_exec & (EXEC_RESET | EXEC_SAFETY_DOOR))) {
                    // PI_CNC: 停止请求已减速停稳, 不能当成"没找到开关" (Alarm 9) 或"退离完成"
                    return homing_stopped();
                } else {

                    // 回零失败条件：回零循环期间收到复位命令。
                    if (rt_exec & EXEC_RESET)
                        system_set_exec_alarm(Alarm_HomingFailReset);

                    // 回零失败条件：安全门被打开。
                    if (rt_exec & EXEC_SAFETY_DOOR)
                        system_set_exec_alarm(Alarm_HomingFailDoor);

                    hal.delay_ms(2, NULL);

                    // 回零失败条件：回退运动完成后，仍有回零开关处于触发状态。
                    if (mode == HomingMode_Pulloff && (homing_signals_select(hal.homing.get_state(), (axes_signals_t){0}, SquaringMode_Both).mask & cycle.mask))
                        system_set_exec_alarm(Alarm_FailPulloff);

                    // 回零失败条件：接近运动结束时仍未触发限位开关。
                    if (mode != HomingMode_Pulloff && (rt_exec & EXEC_CYCLE_COMPLETE))
                        system_set_exec_alarm(Alarm_HomingFailApproach);

                    if (sys.rt_exec_alarm) {
                        mc_reset(); // 如果电机仍在运行，则停止电机。
                        protocol_execute_realtime();
                        return false;
                    } else {
                        // 回退运动完成，清除运动完成标志，避免再次处理。
                        system_clear_exec_state_flag(EXEC_CYCLE_COMPLETE);
                        break;
                    }
                }
            }

            grbl.on_execute_realtime(STATE_HOMING);

        } while (axislock.mask & AXES_BITMASK);

        // PI_CNC: 减速途中各轴都已碰到开关, 循环正常结束, 也不能进入下一段回零
        if(stopping)
            return homing_stopped();

        st_reset(); // 立即强制停止步进电机，并重置步进段缓冲区。
        hal.delay_ms(settings.homing.debounce_delay, NULL); // 延时等待触点抖动等瞬态影响消退。

        // 反转运动方向，并重新设置后续循环的回零速度。
        mode = mode == HomingMode_Pulloff ? HomingMode_Locate : HomingMode_Pulloff;
        homing_rate = hal.homing.get_feedrate(cycle, mode);

        // 首次循环后，回零进入精定位阶段，将搜索行程缩短为以回退距离为基准的距离。
        idx = N_AXIS;
        do {
            // 对自动校方轴，仅在首次搜索时同时驱动两台电机。
            //if(mode == SquaringMode_Both && auto_square.mask)
            //    cycle.mask &= ~auto_square.mask;
            if(bit_istrue(cycle.mask, bit(--idx)))
                distance.values[idx] = homing_pulloff.values[idx] * (mode == HomingMode_Locate ? HOMING_AXIS_LOCATE_SCALAR : 1.0f);
        } while(idx);

        if(auto_square.mask) {
            autosquare_check = false;
            squaring_mode = SquaringMode_Both;
            hal.stepper.disable_motors((axes_signals_t){0}, SquaringMode_Both);
        }

    } while (homing_rate > 0.0f && cycle.mask && n_cycle-- > 0);

    // 配置了偏移量时，通过单侧电机回退来补偿开关位置误差。
    if(auto_square.mask && settings.axis[dual_motor_axis].dual_axis_offset != 0.0f) {
        hal.stepper.disable_motors(auto_square, settings.axis[dual_motor_axis].dual_axis_offset < 0.0f ? SquaringMode_B : SquaringMode_A);
        distance.values[dual_motor_axis] = fabs(settings.axis[dual_motor_axis].dual_axis_offset);
        if(!limits_pull_off(auto_square, &distance, 1.0f))
            return false;
        hal.stepper.disable_motors((axes_signals_t){0}, SquaringMode_Both);
    }

    // 此时，本次循环中的轴应已完成回零，并已确定机床行程边界。
    // 默认情况下，grblHAL 与大多数数控系统一样，将机器坐标空间定义在各轴的负向范围内。
    // 限位开关可能安装在轴的任意一端，因此需要检查并正确设置各轴的机器零点。
    // 同时，为已完成回零的轴设置脱离限位开关的回退动作，
    // 使轴与开关之间留出初始间隙。这也有助于在启用硬限位时，
    // 或多个轴共用一个限位引脚时，避免误触发限位开关。
#ifdef KINEMATICS_API
    kinematics.limits_set_machine_positions(cycle);
#else
    limits_set_machine_positions(cycle, true);
#endif

#if ENABLE_BACKLASH_COMPENSATION
    mc_backlash_init(cycle);
#endif
    sys.step_control.flags = 0; // 将步进控制恢复为正常运行模式。
    sys.homed.mask |= cycle.mask;

    return true;
}

// 根据配置执行一个或多个回零循环。
// 注意：每次只能对一个自动校方轴执行回零。
status_code_t limits_go_home (axes_signals_t cycle)
{
    axes_signals_t auto_square = {0}, auto_squared = {0};

    if(settings.homing.flags.per_axis_feedrates && bit_count(cycle.mask) > 1) {

        uint_fast8_t idx = 0, axis0 = 255;
        axes_signals_t _cycle = cycle;

        while(_cycle.mask) {
            if(_cycle.mask & 1) {
                if(axis0 == 255)
                    axis0 = idx;
                else if(settings.axis[axis0].homing_feed_rate != settings.axis[idx].homing_feed_rate ||
                         settings.axis[axis0].homing_seek_rate != settings.axis[idx].homing_seek_rate) {
                    axis0 = 254;
                    break;
                }
            }
            idx++;
            _cycle.mask >>= 1;
        }

        // 如果本次循环中各轴的回零速度不同，则分别对各轴执行回零。
        if(axis0 == 254) {

            status_code_t status = Status_OK;

            idx = 0;
            while(cycle.mask) {
                if(cycle.mask & 1) {
                    _cycle.mask = bit(idx);
                    if((status = limits_go_home(_cycle)) != Status_OK)
                        break;
                }
                idx++;
                cycle.mask >>= 1;
            }

            return status;
        }
    }

    hal.limits.enable(settings.limits.flags.hard_enabled, cycle); // 回零循环期间禁用参与回零的硬限位引脚的电平变化中断。

    if(hal.stepper.get_ganged)
        auto_squared = hal.stepper.get_ganged(true);

    auto_squared.mask &= cycle.mask;

    if(auto_squared.mask) {

        if(!hal.stepper.disable_motors)
            return Status_IllegalHomingConfiguration; // 驱动实现有误，正常情况下不应发生。

        auto_square.x = On;
        while(!(auto_squared.mask & auto_square.mask))
            auto_square.mask <<= 1;

        if(auto_squared.mask != auto_square.mask)
            return Status_IllegalHomingConfiguration; // 试图同时对多个自动校方轴执行校方。

        if((auto_squared.mask & homing_signals_select(hal.homing.get_state(), (axes_signals_t){0}, SquaringMode_Both).mask) && !limits_pull_off(auto_square, &homing_pulloff, HOMING_AXIS_LOCATE_SCALAR))
            return Status_LimitsEngaged; // 限位开关仍处于触发状态时，不允许执行自动校方。
    }

    return grbl.home_machine(cycle, auto_square) ? Status_OK : Status_Unhandled;
}

// 执行软限位检查，仅由 mc_line() 调用。前提是机床已完成回零，
// 工作范围位于各轴机器坐标的负向范围内，且系统处于正常运行状态。
// 注意：点动也使用此检查，防止运动超出软限位范围。
void limits_soft_check (float *target, planner_cond_t condition)
{
#ifdef KINEMATICS_API
    if(condition.target_validated ? !condition.target_valid : !grbl.check_travel_limits(target, sys.soft_limits, false)) {
#else
    if(condition.target_validated ? !condition.target_valid : !grbl.check_travel_limits(target, sys.soft_limits, true)) {
#endif

        sys.flags.soft_limit = On;
        // 如果加工循环正在运行，则强制进给保持。缓冲区中所有运动块都保证位于
        // 工作范围内，因此只需受控减速停止，即可避免丢失位置。
        // 停止完成后进入报警状态。
        if(state_get() == STATE_CYCLE) {
            system_set_exec_state_flag(EXEC_FEED_HOLD);
            do {
                if(!protocol_execute_realtime())
                    return; // 已中止！
            } while(state_get() != STATE_IDLE);
        }
        mc_reset(); // 发出系统复位命令，并确保主轴和冷却液已关闭。
        system_set_exec_alarm(Alarm_SoftLimit); // 标记软限位严重异常事件。
        protocol_execute_realtime(); // 进入严重异常事件处理循环，并中止系统运行。
    }
}

// 根据配置设置需要回零的轴。
void limits_set_homing_axes (void)
{
    uint_fast8_t idx = N_AXIS;

    sys.homing.mask = 0;

    do {
        sys.homing.mask |= settings.homing.cycle[--idx].mask;
    } while(idx);

    sys.homed.mask &= sys.homing.mask;
}

// 检查是否需要回零。
bool limits_homing_required (void)
{
    return settings.homing.flags.enabled && settings.homing.flags.init_lock &&
            (sys.cold_start || !settings.homing.flags.override_locks) &&
              sys.homing.mask && (sys.homing.mask & sys.homed.mask) != sys.homing.mask;
}

// 获取本次循环中第一个轴的回零速度。
static float get_homing_rate (axes_signals_t cycle, homing_mode_t mode)
{
    uint_fast8_t idx = 0;

    if(settings.homing.flags.per_axis_feedrates)
        idx = ffs(cycle.mask) - 1;

    return mode == HomingMode_Locate ? settings.axis[idx].homing_feed_rate : settings.axis[idx].homing_seek_rate;
}

// 检查目标坐标数组是否超出机床行程限制，并返回检查结果；检查失败时返回 false。
static bool check_travel_limits (float *target, axes_signals_t axes, bool is_cartesian)
{
    bool failed = false;
    uint_fast8_t idx = N_AXIS;

    if(is_cartesian && (sys.homed.mask & axes.mask)) do {
        idx--;
        if(bit_istrue(sys.homed.mask, bit(idx)) && bit_istrue(axes.mask, bit(idx)))
            failed = target[idx] < sys.work_envelope.min.values[idx] || target[idx] > sys.work_envelope.max.values[idx];
    } while(!failed && idx);

    return is_cartesian && !failed;
}

// 检查圆弧是否超出机床行程限制，并返回检查结果；检查失败时返回 false。
// 注意：要求工作范围为长方体！
static bool check_arc_travel_limits (coord_data_t *target, coord_data_t *position, point_2d_t center, float radius, plane_t plane, int32_t turns)
{
    typedef union {
        uint_fast8_t value;
        struct {
            uint_fast8_t pos_y : 1,
                         neg_x : 1,
                         neg_y : 1,
                         pos_x : 1;
        };
    } arc_x_t;

    static const axes_signals_t xyz = { .x = On, .y = On, .z = On };

    if((sys.soft_limits.mask & xyz.mask) == 0)
        return grbl.check_travel_limits(target->values, sys.soft_limits, true);

    arc_x_t x = {0};
    point_2d_t start, end;

    // 将圆弧起点和终点转换为以圆心为原点 (0,0) 的坐标，并将顺时针圆弧转为逆时针圆弧处理。
    if(turns > 0) { // 逆时针。
        start.x = position->values[plane.axis_0] - center.x;
        start.y = position->values[plane.axis_1] - center.y;
        end.x = target->values[plane.axis_0] - center.x;
        end.y = target->values[plane.axis_1] - center.y;
    } else { // 顺时针。
        start.x = target->values[plane.axis_0] - center.x;
        start.y = target->values[plane.axis_1] - center.y;
        end.x = position->values[plane.axis_0] - center.x;
        end.y = position->values[plane.axis_1] - center.y;
    }

    if(labs(turns > 1))
        x.value = 0b1111;                   // 经过全部四个坐标半轴。
    else if(start.y >= 0.0f) {
        if(start.x > 0.0f) {                // 起点位于第一象限。
            if(end.y >= 0.0f) {
                if(end.x <= 0.0f)
                    x.value = 0b0001;       // 终点位于第二象限。
                else if(end.x >= start.x)
                    x.value = 0b1111;       // 终点位于第一象限，经过全部四个坐标半轴。
            } else if(end.x <= 0.0f)
                x.value = 0b0011;           // 终点位于第三象限。
            else
                x.value = 0b0111;           // 终点位于第四象限。
        } else {                            // 起点位于第二象限。
            if(end.y >= 0.0f) {
                if(end.x > 0.0f)
                    x.value = 0b1110;       // 终点位于第一象限。
                else if(end.x >= start.x)
                    x.value = 0b1111;       // 终点位于第二象限，经过全部四个坐标半轴。
            } else if(end.x <= 0.0f)
                x.value = 0b0010;           // 终点位于第三象限。
            else
                x.value = 0b0110;           // 终点位于第四象限。
        }
    } else if(start.x < 0.0f) {             // 起点位于第三象限。
        if(end.y < 0.0f) {
            if(end.x > 0.0f)
                x.value = 0b0100;           // 终点位于第四象限。
            else if(end.x <= start.x)
                x.value = 0b1111;           // 终点位于第三象限，经过全部四个坐标半轴。
        } else if(end.x > 0.0f)
            x.value = 0b1100;               // 终点位于第一象限。
        else
            x.value = 0b1101;               // 终点位于第二象限。
    } else {                                // 起点位于第四象限。
        if(end.y < 0.0f) {
            if(end.x < 0.0f)
                x.value = 0b1011;           // 终点位于第三象限。
            else if(end.x <= start.x)
                x.value = 0b1111;           // 终点位于第四象限，经过全部四个坐标半轴。
        } else if(end.x > 0.0f)
            x.value = 0b1000;               // 终点位于第一象限。
        else
            x.value = 0b1001;               // 终点位于第二象限。
    }

    coord_data_t corner1, corner2;

    memcpy(&corner1, turns > 0 ? position : target, sizeof(coord_data_t));
    corner1.values[plane.axis_0] = x.neg_x ? center.x - radius : min(position->values[plane.axis_0], target->values[plane.axis_0]);
    corner1.values[plane.axis_1] = x.neg_y ? center.y - radius : max(position->values[plane.axis_1], target->values[plane.axis_1]);

    if(!grbl.check_travel_limits(corner1.values, sys.soft_limits, true))
        return false;

    memcpy(&corner2, turns > 0 ? target : position, sizeof(coord_data_t));
    corner2.values[plane.axis_0] = x.pos_x ? center.x + radius : max(position->values[plane.axis_0], target->values[plane.axis_0]);
    corner2.values[plane.axis_1] = x.pos_y ? center.y + radius : min(position->values[plane.axis_1], target->values[plane.axis_1]);

   return grbl.check_travel_limits(corner2.values, sys.soft_limits, true);
}

// 改编自 Dimitrios Matthes 和 Vasileios Drakopoulos 编写的代码。
// https://www.mdpi.com/1999-4893/16/4/201
static void clip_3d_target (coord_data_t *position, coord_data_t *target, work_envelope_t *envelope)
{
    float a = target->x - position->x;
    float b = target->y - position->y;
    float c = target->z - position->z;

    if(target->x < envelope->min.x) {
        target->y = b / a * (envelope->min.x - position->x) + position->y;
        target->z = c / a * (envelope->min.x - position->x) + position->z;
        target->x = envelope->min.x;
    } else if(target->x > envelope->max.x) {
        target->y = b / a * (envelope->max.x - position->x) + position->y;
        target->z = c / a * (envelope->max.x - position->x) + position->z;
        target->x = envelope->max.x;
    }

    if(target->y < envelope->min.y) {
        target->x = a / b * (envelope->min.y - position->y) + position->x;
        target->z = c / b * (envelope->min.y - position->y) + position->z;
        target->y = envelope->min.y;
    } else if(target->y > envelope->max.y) {
        target->x = a / b * (envelope->max.y - position->y) + position->x;
        target->z = c / b * (envelope->max.y - position->y) + position->z;
        target->y = envelope->max.y;
    }

    if(target->z < envelope->min.z) {
        target->x = a / c * (envelope->min.z - position->z) + position->x;
        target->y = b / c * (envelope->min.z - position->z) + position->y;
        target->z = envelope->min.z;
    } else if(target->z > envelope->max.z) {
        target->x = a / c * (envelope->max.z - position->z) + position->x;
        target->y = b / c * (envelope->max.z - position->z) + position->y;
        target->z = envelope->max.z;
    }
}

// 将点动指令限制在机床行程范围内，仅对已回零的轴生效。
// 如果 position 非空，则对 XYZ 运动轨迹进行裁剪。
static void apply_travel_limits (float *target, float *position)
{
    if(sys.homed.mask == 0)
        return;

    uint_fast8_t idx;

    if(position && (sys.homed.mask & 0b111) == 0b111) {

        uint_fast8_t n_axes = 0;

        idx = Z_AXIS + 1;
        do {
            idx--;
            if(fabs(target[idx] - position[idx]) > 0.001f)
                n_axes++;
        } while(idx && n_axes < 2);

        if(n_axes > 1)
            clip_3d_target((coord_data_t *)position, (coord_data_t *)target, &sys.work_envelope);
    }

    idx = N_AXIS;
    do {
        idx--;
        if(bit_istrue(sys.homed.mask, bit(idx)) && settings.axis[idx].max_travel < -0.0f)
            target[idx] = max(min(target[idx], sys.work_envelope.max.values[idx]), sys.work_envelope.min.values[idx]);
    } while(idx);
}

void limits_init (void)
{
    hal.homing.get_feedrate = get_homing_rate;
    grbl.check_travel_limits = check_travel_limits;
    grbl.check_arc_travel_limits = check_arc_travel_limits;
    grbl.apply_travel_limits = apply_travel_limits;
    grbl.home_machine = homing_cycle;
}
