/*
  machine_limits.h - 限位开关处理与回零循环执行相关代码

  grblHAL 的组成部分

  版权所有 (c) 2017-2023 Terje Io
  版权所有 (c) 2012-2015 Sungeun K. Jeon
  版权所有 (c) 2009-2011 Simen Svale Skogsrud

  Grbl 是自由软件：你可以依据自由软件基金会发布的
  GNU 通用公共许可证的条款，重新分发和/或修改本软件。
  你可以选择遵循该许可证的第 3 版，
  或任何后续版本。

  发布 Grbl 是希望它能发挥作用，
  但不提供任何担保，甚至不包含
  适销性或特定用途适用性的默示担保。
  详情请参阅 GNU 通用公共许可证。

  你应当已随 Grbl 收到一份 GNU 通用公共许可证副本。
  如果没有，请参阅 <http://www.gnu.org/licenses/>。
*/

#ifndef _MACHINE_LIMITS_H_
#define _MACHINE_LIMITS_H_

#include "nuts_bolts.h"

typedef enum
{
    HomingMode_Seek = 0,
    HomingMode_Locate,
    HomingMode_Pulloff
} homing_mode_t;

void limits_init (void);

// 根据传入的设置，执行回零循环中的相应部分。
status_code_t limits_go_home (axes_signals_t cycle);

// 检查是否超出软限位。
void limits_soft_check (float *target, planner_cond_t condition);

// 检查是否需要回零。
bool limits_homing_required (void);

// 根据配置设置需要回零的轴。
void limits_set_homing_axes (void);
void limits_set_machine_positions (axes_signals_t cycle, bool add_pulloff);
void limits_set_work_envelope (void);
coord_data_t *limits_homing_pulloff (coord_data_t *distance);
void limit_interrupt_handler (limit_signals_t state);

axes_signals_t limit_signals_merge (limit_signals_t signals);

#endif
