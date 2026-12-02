#pragma once

// ServiceAlive always runs; this enables only runtime parameter tuning.
#define DEBUG_ENABLE 0
#define ROBOT_ENABLE_UI 0
#define ROBOT_ENABLE_VISION 1

#ifndef KEYBOARD_CONTROL
#define KEYBOARD_CONTROL 0
#endif

#ifndef CHASSIS_MOVE
#define CHASSIS_MOVE 0
#endif
