/**
 * @file test/support/robot_rig.cpp
 * @brief RobotRig 的静态成员定义。
 */
#include "support/robot_rig.h"

RobotRig* RobotRig::current = 0;
RobotState RobotRig::g_target = RobotState::Init;
