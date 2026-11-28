#ifndef ROBOT_GROUP_SWITCH_H
#define ROBOT_GROUP_SWITCH_H

#include "robot_control.h"
#include "servo_config.h"

void RobotGroupSwitch_Reset(void);
uint8_t RobotGroupSwitch_Mask(RobotMode mode);

/* Returns the IDs allowed to move and publishes fresh anchors on each admission. */
uint8_t RobotGroupSwitch_Process(uint32_t now, const RobotControlState *control,
                                 const uint16_t last_sent[SERVO_COUNT], uint8_t *seed_mask,
                                 uint16_t seed_p[SERVO_COUNT]);

#endif
