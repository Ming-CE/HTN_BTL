/*
 * den_quat.h
 *
 *  Created on: Dec 5, 2026
 *      Author: NQ_A_SUS
 */

#ifndef INC_DEN_QUAT_H_
#define INC_DEN_QUAT_H_

#include "main.h"
#include <stdint.h>

typedef enum
{
    DEN_DO = 0,
    DEN_VANG,
    DEN_XANH
} DenState_t;

typedef enum
{
    QUAT_0 = 0,
    QUAT_100
} QuatLevel_t;

typedef enum
{
    SCREEN_HOME = 0,
    SCREEN_DEN,
    SCREEN_QUAT,
    SCREEN_SENSOR
} ScreenState_t;

void DenQuat_Init(void);
void DenQuat_Process(void);

DenState_t DenQuat_GetDenState(void);
uint8_t DenQuat_IsDenOn(void);
QuatLevel_t DenQuat_GetQuatLevel(void);
ScreenState_t DenQuat_GetScreen(void);


#endif /* INC_DEN_QUAT_H_ */
