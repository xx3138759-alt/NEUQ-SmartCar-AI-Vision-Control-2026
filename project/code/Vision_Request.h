#ifndef _VISION_REQUEST_H_
#define _VISION_REQUEST_H_

#include <stdint.h>
#include "Vision_Position.h"
#include "Map_Perception.h"

typedef enum {
    VISION_REQUEST_OWNER_NONE = 0,
    VISION_REQUEST_OWNER_UART_DEBUG,
    VISION_REQUEST_OWNER_RACE_FINISH,
    VISION_REQUEST_OWNER_RACE_HOME,
    VISION_REQUEST_OWNER_RACE_0205,
    VISION_REQUEST_OWNER_RACE_STUCK,

    /* 新增：导航状态机主动请求 ARRIVE 点地图 */
    VISION_REQUEST_OWNER_NAV,

    VISION_REQUEST_OWNER_FINE_ADJUST,
    VISION_REQUEST_OWNER_STAGE2
} VisionRequest_Owner_t;

typedef enum {
    VISION_REQUEST_TYPE_NONE = 0,
    VISION_REQUEST_TYPE_POSITION,
    VISION_REQUEST_TYPE_MAP
} VisionRequest_Type_t;

typedef enum {
    VISION_REQUEST_IDLE = 0,
    VISION_REQUEST_COLLECTING,
    VISION_REQUEST_DONE,
    VISION_REQUEST_FAILED
} VisionRequest_Status_t;

typedef enum {
    VISION_REQUEST_START_REJECTED = 0,
    VISION_REQUEST_START_ACCEPTED,
    VISION_REQUEST_START_BUSY
} VisionRequest_StartResult_t;

void VisionRequest_Init(void);
void VisionRequest_Poll(void);

VisionRequest_StartResult_t VisionRequest_StartPosition(
    VisionRequest_Owner_t owner);
VisionRequest_StartResult_t VisionRequest_StartMap(
    VisionRequest_Owner_t owner);
VisionRequest_StartResult_t VisionRequest_StartPositionAt(
    VisionRequest_Owner_t owner, uint8_t grid_x, uint8_t grid_y);
VisionRequest_StartResult_t VisionRequest_StartMapAt(
    VisionRequest_Owner_t owner, uint8_t grid_x, uint8_t grid_y);

VisionRequest_Status_t VisionRequest_GetStatus(void);
VisionRequest_Type_t VisionRequest_GetType(void);
VisionRequest_Owner_t VisionRequest_GetOwner(void);
uint8_t VisionRequest_IsBusy(void);
uint8_t VisionRequest_TakePositionResult(
    VisionRequest_Owner_t owner,
    VisionPosition_ThreeFrameResult_t *out);
uint8_t VisionRequest_TakeMapResult(
    VisionRequest_Owner_t owner,
    Map_ThreeFrameResult_t *out);
uint8_t VisionRequest_Release(VisionRequest_Owner_t owner);
uint8_t VisionRequest_Cancel(VisionRequest_Owner_t owner);

/* 鍏煎?规棫璋冪敤锛氱幇鍦ㄥ悓鏍峰惎鍔ㄥ畬鏁寸殑涓夊抚寮傛?ヤ簨鍔°�? */
uint8_t VisionRequest_SendMap(void);
uint8_t VisionRequest_SendPosition(void);

/* 无线调试使用：直接指定请求中的粗略地图格坐标 */
uint8_t VisionRequest_SendMapAt(uint8_t grid_x, uint8_t grid_y);
uint8_t VisionRequest_SendPositionAt(uint8_t grid_x, uint8_t grid_y);

#endif
