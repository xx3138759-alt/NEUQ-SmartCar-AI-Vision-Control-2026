#ifndef _MAP_PERCEPTION_H_
#define _MAP_PERCEPTION_H_

#include "zf_common_headfile.h"

#define MAP_ROWS 16
#define MAP_COLS 12
#define MAP_ADAPTIVE_MIN_FRAME_COUNT 2U
#define MAP_THREE_FRAME_COUNT 3U

// Set to 0 after every vision sender has migrated to pure {map} frames.
#ifndef MAP_LEGACY_TAIL_COMPAT_ENABLE
#define MAP_LEGACY_TAIL_COMPAT_ENABLE 1
#endif

// Ð¡³µÊÀ½çÉ³ÅÌ
typedef struct {
    char grid[MAP_ROWS][MAP_COLS]; // ´¿¾»µÄ¶þÎ¬Êý×é£¬×¨ÃÅÓÃÀ´´æµØÍ¼
    int16_t car_angle;             // <--- ¡¾ÐÂÔö¡¿´æ·ÅµØÍ¼ºóÃæ×·¼ÓµÄ½Ç¶ÈÊý¾Ý (0-360)

    uint32_t oa_timestamp;         // <--- ¡¾ÉÏÎ»»ú¡¿´æ·ÅÉÏÎ»»ú¿ª»úÔËÐÐÊ±¼ä´Á (8Î»)
    uint32_t mcu_timestamp; // <--- ¡¾±¾µØ¡¿MCU ÊÕµ½¸ÃÖ¡µÄÊ±¼äµã
    
    // ¡¾ÏµÍ³×´Ì¬¡¿
    uint8_t  is_valid;           // 1 = µ±Ç°¶þÎ¬Êý×éÀïµÄµØÍ¼ÍêÕûÇÒÓÐÐ§
    uint8_t  need_print;         // 1 = ÌáÊ¾Ö÷Ñ­»·£º¸Õ´æºÃÒ»Ö¡ÐÂµØÍ¼£¬Çë´òÓ¡
    uint32_t last_update_ms;     // ÉÏÒ»´ÎË¢ÐÂµØÍ¼µÄÊ±¼ä´Á
    uint32_t valid_frame_count;  // Complete legal map frames published by parser.
} Map_State_t;

typedef struct {
    uint32_t valid_frame_count;
    uint8_t car_count;
    uint8_t box_count;
    uint8_t target_count;
    uint8_t bomb_count;
    uint8_t is_valid;
} Map_FrameSummary_t;

typedef struct {
    char final_grid[MAP_ROWS][MAP_COLS];
    Map_FrameSummary_t frames[MAP_THREE_FRAME_COUNT];
    uint8_t frame_count;
    uint8_t request_grid_x;
    uint8_t request_grid_y;
    uint8_t success;
} Map_ThreeFrameResult_t;

typedef struct {
    uint32_t frame_count;
    uint32_t age_ms;
} Map_SnapshotInfo_t;

extern Map_State_t g_map_state;
extern uint8_t g_map_debug_override;

// ºËÐÄ½Ó¿Ú
void Map_Init(void);
void Map_RxPushByte(uint8_t ch);
void Map_Poll(void);

// ÐÂÔö£º×¨ÃÅÓÃÀ´°Ñ¶þÎ¬Êý×éË¦µ½´®¿ÚµÄº¯Êý
void Map_Debug_Print(void); 

// === ÐÂÔö¸øÂ·¾¶¹æ»®µÄ½Ó¿Ú ===
// ÌáÈ¡µ±Ç°ÓÐÐ§µÄµØÍ¼¿ìÕÕ£¬±£Ö¤Ëã·¨Ö´ÐÐÊ±µØÍ¼²»±»´Û¸Ä
uint8_t Map_Get_Snapshot(char out_grid[MAP_ROWS][MAP_COLS]);
/* Consumes one previously unconsumed map frame. */
uint8_t Map_TakeFreshSnapshot(char out_grid[MAP_ROWS][MAP_COLS],
                              Map_SnapshotInfo_t *info);
/* Reads the latest published map even after its fresh flag was consumed. */
uint8_t Map_GetCachedSnapshot(char out_grid[MAP_ROWS][MAP_COLS],
                              Map_SnapshotInfo_t *info);
void Map_DiscardFreshSnapshot(void);
uint32_t Map_GetValidFrameCount(void);
/* Structural validation is independent from scene counts. */
uint8_t Map_SummarizeGrid(const char grid[MAP_ROWS][MAP_COLS],
                          Map_FrameSummary_t *summary);

/* 2+1 è‡ªé€‚åº”åœ°å›¾äº‹åŠ¡ï¼šæœ€å¤šä¿å­˜ä¸‰å¼ çœŸå®žç‹¬ç«‹å¿«ç…§ã€‚ */
void Map_ThreeFrameBegin(uint8_t request_grid_x, uint8_t request_grid_y);
uint8_t Map_ThreeFrameCaptureLatest(void);
uint8_t Map_TryFinalizeAfterTwoFrames(void);
uint8_t Map_ThreeFrameFinalize(void);
void Map_ThreeFrameFail(void);
uint8_t Map_GetThreeFrameResult(Map_ThreeFrameResult_t *out);
uint8_t Map_GetThreeFrameSnapshot(uint8_t index,
                                  char out_grid[MAP_ROWS][MAP_COLS]);

#endif
