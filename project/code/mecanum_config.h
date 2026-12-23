#ifndef MECANUM_CONFIG_H
#define MECANUM_CONFIG_H

// ================== 你确认的“最终口径”（写死到配置项，后续你可标定再改） ==================
// 注意：单位都是 cm
#define MECANUM_LX_CM   (10.05f)     // Lx = WB/2
#define MECANUM_LY_CM   (8.825f)     // Ly = TW/2
#define MECANUM_K_CM    (MECANUM_LX_CM + MECANUM_LY_CM)   // K = Lx + Ly = 18.875 cm

// 默认最大轮速（cm/s）
// <=0 表示关闭“归一化限幅”（不建议比赛时关闭）
#define MECANUM_MAX_WHEEL_SPEED_DEFAULT   (150.0f)

// 角度换算
#define MECANUM_DEG2RAD  (0.017453292519943295f)
#define MECANUM_RAD2DEG  (57.295779513082320876f)



// ================== [新增] 全局统一度量衡 ==================
// 地图尺寸
#define MAP_ROWS 16
#define MAP_COLS 12

// 修正网格尺寸 (320cm / 16格 = 20cm)
#define GRID_SIZE_CM    20.0f   
#define GRID_OFFSET_CM  10.0f   

// 核心修正：Row(行/长边) 对应 X，Col(列/短边) 对应 Y
#define GRID_ROW_TO_X_CM(row)  ((float)(row) * GRID_SIZE_CM + GRID_OFFSET_CM)
#define GRID_COL_TO_Y_CM(col)  ((float)(col) * GRID_SIZE_CM + GRID_OFFSET_CM)

// ================== [新增] 方向性编码器补偿系数 ==================
// 物理含义: 真实位移 = 编码器积分位移 × K
// 初始值全为 1.0f，实验1(MEAS指令)标定后按公式填入:
//   K = 实际卷尺距离 / 编码器显示距离  (三次取均值)
// 示例: 编码器200cm, 卷尺192cm → K = 192.0/200.0 = 0.960f
#define ENC_CALIB_K_FORWARD   1.010f   // +X 前进
#define ENC_CALIB_K_BACKWARD  1.013f   // -X 后退
#define ENC_CALIB_K_LEFT      0.953f   // +Y 左移
#define ENC_CALIB_K_RIGHT     0.965f   // -Y 右移

#endif // MECANUM_CONFIG_H
