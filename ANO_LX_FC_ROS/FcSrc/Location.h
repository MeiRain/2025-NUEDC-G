#ifndef __LOCATION_H__
#define __LOCATION_H__

#include <stdio.h>
// 如果您的环境定义了 stdint.h，推荐使用 uint8_t
// #include <stdint.h>
// typedef uint8_t u8;

// 为简单起见，此示例直接定义 u8
typedef unsigned char u8;

// 定义常量
#define GRID_ROWS 7 // 网格的逻辑行数 (从 0 到 6，代表从下往上)
#define GRID_COLS 9 // 网格的逻辑列数 (从 0 到 8，代表从左往右) <--- 重要修正

// Point结构体，用于存储X, Y坐标
typedef struct {
    int x;
    int y;
} Point;

// 逻辑网格单元结构体，包含ID和坐标
typedef struct {
    u8 id;             // 该逻辑网格点的唯一ID
    Point coordinates; // 该逻辑网格点的 (X, Y) 坐标
} LogicalGridCell_t;

// -----------------------------------------------------------
// 公共API函数声明
// -----------------------------------------------------------

/**
 * @brief 初始化逻辑网格数据。
 *        在使用任何其他 grid_manager 函数之前，必须调用此函数一次。
 */
void grid_manager_init(void);

/**
 * @brief 根据逻辑行和逻辑列获取对应的网格单元信息 (ID和坐标)。
 *        这是用户通过串口输入行列后直接调用的函数。
 * @param logical_row 逻辑行索引 (0-indexed)。
 * @param logical_col 逻辑列索引 (0-indexed)。
 * @return 包含ID和坐标的 LogicalGridCell_t 结构体。
 *         如果索引无效，返回一个所有成员为默认/错误值 (id=0, coords=(-1, -1)) 的结构体。
 */
LogicalGridCell_t grid_manager_get_cell(int logical_row, int logical_col);

/**
 * @brief 根据ID查找其对应的逻辑行、逻辑列和坐标。
 * @param target_id 要查找的ID。
 * @param out_logical_row 指向用于返回找到的逻辑行索引的指针。
 * @param out_logical_col 指向用于返回找到的逻辑列索引的指针。
 * @param out_coordinates 指向用于返回找到的坐标的指针。
 * @return 如果找到ID则返回1，否则返回0。
 */
int grid_manager_find_id(u8 target_id, int* out_logical_row, int* out_logical_col, Point* out_coordinates);

#endif // GRID_MANAGER_H