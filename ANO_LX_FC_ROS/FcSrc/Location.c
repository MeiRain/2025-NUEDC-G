#include <stdio.h> // For fprintf, etc.
#include <location.h> 
// --- 您的原始数据 (物理数组布局) ---
// 这些数组是按照惯例的 C 数组索引方式来存储的：
// physical_array_row: 0 (上方) 到 GRID_ROWS-1 (下方)
// physical_array_col: 0 (左方) 到 GRID_COLS-1 (右方)
static const Point physical_grid_points[GRID_ROWS * GRID_COLS] = {
    {300, 400}, {300, 350}, {300, 300}, {300, 250}, {300, 200}, {300, 150}, {300, 100}, {300, 50}, {300,  0}, // 物理行 0
    {250, 400}, {250, 350}, {250, 300}, {250, 250}, {250, 200}, {250, 150}, {250, 100}, {250, 50}, {250,  0}, // 物理行 1
    {200, 400}, {200, 350}, {200, 300}, {200, 250}, {200, 200}, {200, 150}, {200, 100}, {200, 50}, {200,  0}, // 物理行 2
    {150, 400}, {150, 350}, {150, 300}, {150, 250}, {150, 200}, {150, 150}, {150, 100}, {150, 50}, {150,  0}, // 物理行 3
    {100, 400}, {100, 350}, {100, 300}, {100, 250}, {100, 200}, {100, 150}, {100, 100}, {100, 50}, {100,  0}, // 物理行 4
    { 50, 400}, { 50, 350}, { 50, 300}, { 50, 250}, { 50, 200}, { 50, 150}, { 50, 100}, { 50, 50}, { 50,  0}, // 物理行 5
    {  0, 400}, {  0, 350}, {  0, 300}, {  0, 250}, {  0, 200}, {  0, 150}, {  0, 100}, {  0, 50}, {  0,  0}, // 物理行 6
};

static const u8 physical_grid_ids[GRID_ROWS][GRID_COLS] = { // 物理行
    {63, 56, 49, 42, 35, 28, 21, 14, 7},  // 物理行 0
    {62, 55, 48, 41, 34, 27, 20, 13, 6},  // 物理行 1
    {61, 54, 47, 40, 33, 26, 19, 12, 5},  // 物理行 2
    {60, 53, 46, 39, 32, 25, 18, 11, 4},  // 物理行 3
    {59, 52, 45, 38, 31, 24, 17, 10, 3},  // 物理行 4
    {58, 51, 44, 37, 30, 23, 16,  9, 2},  // 物理行 5
    {57, 50, 43, 36, 29, 22, 15,  8, 1},  // 物理行 6
};

// --- 用于存储优化后的逻辑网格数据 (静态全局变量，仅在此文件可见) ---
// 这个二维数组将直接通过 LogicalRow 和 LogicalCol 索引访问
// LogicalRow: 0 (最下方) 到 GRID_ROWS-1 (最上方)
// LogicalCol: 0 (最左方) 到 GRID_COLS-1 (最右方) <--- 重要修正
static LogicalGridCell_t logical_grid_data[GRID_ROWS][GRID_COLS];

// --- 辅助函数 (静态，仅在此文件内部使用) ---

/**
 * @brief 将逻辑行索引 (LR: 0=下, 6=上) 转换为对应的物理数组行索引 (AR: 0=上, 6=下)。
 * @param logical_row 逻辑行索引。
 * @return 对应的物理数组行索引。
 */
static int logical_row_to_physical_array_row(int logical_row) {
    return (GRID_ROWS - 1 - logical_row);
}

/**
 * @brief 将逻辑列索引 (LC: 0=左, 8=右) 转换为对应的物理数组列索引 (AC: 0=左, 8=右)。
 *        现在两者方向一致，无需反转。
 * @param logical_col 逻辑列索引。
 * @return 对应的物理数组列索引。
 */
static int logical_col_to_physical_array_col(int logical_col) {
    return logical_col; // <--- 重要修正
}

// -----------------------------------------------------------
// 公共API函数实现
// -----------------------------------------------------------

void grid_manager_init(void) {
    for (int lr = 0; lr < GRID_ROWS; lr++) {      // 遍历逻辑行 (0 到 6，从下往上)
        for (int lc = 0; lc < GRID_COLS; lc++) {  // 遍历逻辑列 (0 到 8，从左往右)
            // 获取当前逻辑位置对应的物理数组索引
            int physical_ar = logical_row_to_physical_array_row(lr);
            int physical_ac = logical_col_to_physical_array_col(lc);

            // 计算 physical_grid_points 数组中对应元素的一维索引 (行主序)
            int physical_1d_index = physical_ar * GRID_COLS + physical_ac;

            // 填充 logical_grid_data 数组中的当前逻辑网格单元
            logical_grid_data[lr][lc].id = physical_grid_ids[physical_ar][physical_ac];
            logical_grid_data[lr][lc].coordinates = physical_grid_points[physical_1d_index];
        }
    }
}

LogicalGridCell_t grid_manager_get_cell(int logical_row, int logical_col) {
    if (logical_row < 0 || logical_row >= GRID_ROWS || logical_col < 0 || logical_col >= GRID_COLS) {
        fprintf(stderr, "错误: 逻辑行(%d)或逻辑列(%d)超出边界，返回错误值。\n", logical_row, logical_col);
        // 返回一个表示错误的默认值
        return (LogicalGridCell_t){ .id = 0, .coordinates = {-1, -1} }; // ID 0 通常可以作为无效值
    }
    return logical_grid_data[logical_row][logical_col];
}

int grid_manager_find_id(u8 target_id, int* out_logical_row, int* out_logical_col, Point* out_coordinates) {
    for (int lr = 0; lr < GRID_ROWS; lr++) {
        for (int lc = 0; lc < GRID_COLS; lc++) {
            if (logical_grid_data[lr][lc].id == target_id) {
                *out_logical_row = lr;
                *out_logical_col = lc;
                *out_coordinates = logical_grid_data[lr][lc].coordinates;
                return 1; // Found
            }
        }
    }
    return 0; // Not found
}
