import collections
import heapq # 用于实现优先级队列，A*算法的核心
import time  # 用于模拟动画效果，暂停一段时间

# --- 全局配置 ---
# 巡查区域尺寸
GRID_WIDTH_CM = 450 # 巡查区域宽度450cm
GRID_HEIGHT_CM = 350 # 巡查区域高度350cm
CELL_SIZE_CM = 50 # 方格尺寸为50cm x 50cm

# 计算栅格数量
NUM_COLS = GRID_WIDTH_CM // CELL_SIZE_CM # 9列 (A-I)
NUM_ROWS = GRID_HEIGHT_CM // CELL_SIZE_CM # 7行 (B1-B7)

# 起飞区域 (红色区域在图片上标记为 I1，与题目描述的 A9B1 位置一致)
START_CODE = 'I1' 

# --- 辅助函数：坐标转换 ---
def code_to_coords(code):
    """
    将方格代码 (AnBm 或 ColumnLetterRowNumber，例如 'A3B3' 或 'I1') 转换为栅格坐标 (row, col)。
    地图布局约定:
    B7 (row 0)
    B6 (row 1)
    ...
    B1 (row 6)

    A (col 0) ... I (col 8)

    例如: 'A1B7' -> (0, 0)
          'I1'   -> (6, 8) (右下角)
          'A3B3' -> (4, 2)
    """
    if len(code) < 2:
        raise ValueError(f"Invalid grid code format: {code}. Expected format like 'A1B1', 'I1', or 'C3'.")

    # 尝试查找 'B' 来判断是 AnBm 格式还是 ColumnLetterRowNumber 格式
    b_index = code.find('B')
    
    if b_index != -1: # 格式如 'A3B3', 'A1B7'
        # 列由 'A' 后的数字指定 (1-9 对应 A-I)
        col_num_str = code[1:b_index] # 提取 'A' 和 'B' 之间的数字部分，例如 '3'
        
        try:
            col_index = int(col_num_str) - 1 # 将 1-9 映射到 0-8 索引
        except ValueError:
            raise ValueError(f"Invalid column number '{col_num_str}' in code '{code}'. Expected digit(s) after initial letter.")

        # 行由 'B' 后的数字指定 (1-7 对应 B1-B7)
        row_num_str = code[b_index + 1:] # 提取 'B' 后的数字部分，例如 '3'
        
        try:
            row_original_num = int(row_num_str)
        except ValueError:
            raise ValueError(f"Invalid row number '{row_num_str}' in code '{code}'. Expected digit(s) after 'B'.")

    else: # 格式如 'A1', 'I1', 'C3' (ColumnLetter + RowNumber)
        col_char = code[0] # 列字符，例如 'I'
        col_index = ord(col_char) - ord('A') # 将 'A' 映射为 0, 'I' 映射为 8

        row_num_str = code[1:] # 提取列字母后的数字作为行号，例如 '1'
        
        try:
            row_original_num = int(row_num_str)
        except ValueError:
            raise ValueError(f"Invalid row number '{row_num_str}' in code '{code}'. Expected digit(s) after column letter.")

    # 将原始行号 (1-7) 转换为内部的 0-6 索引 (7对应0，1对应6)
    row = NUM_ROWS - row_original_num
    
    # 边界检查
    if not (0 <= row < NUM_ROWS and 0 <= col_index < NUM_COLS):
        raise ValueError(f"Coordinates ({row}, {col_index}) derived from code {code} are out of grid bounds ({NUM_ROWS}x{NUM_COLS}).")

    return (row, col_index)

def coords_to_code(row, col):
    """
    将栅格坐标 (row, col) 转换为方格代码 (A#B# 格式，例如 'A3B1')。
    """
    if not (0 <= row < NUM_ROWS and 0 <= col < NUM_COLS):
        raise ValueError(f"Coordinates ({row}, {col}) are out of grid bounds for conversion to code.")

    # 列号从 A1 开始，所以内部 col 0 对应 A1，col 1 对应 A2
    col_num_for_display = col + 1 
    # 行号从 B1 开始 (地图最底行)，所以内部 row (NUM_ROWS - 1) 对应 B1，row 0 对应 B7
    row_num_for_display = NUM_ROWS - row 
    
    return f"A{col_num_for_display}B{row_num_for_display}"

# --- A* 寻路算法 ---
def a_star_search(grid, start, goal):
    """
    在给定栅格地图中，使用A*算法查找从起点到终点的最短路径。
    仅允许上下左右移动（不能斜着走）。
    grid: 栅格地图，0表示可通行，1表示障碍物。
    start: 起点坐标 (row, col)。
    goal: 终点坐标 (row, col)。
    返回找到的路径 (坐标列表) 或 None。
    """
    rows, cols = len(grid), len(grid[0])
    
    # 定义移动方向 (上, 下, 左, 右)
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    # 优先队列: (f_cost, current_cost, current_node, path_list_index)
    # f_cost = g_cost + h_cost
    # g_cost = 从起点到当前节点的实际代价
    # h_cost = 从当前节点到目标节点的启发式估计代价 (曼哈顿距离)
    open_list = [(0, 0, start, [start])] # (f_cost, g_cost, node, path_so_far)
    
    # 记录从起点到每个节点的最小g_cost
    g_costs = {start: 0}
    
    # 使用heapq将open_list维护为最小堆
    heapq.heapify(open_list)

    while open_list:
        f_cost, current_g_cost, current_node, current_path = heapq.heappop(open_list)

        # 核心修复：如果当前节点是目标节点，则返回路径
        if current_node == goal:
            return current_path

        # 如果已经找到了一条更短的到达当前节点的路径，则跳过
        if current_g_cost > g_costs.get(current_node, float('inf')):
            continue

        for dr, dc in directions:
            neighbor = (current_node[0] + dr, current_node[1] + dc)

            # 检查边界和障碍物
            if 0 <= neighbor[0] < rows and \
               0 <= neighbor[1] < cols and \
               grid[neighbor[0]][neighbor[1]] == 0: # 0 表示可通行
                
                new_g_cost = current_g_cost + 1 # 移动到相邻方格的成本为1

                if new_g_cost < g_costs.get(neighbor, float('inf')):
                    g_costs[neighbor] = new_g_cost
                    h_cost = abs(neighbor[0] - goal[0]) + abs(neighbor[1] - goal[1]) # 曼哈顿距离
                    new_f_cost = new_g_cost + h_cost
                    
                    new_path = current_path + [neighbor]
                    heapq.heappush(open_list, (new_f_cost, new_g_cost, neighbor, new_path))
    
    return None # 没有找到路径

# --- 路径规划主函数 ---
def plan_full_patrol_mission(forbidden_areas_codes):
    """
    规划无人机巡查任务的完整路径。
    包括全覆盖巡查和返回起点的路径。
    forbidden_areas_codes: 禁飞区方格代码列表，例如 ['A3B3', 'A4B3', 'A5B3']
    """
    # 初始化栅格地图
    # 0 代表可通行区域，1 代表禁飞区
    grid = [[0 for _ in range(NUM_COLS)] for _ in range(NUM_ROWS)]

    # 设置禁飞区
    for code in forbidden_areas_codes:
        try:
            row, col = code_to_coords(code)
            grid[row][col] = 1 # 标记为障碍物
        except ValueError as e:
            print(f"错误: 无效的禁飞区代码 '{code}'。跳过此代码。错误信息: {e}")

    print("--- 栅格地图 (0: 可通行, 1: 禁飞区) ---")
    # 打印列标签 (A1, A2...A9)
    col_labels = "  " + " ".join([f"A{c+1}" for c in range(NUM_COLS)])
    print(col_labels)

    for r_idx in range(NUM_ROWS):
        row_str_list = []
        # 打印行标签 (B7, B6...B1)
        row_label = f"B{NUM_ROWS - r_idx}" 
        row_str_list.append(row_label)

        for c_idx in range(NUM_COLS):
            cell_content = str(grid[r_idx][c_idx])
            # 标记起点 'S'
            if (r_idx, c_idx) == code_to_coords(START_CODE):
                cell_content = 'S' 
            row_str_list.append(cell_content)
        print(" ".join(row_str_list))
    print("-" * 40)

    start_coords = code_to_coords(START_CODE) # 无人机从红色起飞区域起飞
    patrol_path = [start_coords]
    
    # visited_cells_for_coverage 仍然用于跟踪实际覆盖了哪些方格，以便 cells_to_visit 知道何时移除目标
    visited_cells_for_coverage = {start_coords} 

    # 识别所有可巡查的方格（非禁飞区）
    all_navigable_cells = [(r, c) for r in range(NUM_ROWS) for c in range(NUM_COLS) if grid[r][c] == 0]
    
    # 待访问的方格集合，初始为所有可巡查方格减去起点
    cells_to_visit = set(all_navigable_cells)
    if start_coords in cells_to_visit:
        cells_to_visit.remove(start_coords)

    current_pos = start_coords

    # --- 阶段1: 全覆盖巡查路径规划 ---
    print("\n--- 规划巡查路径 (覆盖禁飞区以外所有方格) ---")
    while cells_to_visit:
        # 寻找最近的未访问且可通行的目标方格
        closest_target = None
        min_dist = float('inf')
        
        for target_cell in cells_to_visit:
            # 曼哈顿距离作为启发式，用于选择下一个A*的目标
            dist = abs(current_pos[0] - target_cell[0]) + abs(current_pos[1] - target_cell[1])
            if dist < min_dist:
                min_dist = dist
                closest_target = target_cell
        
        if closest_target:
            # 使用A*算法从当前位置到最近的目标方格
            path_segment = a_star_search(grid, current_pos, closest_target)
            
            if path_segment:
                # 将路径段的所有中间方格都添加到总路径中，无论是否重复
                # path_segment[0] 是 current_pos，已在patrol_path中，所以从 [1:] 开始
                for cell in path_segment[1:]:
                    patrol_path.append(cell) # 直接添加所有步骤，以展示完整轨迹
                    
                    # 仍然更新 visited_cells_for_coverage 和 cells_to_visit 来跟踪覆盖情况
                    visited_cells_for_coverage.add(cell) 
                    if cell in cells_to_visit:
                        cells_to_visit.remove(cell)
                current_pos = closest_target
                print(f"到达 {coords_to_code(*current_pos)}。剩余未巡查方格: {len(cells_to_visit)}")
            else:
                # 无法到达最近的未访问方格，可能被孤立或路径完全阻塞
                print(f"警告: 无法从 {coords_to_code(*current_pos)} 到达最近未访问方格 {coords_to_code(*closest_target)}。该方格或其周围区域可能被孤立或无法通过。跳过此方格。")
                if closest_target in cells_to_visit:
                    cells_to_visit.remove(closest_target) # 移除无法到达的方格以防止死循环
        else:
            print("所有可巡查方格已全部覆盖或无法到达。")
            break # 所有可达方格都已访问或没有更多可达方格

    # --- 阶段2: 返回起点路径规划 ---
    return_path = []
    last_patrol_pos = patrol_path[-1] # 巡查结束时的位置

    print(f"\n--- 规划返回起点路径 (从 {coords_to_code(*last_patrol_pos)} 到 {coords_to_code(*start_coords)}) ---")

    path_to_start = a_star_search(grid, last_patrol_pos, start_coords)
    
    if path_to_start:
        # 返回路径同样直接添加所有步骤
        return_path.extend(path_to_start[1:]) 
        print(f"返回路径已规划，长度: {len(return_path)} 步。")
    else:
        print("错误: 无法找到返回起点的路径。请检查禁飞区配置或地图连通性。")

    final_full_path_coords = patrol_path + return_path
    final_full_path_codes = [coords_to_code(r, c) for r, c in final_full_path_coords]
    
    return final_full_path_codes, grid, final_full_path_coords

# --- 路径可视化函数 ---
def display_path_step_by_step(initial_grid_state, full_path_coords, start_coords, delay_seconds=0.05):
    """
    逐步显示无人机在栅格地图上的移动轨迹。
    initial_grid_state: 初始栅格地图 (0: 可通行, 1: 禁飞区)。
    full_path_coords: 完整的路径坐标列表。
    start_coords: 起点坐标。
    delay_seconds: 每步之间暂停的秒数，用于动画效果。
    """
    current_grid_display = [row[:] for row in initial_grid_state] # 复制一份，避免修改原始grid

    # 标记禁飞区为 'X'
    for r in range(NUM_ROWS):
        for c in range(NUM_COLS):
            if current_grid_display[r][c] == 1:
                current_grid_display[r][c] = 'X'
            else:
                current_grid_display[r][c] = '.' # 可通行区域初始化为 '.'

    # 标记起点
    start_row, start_col = start_coords
    current_grid_display[start_row][start_col] = 'S'

    print("\n--- 无人机路径逐步展示 (D: 当前位置, P: 已过路径, S: 起点, X: 禁飞区, .: 未访问) ---")
    print(f"总步数: {len(full_path_coords)} (包括起点在内)")

    # 打印初始地图状态
    print(f"\n--- 步骤 0: 起点 {coords_to_code(*start_coords)} ---")
    print_current_grid(current_grid_display)
    time.sleep(delay_seconds)

    for i, (r, c) in enumerate(full_path_coords[1:]): # 从第二步开始遍历
        prev_r, prev_c = full_path_coords[i] # 上一步的位置

        # 将上一步的位置标记为已走过的路径 'P' (除非是起点 'S')
        if (prev_r, prev_c) == start_coords:
            current_grid_display[prev_r][prev_c] = 'S' # 起点保持 'S'
        elif current_grid_display[prev_r][prev_c] != 'X': # 避免覆盖禁飞区
            current_grid_display[prev_r][prev_c] = 'P'

        # 标记当前无人机位置为 'D'
        current_grid_display[r][c] = 'D'

        print(f"\n--- 步骤 {i+1}: 移动到 {coords_to_code(r, c)} ---")
        print_current_grid(current_grid_display)
        time.sleep(delay_seconds) # 暂停一段时间

    print("\n--- 路径展示完毕 ---")

def print_current_grid(grid_display):
    """打印当前栅格地图的辅助函数，带行号和列号"""
    col_labels = "  " + " ".join([f"A{c+1}" for c in range(NUM_COLS)]) # 显示 A1-A9
    print(col_labels)
    for r in range(NUM_ROWS):
        row_label = f"B{NUM_ROWS - r}" # 显示 B7-B1
        print(f"{row_label} {' '.join(grid_display[r])}")


def main():
    # 示例禁飞区：题目图1中灰色矩形可能占据A3B3, A4B3, A5B3
    sample_forbidden_codes = ['A3B4', 'A4B4', 'A5B4'] 

    # 规划整个任务路径
    planned_path_codes, initial_grid_state, planned_path_coords = plan_full_patrol_mission(sample_forbidden_codes)

    print("\n--- 完整任务路径 (方格代码) ---")
    print(planned_path_codes)

    print(f"\n完整路径包含 {len(planned_path_codes)} 个方格。")
    print(f"巡查起点: {START_CODE} ({code_to_coords(START_CODE)})")
    if planned_path_coords and planned_path_coords[-1] == code_to_coords(START_CODE):
        print(f"成功返回起点: {coords_to_code(*planned_path_coords[-1])}")
    else:
        print("未能成功返回起点。")

    # 调用逐步路径展示函数
    # 可以调整 delay_seconds 参数来控制动画速度 (0.1秒是较快的，0.5秒较慢)
    display_path_step_by_step(initial_grid_state, planned_path_coords, code_to_coords(START_CODE), delay_seconds=0.5) # 设置较短延迟以便快速查看


if __name__ == "__main__":
    main()
    print("\n请注意: 这份代码专注于路径规划核心算法。实际的无人机控制、图像识别和地面站交互需要进一步的复杂实现。")
    print("全覆盖策略中，通过A*寻找最近未访问点的方式，对于复杂禁飞区可能不是时间最优的覆盖顺序，但能保证覆盖。")