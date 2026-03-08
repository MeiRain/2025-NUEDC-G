import collections
import heapq
import time
import os # 用于清屏

# --- ANSI 颜色代码 ---
COLOR_RED = "\033[1;31m"
COLOR_GRAY = "\033[1;90m"

COLOR_GREEN = "\033[1;32m"
COLOR_BLUE = "\033[1;34m"
COLOR_YELLOW = "\033[1;33m"
COLOR_RESET = "\033[0m"

# --- 平台相关的清屏函数 ---
def clear_screen():
    # for windows
    if os.name == 'nt':
        _ = os.system('cls')
    # for mac and linux(here, os.name is 'posix')
    else:
        _ = os.system('clear')

# --- 全局配置 ---
GRID_WIDTH_CM = 450
GRID_HEIGHT_CM = 350
CELL_SIZE_CM = 50

NUM_COLS = GRID_WIDTH_CM // CELL_SIZE_CM
NUM_ROWS = GRID_HEIGHT_CM // CELL_SIZE_CM

START_CODE = 'I1' # 对应 A9B1 (grid (6,8))

# 定义降落区 (AnBm 格式)
LANDING_ZONE_CODES = ["A7B1", "A9B3"]

# --- 网格单元格状态常量 ---
class CellState:
    EMPTY = '.'
    OBSTACLE = '#'
    PATH = 'P'
    START = 'S'
    LANDING_ZONE = 'L'
    DRONE = 'D'

# --- Grid 类：封装网格操作 ---
class Grid:
    def __init__(self, num_rows, num_cols):
        self.num_rows = num_rows
        self.num_cols = num_cols
        self.grid = [[CellState.EMPTY for _ in range(num_cols)] for _ in range(num_rows)]
        self.obstacle_count = 0 # 记录实际设置的障碍物数量

    def set_cell_state(self, row, col, state):
        if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
            self.grid[row][col] = state
            return True
        return False

    def get_cell_state(self, row, col):
        if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
            return self.grid[row][col]
        return None # Out of bounds

    def is_passable(self, row, col):
        state = self.get_cell_state(row, col)
        return state is not None and state != CellState.OBSTACLE

    def code_to_coords(self, code):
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

        b_index = code.find('B')
        
        if b_index != -1: # 格式如 'A3B3', 'A1B7'
            col_num_str = code[1:b_index]
            try:
                col_index = int(col_num_str) - 1
            except ValueError:
                raise ValueError(f"Invalid column number '{col_num_str}' in code '{code}'. Expected digit(s) after initial letter.")

            row_num_str = code[b_index + 1:]
            try:
                row_original_num = int(row_num_str)
            except ValueError:
                raise ValueError(f"Invalid row number '{row_num_str}' in code '{code}'. Expected digit(s) after 'B'.")
        else: # 格式如 'A1', 'I1', 'C3' (ColumnLetter + RowNumber)
            col_char = code[0]
            col_index = ord(col_char.upper()) - ord('A') # 确保处理大小写

            row_num_str = code[1:]
            try:
                row_original_num = int(row_num_str)
            except ValueError:
                raise ValueError(f"Invalid row number '{row_num_str}' in code '{code}'. Expected digit(s) after column letter.")

        # 将原始行号 (1-7) 转换为内部的 0-6 索引 (7对应0，1对应6)
        row = self.num_rows - row_original_num
        
        if not (0 <= row < self.num_rows and 0 <= col_index < self.num_cols):
            raise ValueError(f"Coordinates ({row}, {col_index}) derived from code {code} are out of grid bounds ({self.num_rows}x{self.num_cols}).")

        return (row, col_index)

    def coords_to_code(self, row, col):
        """
        将栅格坐标 (row, col) 转换为方格代码 (A#B# 格式，例如 'A3B1')。
        """
        if not (0 <= row < self.num_rows and 0 <= col < self.num_cols):
            return "INVALID" # 更友好的错误提示

        col_num_for_display = col + 1 
        row_num_for_display = self.num_rows - row 
        
        return f"A{col_num_for_display}B{row_num_for_display}"

    def print_grid(self, drone_pos=None, path_history=None, visit_counts=None):
        """
        打印当前栅格地图的辅助函数，带行号和列号，支持颜色和动态显示。
        """
        clear_screen()
        print("--- 无人机飞行模拟 ---")
        col_labels = "   " + " ".join([f"A{c+1}" for c in range(self.num_cols)])
        print(col_labels)

        display_grid = [row[:] for row in self.grid] # 复制一份用于显示

        # 标记路径上的访问次数 (如果提供)
        if visit_counts:
            for p_coords, count in visit_counts.items():
                if display_grid[p_coords[0]][p_coords[1]] == CellState.EMPTY: # 不覆盖S, L, #
                     display_grid[p_coords[0]][p_coords[1]] = str(count)

        # 标记历史路径 (如果提供且未被无人机覆盖)
        if path_history:
            for r, c in path_history:
                if display_grid[r][c] == CellState.EMPTY: # 不覆盖S, L, #, D
                    display_grid[r][c] = CellState.PATH
        
        # 标记无人机当前位置
        if drone_pos and self.is_passable(drone_pos[0], drone_pos[1]): # 确保无人机在有效位置
            display_grid[drone_pos[0]][drone_pos[1]] = CellState.DRONE

        for r in range(self.num_rows):
            row_label = f"B{self.num_rows - r}"
            display_elements = []
            for c in range(self.num_cols):
                cell_val = display_grid[r][c]
                
                if cell_val == CellState.EMPTY:
                    display_elements.append("[ ]")
                elif cell_val == CellState.OBSTACLE:
                    display_elements.append(f"{COLOR_GRAY}[#]{COLOR_RESET}")
                elif cell_val == CellState.START:
                    display_elements.append(f"{COLOR_GREEN}[S]{COLOR_RESET}")
                elif cell_val == CellState.LANDING_ZONE:
                    display_elements.append(f"{COLOR_BLUE}[L]{COLOR_RESET}")
                elif cell_val == CellState.DRONE:
                    display_elements.append(f"{COLOR_YELLOW}[D]{COLOR_RESET}")
                elif cell_val == CellState.PATH:
                    display_elements.append(f"{COLOR_RED}[{CellState.PATH}]{COLOR_RESET}")
                elif cell_val.isdigit(): # 访问次数
                    display_elements.append(f"{COLOR_RED}[{cell_val}]{COLOR_RESET}")
                else: # Fallback for unknown states
                    display_elements.append(f"[{cell_val}]")

            print(f"{row_label} {' '.join(display_elements)}")
        
        print("图例: [S]起点 [#]障碍 [N]访问次数 [L]降落区 [D]无人机 [ ]未访问")

# --- A* 寻路算法 ---
def a_star_search(grid_obj, start, goal):
    """
    在给定栅格地图中，使用A*算法查找从起点到终点的最短路径。
    grid_obj: Grid 对象。
    start: 起点坐标 (row, col)。
    goal: 终点坐标 (row, col)。
    返回找到的路径 (坐标列表) 或 None。
    """
    rows, cols = grid_obj.num_rows, grid_obj.num_cols
    
    # 定义移动方向 (上, 下, 左, 右)
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    open_list = [(0, 0, start, [start])] # (f_cost, -g_cost_for_tie_breaking, current_node, path_so_far)
    g_costs = {start: 0}
    heapq.heapify(open_list)

    while open_list:
        f_cost, neg_g_cost, current_node, current_path = heapq.heappop(open_list)
        current_g_cost = -neg_g_cost

        if current_g_cost > g_costs.get(current_node, float('inf')):
            continue

        if current_node == goal:
            return current_path

        for dr, dc in directions:
            neighbor = (current_node[0] + dr, current_node[1] + dc)

            if grid_obj.is_passable(neighbor[0], neighbor[1]):
                new_g_cost = current_g_cost + 1

                if new_g_cost < g_costs.get(neighbor, float('inf')):
                    g_costs[neighbor] = new_g_cost
                    h_cost = abs(neighbor[0] - goal[0]) + abs(neighbor[1] - goal[1]) # 曼哈顿距离
                    new_f_cost = new_g_cost + h_cost
                    
                    new_path = current_path + [neighbor]
                    heapq.heappush(open_list, (new_f_cost, -new_g_cost, neighbor, new_path))
    
    return None

# --- Path Planning Main Function (Row-wise Boustrophedon) ---
def plan_full_patrol_mission(grid_obj, start_coords, landing_zones_coords):
    """
    规划无人机巡查任务的完整路径，采用行优先的往复式（Boustrophedon）覆盖算法。
    包括全覆盖巡查和返回降落区的路径。
    """
    patrol_path = [start_coords]
    current_pos = start_coords
    
    visited_cells_for_coverage = {start_coords} 

    print("\n--- 规划巡查路径 (行优先往复式覆盖禁飞区以外所有方格) ---")

    ideal_sweep_order = []
    # 从最底行 (B1, row 6) 向上 (到 B7, row 0) 遍历
    for r_idx in range(grid_obj.num_rows - 1, -1, -1):
        # 1-based row number for display/pattern determination
        if (grid_obj.num_rows - r_idx) % 2 == 1: # 奇数行（B1, B3, B5, B7） -> 从右到左
            cols_in_row_iter = range(grid_obj.num_cols - 1, -1, -1)
        else: # 偶数行（B2, B4, B6） -> 从左到右
            cols_in_row_iter = range(grid_obj.num_cols)
        
        for c_idx in cols_in_row_iter:
            target_cell = (r_idx, c_idx)
            if grid_obj.is_passable(r_idx, c_idx):
                ideal_sweep_order.append(target_cell)

    # 遍历理想巡查顺序，连接方格
    for target_cell in ideal_sweep_order:
        if target_cell in visited_cells_for_coverage:
            continue
            
        path_segment_to_add = []

        # 直接相邻的检查
        dr = target_cell[0] - current_pos[0]
        dc = target_cell[1] - current_pos[1]
        # 4方向相邻
        is_adjacent = (abs(dr) + abs(dc) == 1) 

        if is_adjacent and grid_obj.is_passable(target_cell[0], target_cell[1]):
            path_segment_to_add = [target_cell]
        else: # 不相邻或因障碍物，则使用A*寻路
            a_star_segment = a_star_search(grid_obj, current_pos, target_cell)
            if a_star_segment:
                path_segment_to_add = a_star_segment[1:] # A*返回的路径包含起点，所以跳过第一个元素
            else:
                # 这种警告很关键，说明存在不可达区域
                print(f"{COLOR_RED}警告: 无法从 {grid_obj.coords_to_code(*current_pos)} 到达 {grid_obj.coords_to_code(*target_cell)}。该方格可能被孤立或无法通过。跳过此方格。{COLOR_RESET}")
                continue

        if path_segment_to_add:
            for cell in path_segment_to_add:
                patrol_path.append(cell)
                visited_cells_for_coverage.add(cell)
            current_pos = patrol_path[-1]
            print(f"已规划到 {grid_obj.coords_to_code(*current_pos)}。 (当前巡查步数: {len(patrol_path)-1})")
            
    # --- Stage 2: Return to Best Landing Zone Path Planning ---
    return_path = []
    last_patrol_pos = patrol_path[-1] # 完成全覆盖后的最终位置

    best_landing_zone_path = None
    min_landing_path_len = float('inf')
    chosen_landing_zone = None

    # 如果最后一个巡查点本身就是降落区，则无需额外路径
    if last_patrol_pos in landing_zones_coords:
        print(f"\n--- 无人机已在降落区 {grid_obj.coords_to_code(*last_patrol_pos)} 完成巡查。无需额外返回路径。---")
        chosen_landing_zone = last_patrol_pos
    else:
        print(f"\n--- 规划返回最佳降落区路径 (从 {grid_obj.coords_to_code(*last_patrol_pos)}) ---")
        if not landing_zones_coords:
            print(f"{COLOR_RED}警告: 未定义任何降落区或所有降落区均被阻挡。无人机将停留在最后一个巡查点。{COLOR_RESET}")
        
        for lz in landing_zones_coords:
            if grid_obj.is_passable(lz[0], lz[1]): # 确保降落区可通行
                temp_path = a_star_search(grid_obj, last_patrol_pos, lz)
                if temp_path and len(temp_path) < min_landing_path_len:
                    min_landing_path_len = len(temp_path)
                    best_landing_zone_path = temp_path
                    chosen_landing_zone = lz
            else:
                print(f"降落区 {grid_obj.coords_to_code(*lz)} 被障碍物阻挡，无法作为降落点。")

        if best_landing_zone_path:
            return_path.extend(best_landing_zone_path[1:]) # 跳过起点
            print(f"返回路径已规划至 {grid_obj.coords_to_code(*chosen_landing_zone)}，长度: {len(return_path)} 步。")
        elif landing_zones_coords: # 如果定义了降落区但没有找到路径
             print(f"{COLOR_RED}错误: 无法找到返回任何降落区的路径。无人机将停留在最后一个巡查点。{COLOR_RESET}")
        
    final_full_path_coords = patrol_path + return_path
    
    return final_full_path_coords, grid_obj, chosen_landing_zone

def get_obstacle_input(grid_obj):
    forbidden_areas = []
    while True:
        try:
            print("\n--- 设置障碍物 ---")
            print("输入障碍物类型 (1: 水平, 2: 垂直, 0: 完成设置): ", end='')
            obs_type = int(input())
            if obs_type == 0:
                break
            if obs_type not in [1, 2]:
                print(f"{COLOR_RED}无效类型，请输入 1 (水平), 2 (垂直) 或 0 (完成)。{COLOR_RESET}")
                continue

            print("输入障碍物起始位置 (例如 A3B5): ", end='')
            start_code = input().strip().upper()
            
            obs_start_coords = grid_obj.code_to_coords(start_code)
            
            potential_obs = []
            for i in range(3): # 3个连续方格
                r, c = obs_start_coords
                if obs_type == 1: # 水平 (A3B5, A4B5, A5B5) -> (r,c), (r,c+1), (r,c+2)
                    potential_obs.append((r, c + i))
                else: # 垂直 (A3B5, A3B4, A3B3) -> (r,c), (r-1,c), (r-2,c)
                    potential_obs.append((r - i, c)) # B5->B3是row减小

            valid_obs_count = 0
            for r, c in potential_obs:
                if 0 <= r < grid_obj.num_rows and 0 <= c < grid_obj.num_cols:
                    # 检查是否与起点或降落区重叠
                    is_start = (r,c) == grid_obj.code_to_coords(START_CODE)
                    is_landing_zone_cell = (r,c) in [grid_obj.code_to_coords(lz_code) for lz_code in LANDING_ZONE_CODES]

                    if is_start or is_landing_zone_cell:
                        print(f"{COLOR_RED}警告: {grid_obj.coords_to_code(r,c)} 是起点或降落区，不能设置为障碍物。{COLOR_RESET}")
                    elif grid_obj.get_cell_state(r,c) == CellState.OBSTACLE:
                        print(f"提示: {grid_obj.coords_to_code(r,c)} 已是障碍物。")
                    else:
                        forbidden_areas.append((r,c))
                        grid_obj.set_cell_state(r,c, CellState.OBSTACLE)
                        valid_obs_count += 1
                else:
                    print(f"{COLOR_YELLOW}警告: 障碍物 {grid_obj.coords_to_code(r,c)} 超出网格边界，已忽略。{COLOR_RESET}")
            
            grid_obj.obstacle_count += valid_obs_count
            print(f"已设置 {valid_obs_count} 个障碍物。当前总障碍物数量：{grid_obj.obstacle_count}")
            grid_obj.print_grid() # 显示当前地图状态
            
        except ValueError as e:
            print(f"{COLOR_RED}输入错误: {e}. 请重试。{COLOR_RESET}")
        except Exception as e:
            print(f"{COLOR_RED}发生未知错误: {e}. 请重试。{COLOR_RESET}")
    return forbidden_areas

def main():
    grid_obj = Grid(NUM_ROWS, NUM_COLS)

    # 1. 设置起点
    try:
        start_coords = grid_obj.code_to_coords(START_CODE)
        if not grid_obj.is_passable(start_coords[0], start_coords[1]):
            print(f"{COLOR_RED}错误: 起点 {START_CODE} 初始状态不可通行。请检查配置。{COLOR_RESET}")
            return
        grid_obj.set_cell_state(start_coords[0], start_coords[1], CellState.START)
    except ValueError as e:
        print(f"{COLOR_RED}起始点代码无效: {e}{COLOR_RESET}")
        return

    # 2. 设置降落区
    landing_zones_coords = []
    for code in LANDING_ZONE_CODES:
        try:
            lz_coords = grid_obj.code_to_coords(code)
            landing_zones_coords.append(lz_coords)
            # 确保降落区不覆盖起点
            if not (lz_coords[0] == start_coords[0] and lz_coords[1] == start_coords[1]):
                grid_obj.set_cell_state(lz_coords[0], lz_coords[1], CellState.LANDING_ZONE)
        except ValueError as e:
            print(f"{COLOR_RED}降落区代码无效 '{code}': {e}{COLOR_RESET}")
            
    print("--- 初始地图设置 ---")
    grid_obj.print_grid()
    input("按 Enter 键继续设置障碍物...")

    # 3. 设置障碍物 (用户交互式)
    get_obstacle_input(grid_obj)
    
    # 重新确认降落区是否被障碍物覆盖
    final_landing_zones_coords = []
    for lz in landing_zones_coords:
        if grid_obj.is_passable(lz[0], lz[1]): # 检查障碍物设置后是否仍可通行
            final_landing_zones_coords.append(lz)
        else:
            print(f"{COLOR_YELLOW}降落区 {grid_obj.coords_to_code(*lz)} 已被设置为障碍物，无法使用。{COLOR_RESET}")


    # 4. 规划任务路径
    print("\n--- 开始规划完整任务路径 ---")
    final_full_path_coords, final_grid_state_obj, chosen_landing_zone = plan_full_patrol_mission(grid_obj, start_coords, final_landing_zones_coords)

    print("\n--- 任务规划完成 ---")
    if final_full_path_coords:
        # 计算覆盖率
        total_passable_cells = 0
        for r in range(grid_obj.num_rows):
            for c in range(grid_obj.num_cols):
                if grid_obj.get_cell_state(r, c) != CellState.OBSTACLE:
                    total_passable_cells += 1
        
        covered_cells = set(p for p in final_full_path_coords if grid_obj.get_cell_state(p[0],p[1]) != CellState.OBSTACLE)
        
        print(f"总步数: {len(final_full_path_coords) - 1}") # 减去起点，只算移动步数
        print(f"覆盖率: {len(covered_cells)} / {total_passable_cells} ({len(covered_cells)/total_passable_cells:.2%}) 个可通行单元格被访问")
        
        # 计算重复步数
        path_counts = collections.Counter(final_full_path_coords)
        repeat_steps = sum(count - 1 for count in path_counts.values() if count > 1)
        print(f"重复步数 (转移): {repeat_steps}")

        print(f"巡查起点: {grid_obj.coords_to_code(*start_coords)}")
        if chosen_landing_zone:
            print(f"任务完成! 最终到达降落区: {grid_obj.coords_to_code(*chosen_landing_zone)}")
        else:
            print(f"任务结束。没有可到达的降落区。无人机停留在 {grid_obj.coords_to_code(*final_full_path_coords[-1])}。")
        
        # 5. 动态模拟与任务报告
        print("\n--- 动态飞行模拟 (V2.0 - 优化版) ---")
        path_history = []
        visited_landing_zones_during_flight = set()

        for i, drone_current_pos in enumerate(final_full_path_coords):
            path_history.append(drone_current_pos)
            
            # 更新访问计数 (C++版本有，这里模仿)
            visit_counts_for_display = collections.Counter(path_history)
            
            grid_obj.print_grid(drone_pos=drone_current_pos, path_history=path_history, visit_counts=visit_counts_for_display)
            
            is_landing = False
            if drone_current_pos in final_landing_zones_coords:
                visited_landing_zones_during_flight.add(drone_current_pos)
                is_landing = True

            print("\n--- 飞行日志 ---")
            print(f"步骤: {i} / {len(final_full_path_coords) - 1}")
            print(f"移动至: {grid_obj.coords_to_code(*drone_current_pos)}{' (降落区)' if is_landing else ''}")
            time.sleep(0.1) # 动画延迟

        # 最终报告
        grid_obj.print_grid(drone_pos=final_full_path_coords[-1], path_history=final_full_path_coords, visit_counts=collections.Counter(final_full_path_coords)) # 确保最终显示完整路径和次数
        
        print("\n--- 降落点报告 ---")
        print("定义的降落点坐标: ", end="")
        for code in LANDING_ZONE_CODES:
            print(code, end=" ")
        print("\n实际经过的降落点:")
        if not visited_landing_zones_during_flight:
            print("无")
        else:
            for wp in sorted(list(visited_landing_zones_during_flight)): # 排序以便输出一致
                print(f"降落点: {grid_obj.coords_to_code(*wp)}")
        
        print("\n--- 任务摘要 ---")
        print(f"最终结束点: {grid_obj.coords_to_code(*final_full_path_coords[-1])}")
        print(f"经过的降落点数量: {len(visited_landing_zones_during_flight)}")

    else:
        print(f"{COLOR_RED}路径规划失败。请检查起点、障碍物和降落区配置。{COLOR_RESET}")

    input("\n按 Enter 键退出...")

if __name__ == "__main__":
    main()
    print("\n请注意: 这份优化后的Python代码现在更接近C++版本的用户体验和信息展示，同时保留了往复式扫描的覆盖策略。")