import collections
import heapq
import time
import os # 用于清屏
import serial # 新增：用于串口通信

# --- ANSI 颜色代码 ---
COLOR_RED = "\033[1;31m"
COLOR_GRAY = "\033[1;90m"
COLOR_GREEN = "\033[1;32m"
COLOR_BLUE = "\033[1;34m"
COLOR_YELLOW = "\033[1;33m"
COLOR_RESET = "\033[0m"

# --- 平台相关的清屏函数 ---
def clear_screen():
    if os.name == 'nt':
        _ = os.system('cls')
    else:
        _ = os.system('clear')

# --- 全局配置 ---
NUM_COLS = 9
NUM_ROWS = 7

# 将 START_CODE 统一为 AXBX 格式
START_CODE = 'A9B1' # 对应 grid (6,8) 

# 定义降落区 (AnBm 格式)
LANDING_ZONE_CODES = ["A7B1", "A9B3"] # 您的降落点只改成了A7B1和A9B3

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

    def reset_grid(self):
        """重置网格到初始空状态，用于新一轮规划"""
        self.grid = [[CellState.EMPTY for _ in range(self.num_cols)] for _ in range(self.num_rows)]
        self.obstacle_count = 0
        # 注意: 起点和降落区会在receive_forbidden_zones中重新设置

    def code_to_coords(self, code):
        b_index = code.find('B')
        if b_index == -1 or b_index == 0 or b_index == len(code) - 1:
            raise ValueError(f"Invalid grid code format: {code}. Expected format like 'A#B#'.")

        col_num_str = code[1:b_index]
        row_num_str = code[b_index + 1:]

        try:
            col_index = int(col_num_str) - 1
            row_original_num = int(row_num_str)
        except ValueError:
            raise ValueError(f"Invalid number in code '{code}'. Expected digit(s) after 'A' and 'B'.")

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
                # 不覆盖S, L, #。只有在当前是EMPTY时才显示访问次数
                if display_grid[p_coords[0]][p_coords[1]] == CellState.EMPTY: 
                    display_grid[p_coords[0]][p_coords[1]] = str(count)

        # 标记历史路径 (如果提供且未被无人机覆盖)
        if path_history:
            for r, c in path_history:
                # 不覆盖S, L, #, D。只有在当前是EMPTY时才显示路径
                if display_grid[r][c] == CellState.EMPTY: 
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

# --- 协议常量 ---
PROTOCOL_HEADER = 0xAA
PROTOCOL_TARGET_ADDRESS = 0xFF

# 包功能ID定义
# 串口屏 -> 树莓派
FUNC_ID_FORBIDDEN_ZONE = 0x01
# 树莓派 -> 2.4G 模块/飞控
FUNC_ID_FULL_PATH = 0x02 # 新增：发送完整航线的功能ID
# FUNC_ID_WAYPOINT = 0x03 # 发送单个航点 (航点坐标) - 此版本中已不使用，但保留

def calculate_checksum(data_bytes):
    checksum = sum(data_bytes) & 0xFF # 取低8位
    return checksum

def init_serial_port(port, baudrate):
    try:
        ser = serial.Serial(port, baudrate, timeout=0.5) # 设置读取超时
        print(f"串口 {port} 初始化成功，波特率 {baudrate}。")
        return ser
    except serial.SerialException as e:
        print(f"{COLOR_RED}错误: 无法打开串口 {port}: {e}{COLOR_RESET}")
        return None

def _send_protocol_packet(ser_port, func_id, payload_bytes):
    data_length = len(payload_bytes)

    if data_length > 255:
        print(f"{COLOR_RED}错误: 数据包长度 {data_length} 超过最大允许值255字节。无法发送此包。{COLOR_RESET}")
        return False

    # 构建用于校验和计算的包
    temp_packet_for_checksum = bytearray([
        PROTOCOL_HEADER,
        PROTOCOL_TARGET_ADDRESS,
        func_id,
        data_length
    ])
    temp_packet_for_checksum.extend(payload_bytes)

    checksum = calculate_checksum(temp_packet_for_checksum)

    # 构建完整数据包
    full_packet = bytearray([
        PROTOCOL_HEADER,
        PROTOCOL_TARGET_ADDRESS,
        func_id,
        data_length
    ])
    full_packet.extend(payload_bytes)
    full_packet.append(checksum) # 添加校验和

    try:
        ser_port.write(full_packet)
        print(f"发送到 {ser_port.port} (HEX): {full_packet.hex()}")
        return True
    except serial.SerialException as e:
        print(f"{COLOR_RED}发送到 {ser_port.port} 时发生错误: {e}{COLOR_RESET}")
        return False

def receive_forbidden_zones(ser_screen, grid_obj):
    print("\n等待串口屏发送禁飞区数据 (协议包，收集3个坐标)...")

    # 清空输入缓冲区，确保只处理最新数据
    ser_screen.reset_input_buffer()

    # 重置网格并设置起点和降落区
    grid_obj.reset_grid()

    start_coords = grid_obj.code_to_coords(START_CODE)
    grid_obj.set_cell_state(start_coords[0], start_coords[1], CellState.START)

    current_landing_zones_coords = []
    for code in LANDING_ZONE_CODES:
        try:
            lz_coords = grid_obj.code_to_coords(code)
            current_landing_zones_coords.append(lz_coords)
            # 只有当降落区不是起点时才标记
            if not (lz_coords[0] == start_coords[0] and lz_coords[1] == start_coords[1]):
                grid_obj.set_cell_state(lz_coords[0], lz_coords[1], CellState.LANDING_ZONE)
        except ValueError as e:
            print(f"{COLOR_RED}警告: 降落区代码 '{code}' 无效: {e}{COLOR_RESET}")


    received_coords_list = []
    required_coords_count = 3 # 需要接收的禁飞区坐标数量

    while len(received_coords_list) < required_coords_count:
        try:
            # 尝试读取包头 (4字节)
            header_bytes = ser_screen.read(4) 

            if not header_bytes:
                time.sleep(0.01) # 短暂等待，避免CPU空转
                continue

            if len(header_bytes) < 4:
                print(f"{COLOR_YELLOW}警告: 收到不完整头部 ({len(header_bytes)}/4)。尝试同步...{COLOR_RESET}")
                # 尝试重新同步到下一个包头
                ser_screen.read_until(bytes([PROTOCOL_HEADER]))
                continue

            header = header_bytes[0]
            target_address = header_bytes[1]
            func_id = header_bytes[2]
            data_length = header_bytes[3]

            # 检查包头和目标地址是否匹配协议
            if header != PROTOCOL_HEADER or target_address != PROTOCOL_TARGET_ADDRESS:
                print(f"{COLOR_RED}警告: 收到无效包头或目标地址: {header_bytes.hex()}. 尝试同步...{COLOR_RESET}")
                ser_screen.read_until(bytes([PROTOCOL_HEADER])) # 尝试重新同步
                continue
            
            # 读取有效载荷和校验和 (data_length + 1 字节)
            payload_and_checksum_bytes = ser_screen.read(data_length + 1)

            if len(payload_and_checksum_bytes) < (data_length + 1):
                print(f"{COLOR_RED}警告: 接收数据不足 ({len(payload_and_checksum_bytes)}/{data_length + 1})，可能发生传输错误。丢弃此包。{COLOR_RESET}")
                continue

            payload_bytes = payload_and_checksum_bytes[:-1]
            received_checksum = payload_and_checksum_bytes[-1]

            # 计算校验和并验证
            packet_for_checksum_calc = bytearray(header_bytes)
            packet_for_checksum_calc.extend(payload_bytes)
            calculated_checksum = calculate_checksum(packet_for_checksum_calc)

            if calculated_checksum != received_checksum:
                print(f"{COLOR_RED}警告: 校验和不匹配。接收: {received_checksum}, 计算: {calculated_checksum}. 数据: {payload_bytes.hex()}. 丢弃此包。{COLOR_RESET}")
                continue

            print(f"收到有效协议包，功能ID: {hex(func_id)}")

            if func_id == FUNC_ID_FORBIDDEN_ZONE:
                if len(payload_bytes) == 2: # 禁飞区数据应为2字节 (col, row)
                    col_num_1_idx = payload_bytes[0]
                    row_num_1_idx = payload_bytes[1]

                    try:
                        col = col_num_1_idx - 1
                        row = grid_obj.num_rows - row_num_1_idx

                        if not (0 <= row < grid_obj.num_rows and 0 <= col < grid_obj.num_cols):
                            print(f"{COLOR_RED}警告: 接收到的坐标 ({col_num_1_idx}, {row_num_1_idx}) 超出网格边界。{COLOR_RESET}")
                            continue

                        current_coords = (row, col)
                        print(f"已接收坐标: {grid_obj.coords_to_code(*current_coords)}")
                        received_coords_list.append(current_coords)
                        grid_obj.print_grid() # 每次接收到一个坐标就刷新地图
                    except Exception as e:
                        print(f"{COLOR_RED}解析坐标错误: {payload_bytes.hex()} -> {e}{COLOR_RESET}")
                else:
                    print(f"{COLOR_RED}警告: 禁飞区数据负载长度错误: {payload_bytes.hex()}. 期望 2 字节 (col, row)。{COLOR_RESET}")
            else:
                print(f"{COLOR_YELLOW}收到非禁飞区功能ID {hex(func_id)}。等待禁飞区坐标中...{COLOR_RESET}")

        except serial.SerialException as e:
            print(f"{COLOR_RED}串口通信错误: {e}{COLOR_RESET}")
            return None, None # 返回 None 表示发生错误
        except Exception as e:
            print(f"{COLOR_RED}处理串口数据时发生未知错误: {e}{COLOR_RESET}")
            ser_screen.reset_input_buffer() # 尝试清空缓冲区
            time.sleep(0.1) # 短暂等待

    print(f"\n{COLOR_GREEN}已接收到 {required_coords_count} 个禁飞区坐标。开始设置障碍物。{COLOR_RESET}")
    forbidden_areas = []

    # 简单判断是否构成水平或垂直线段
    rows = [c[0] for c in received_coords_list]
    cols = [c[1] for c in received_coords_list]

    is_horizontal = len(set(rows)) == 1 and len(set(cols)) == required_coords_count
    is_vertical = len(set(cols)) == 1 and len(set(rows)) == required_coords_count

    if is_horizontal:
        r_fixed = rows[0]
        c_min, c_max = min(cols), max(cols)
        # 检查坐标是否连续
        if all(c_min + i in cols for i in range(required_coords_count)):
            print(f"{COLOR_GREEN}识别为水平障碍物。{COLOR_RESET}")
            for i in range(required_coords_count):
                forbidden_areas.append((r_fixed, c_min + i))
        else:
            print(f"{COLOR_YELLOW}警告: 坐标在同一行但不连续，按独立障碍物处理。{COLOR_RESET}")
            forbidden_areas.extend(received_coords_list)
    elif is_vertical:
        c_fixed = cols[0]
        r_min, r_max = min(rows), max(rows)
        # 检查坐标是否连续
        if all(r_min + i in rows for i in range(required_coords_count)):
            print(f"{COLOR_GREEN}识别为垂直障碍物。{COLOR_RESET}")
            for i in range(required_coords_count):
                forbidden_areas.append((r_min + i, c_fixed))
        else:
            print(f"{COLOR_YELLOW}警告: 坐标在同一列但不连续，按独立障碍物处理。{COLOR_RESET}")
            forbidden_areas.extend(received_coords_list)
    else:
        print(f"{COLOR_YELLOW}警告: 坐标不构成标准的水平或垂直障碍物，按独立障碍物处理。{COLOR_RESET}")
        forbidden_areas.extend(received_coords_list) # 如果不构成线，则每个坐标都是独立障碍物


    valid_obs_count = 0
    for r, c in forbidden_areas:
        is_start_cell = (r, c) == start_coords
        # 检查是否是起点或已经是障碍物
        if is_start_cell:
            print(f"{COLOR_RED}警告: 坐标 {grid_obj.coords_to_code(r,c)} 是起点，不能设置为障碍物。{COLOR_RESET}")
        elif grid_obj.get_cell_state(r, c) == CellState.OBSTACLE:
            # 已经设置过的障碍物，跳过
            pass 
        else:
            grid_obj.set_cell_state(r, c, CellState.OBSTACLE)
            valid_obs_count += 1
            print(f"   设置障碍物: {grid_obj.coords_to_code(r, c)}")

    grid_obj.obstacle_count += valid_obs_count # 更新总障碍物数量
    print(f"{COLOR_GREEN}已设置 {valid_obs_count} 个障碍物。当前总障碍物数量：{grid_obj.obstacle_count}{COLOR_RESET}")
    grid_obj.print_grid() # 显示更新后的地图

    # 过滤掉被障碍物覆盖的降落区
    final_landing_zones_coords = [
        lz for lz in current_landing_zones_coords
        if grid_obj.is_passable(lz[0], lz[1])
    ]
    print(f"可用的降落区（过滤后）: {[grid_obj.coords_to_code(*lz) for lz in final_landing_zones_coords]}")


    return forbidden_areas, final_landing_zones_coords

def send_path_to_flight_controller(ser_2g_module, grid_obj, path_coords, chosen_landing_zone):
    if not path_coords:
        print(f"{COLOR_YELLOW}无路径可发送给飞控。{COLOR_RESET}")
        return

    print("准备一次性发送完整航线数据到 2.4G 模块...")

    full_path_payload = bytearray()
    for r, c in path_coords:
        # 将内部坐标转换为飞控期望的 1-based col_num 和 1-based row_num
        col_num_1_idx = c + 1
        row_num_1_idx = grid_obj.num_rows - r

        full_path_payload.append(col_num_1_idx)
        full_path_payload.append(row_num_1_idx)
    
    # 发送协议包
    if not _send_protocol_packet(ser_2g_module, FUNC_ID_FULL_PATH, full_path_payload):
        print(f"{COLOR_RED}发送完整航线数据失败。{COLOR_RESET}")
    else:
        print(f"{COLOR_GREEN}完整航线数据发送成功！总航点数量: {len(path_coords)}{COLOR_RESET}")

def a_star_search(grid_obj, start, goal):
    # 4个方向移动：上、下、左、右
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    # open_list 存储 (f_cost, -g_cost, current_node, path_to_current_node)
    # -g_cost 用于在 f_cost 相同的情况下，优先选择 g_cost 较小的 (更短路径)
    open_list = [(0, 0, start, [start])]
    g_costs = {start: 0} # 从起点到每个节点的实际代价
    heapq.heapify(open_list)

    while open_list:
        f_cost, neg_g_cost, current_node, current_path = heapq.heappop(open_list)
        current_g_cost = -neg_g_cost

        # 如果已经找到了一条更短的到达 current_node 的路径，则跳过
        if current_g_cost > g_costs.get(current_node, float('inf')):
            continue

        if current_node == goal:
            return current_path

        for dr, dc in directions:
            neighbor = (current_node[0] + dr, current_node[1] + dc)

            if grid_obj.is_passable(neighbor[0], neighbor[1]):
                new_g_cost = current_g_cost + 1 # 每移动一步代价加1

                if new_g_cost < g_costs.get(neighbor, float('inf')):
                    g_costs[neighbor] = new_g_cost
                    # Manhattan 距离作为启发式函数 h(n)
                    h_cost = abs(neighbor[0] - goal[0]) + abs(neighbor[1] - goal[1])
                    new_f_cost = new_g_cost + h_cost

                    new_path = current_path + [neighbor]
                    heapq.heappush(open_list, (new_f_cost, -new_g_cost, neighbor, new_path))
    return None # 没有找到路径

def plan_full_patrol_mission(grid_obj, start_coords, landing_zones_coords):
    """
    优化后的无人机完整巡查任务路径规划。
    采用更灵活的覆盖策略，而非严格的行优先扫描，优先探索相邻可达的未访问单元格，
    如果无相邻，则寻路到最近的未访问单元格。
    """
    patrol_path = [start_coords]
    current_pos = start_coords
    
    # 获取所有可通行的单元格
    all_passable_cells = set()
    for r in range(grid_obj.num_rows):
        for c in range(grid_obj.num_cols):
            if grid_obj.is_passable(r, c):
                all_passable_cells.add((r, c))

    # 记录未访问的可通行单元格
    unvisited_cells = all_passable_cells.copy()
    if start_coords in unvisited_cells:
        unvisited_cells.remove(start_coords) # 起点已访问

    print("\n--- 规划巡查路径 (灵活覆盖禁飞区以外所有可通行方格) ---")

    # 4个方向移动：上、下、左、右 (用于查找相邻单元格)
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    while unvisited_cells:
        next_target = None
        path_segment_to_add = None

        # 1. 优先尝试寻找相邻的、未访问的可通行单元格
        for dr, dc in directions:
            neighbor = (current_pos[0] + dr, current_pos[1] + dc)
            if neighbor in unvisited_cells and grid_obj.is_passable(neighbor[0], neighbor[1]):
                next_target = neighbor
                path_segment_to_add = [neighbor] # 直接移动到相邻单元格
                break # 找到相邻目标，跳出循环

        # 2. 如果没有相邻的未访问单元格，则寻找所有未访问单元格中最近的一个
        if next_target is None:
            best_path_len = float('inf')
            temp_best_target = None
            temp_best_path = None

            # 遍历所有未访问的单元格，找到最近的可达目标
            for target_cell in list(unvisited_cells): # 复制一份，防止在迭代中修改
                a_star_segment = a_star_search(grid_obj, current_pos, target_cell)
                if a_star_segment:
                    # 如果找到路径，且比当前找到的最短路径更短
                    if len(a_star_segment) < best_path_len:
                        best_path_len = len(a_star_segment)
                        temp_best_target = target_cell
                        temp_best_path = a_star_segment
            
            if temp_best_target:
                next_target = temp_best_target
                path_segment_to_add = temp_best_path[1:] # 移除起点，因为起点已在 current_pos 中
            else:
                # 警告：当前位置无法到达任何剩余的未访问单元格（它们可能被孤立）
                print(f"{COLOR_RED}警告: 无法从 {grid_obj.coords_to_code(*current_pos)} 到达任何剩余的未访问方格。这些方格可能被障碍物孤立。{COLOR_RESET}")
                # 将所有无法到达的单元格从 unvisited_cells 中移除，避免无限尝试
                unreachable_cells = set()
                for cell in unvisited_cells:
                    if a_star_search(grid_obj, current_pos, cell) is None:
                        unreachable_cells.add(cell)
                for cell in unreachable_cells:
                    unvisited_cells.remove(cell)
                    print(f"  方格 {grid_obj.coords_to_code(*cell)} 被视为不可达并跳过。")
                break # 退出主循环，因为没有更多可达的未访问单元格

        # 3. 将找到的路径段添加到总路径中，并更新已访问单元格
        if path_segment_to_add:
            for cell in path_segment_to_add:
                patrol_path.append(cell)
                if cell in unvisited_cells: # 确保只移除未访问过的
                    unvisited_cells.remove(cell) 
            current_pos = patrol_path[-1] # 更新当前位置
            print(f"已规划到 {grid_obj.coords_to_code(*current_pos)}。 (当前巡查步数: {len(patrol_path)-1})")
        # else: 如果 next_target 为None 且 path_segment_to_add 也为None，说明已处理无法到达的情况，循环会退出。

    # --- 规划返回降落区的路径 ---
    return_path = []
    last_patrol_pos = patrol_path[-1] # 巡查任务的最终位置

    best_landing_zone_path = None
    min_landing_path_len = float('inf')
    chosen_landing_zone = None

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
            return_path.extend(best_landing_zone_path[1:]) # 移除起点
            print(f"返回路径已规划至 {grid_obj.coords_to_code(*chosen_landing_zone)}，长度: {len(return_path)} 步。")
        elif landing_zones_coords: # 即使有降落区但无法到达
            print(f"{COLOR_RED}错误: 无法找到返回任何降落区的路径。无人机将停留在最后一个巡查点。{COLOR_RESET}")
    
    final_full_path_coords = patrol_path + return_path # 完整的路径

    return final_full_path_coords, grid_obj, chosen_landing_zone

def main():
    grid_obj = Grid(NUM_ROWS, NUM_COLS)

    SERIAL_PORT_SCREEN = '/dev/TJC' # 串口屏的串口
    SERIAL_PORT_2G_MODULE = '/dev/ttyAMA3' # 2.4G 模块的串口
    BAUDRATE = 115200

    ser_screen = init_serial_port(SERIAL_PORT_SCREEN, BAUDRATE)
    ser_2g_module = init_serial_port(SERIAL_PORT_2G_MODULE, BAUDRATE)

    if not ser_screen or not ser_2g_module:
        print(f"{COLOR_RED}无法初始化所有串口，程序退出。{COLOR_RESET}")
        return
    print("无人机规划系统已启动，等待串口屏输入...")

    grid_obj.print_grid() # 初始显示空地图

    while True:
        try:
            # 接收禁飞区数据
            forbidden_areas_coords, final_landing_zones_coords = receive_forbidden_zones(ser_screen, grid_obj)

            if forbidden_areas_coords is None:
                print(f"{COLOR_RED}禁飞区数据接收失败或串口错误，重试...{COLOR_RESET}")
                time.sleep(1)
                continue

            # 检查起点是否被障碍物阻挡
            start_coords = grid_obj.code_to_coords(START_CODE)
            if not grid_obj.is_passable(start_coords[0], start_coords[1]):
                print(f"{COLOR_RED}错误: 起点 {START_CODE} 被设置为障碍物或无法通行，无法规划。请重新设置禁飞区。{COLOR_RESET}")
                grid_obj.print_grid()
                # 等待用户处理
                print(f"\n{COLOR_GREEN}--- 本次规划完成。等待下一次禁飞区输入 (需要3个坐标) ---{COLOR_RESET}")
                print("按 Enter 键清屏或等待串口屏发送 'clear' 命令...")
                waiting_for_input = True
                while waiting_for_input:
                    try:
                        line = ser_screen.readline().decode('ascii', errors='ignore').strip()
                        if line:
                            print(f"Received from serial screen: '{line}'")
                            if "clear" in line.lower():
                                print(f"{COLOR_GREEN}收到 'clear' 命令，模拟 Enter 键。{COLOR_RESET}")
                                waiting_for_input = False
                                break
                        time.sleep(0.05)
                    except serial.SerialException as e:
                        print(f"{COLOR_RED}串口读取错误: {e}{COLOR_RESET}")
                        time.sleep(1)
                        break
                    except KeyboardInterrupt:
                        raise
                    except Exception as e:
                        print(f"{COLOR_RED}等待串口输入时发生未知错误: {e}{COLOR_RESET}")
                        time.sleep(0.05)
                grid_obj.print_grid()
                continue


            # 规划完整巡查任务路径
            planned_path_coords, final_grid_state_obj, chosen_landing_zone = plan_full_patrol_mission(grid_obj, start_coords, final_landing_zones_coords)

            # --- 串口屏绘图坐标映射 ---
            # 这是为了将栅格坐标 (A1B7等) 映射到串口屏上的实际像素坐标，以便绘制线条
            # 这里的数值需要根据您实际的串口屏布局进行精确调整
            url_map = {
                "A1": 110, "A2": 180, "A3": 250, "A4": 320, "A5": 390,
                "A6": 460, "A7": 530, "A8": 600, "A9": 670,
                "B7": 110, "B6": 180, "B5": 250, "B4": 320, "B3": 390,
                "B2": 460, "B1": 530
            }

            # 串口屏颜色代码 (Nextion/TJC 串口屏通常使用 16 位颜色值)
            GREEN_SERIAL_STR = "1024"  # 绿色 (0x0400)
            RED_SERIAL_STR = "63488"   # 红色 (0xF800)

            def get_screen_coords_from_grid_code(grid_code, mapping):
                """
                将网格代码 (A#B#) 转换为串口屏的 (x, y) 像素坐标。
                """
                b_index = grid_code.find('B')
                if b_index == -1:
                    raise ValueError(f"串口屏映射的网格代码格式无效: {grid_code}。应为 A#B# 格式。")

                col_part = grid_code[0:b_index] # 例如 "A1"
                row_part = grid_code[b_index:]  # 例如 "B7"

                x = mapping[col_part]
                y = mapping[row_part]
                return x, y

            # 计算每段路径的遍历次数，用于颜色显示
            segment_traversal_counts = collections.defaultdict(int)
            if planned_path_coords:
                for i in range(len(planned_path_coords) - 1):
                    node1 = planned_path_coords[i]
                    node2 = planned_path_coords[i+1]
                    # 使用排序后的元组作为键，确保 (A,B) 和 (B,A) 算作同一段
                    physical_segment = tuple(sorted((node1, node2))) 
                    segment_traversal_counts[physical_segment] += 1

            print("\n--- 逐段发送串口屏命令 (用于串口屏显示) ---")

            if planned_path_coords:
                for i in range(len(planned_path_coords) - 1):
                    node1_coords = planned_path_coords[i]
                    node2_coords = planned_path_coords[i+1]

                    code1 = grid_obj.coords_to_code(*node1_coords)
                    code2 = grid_obj.coords_to_code(*node2_coords)

                    x1, y1 = get_screen_coords_from_grid_code(code1, url_map)
                    x2, y2 = get_screen_coords_from_grid_code(code2, url_map)

                    physical_segment = tuple(sorted((node1_coords, node2_coords)))
                    traversal_count = segment_traversal_counts[physical_segment]

                    # 根据遍历次数选择颜色
                    color_to_use_str = GREEN_SERIAL_STR if traversal_count == 1 else RED_SERIAL_STR

                    # 串口屏绘制线条命令
                    command = f"line {x1},{y1},{x2},{y2},{color_to_use_str}"

                    try:
                        # 发送命令，并添加结束符 0xFF 0xFF 0xFF
                        ser_screen.write(command.encode('ascii') + b'\xff\xff\xff')
                    except serial.SerialException as e:
                        print(f"{COLOR_RED}发送串口屏命令 '{command}' 时发生错误: {e}{COLOR_RESET}")
                        break # 如果串口出错，停止发送

                print(f"{COLOR_GREEN}线条逐段绘制命令发送完成。{COLOR_RESET}")
            else:
                print(f"{COLOR_YELLOW}路径为空，未生成任何串口屏线条绘制命令。{COLOR_RESET}")

            print(f"\n{COLOR_GREEN}--- 任务规划完成 ---{COLOR_RESET}")
            if planned_path_coords:
                # 统计覆盖率
                total_passable_cells = 0
                for r in range(grid_obj.num_rows):
                    for c in range(grid_obj.num_cols):
                        if grid_obj.get_cell_state(r, c) != CellState.OBSTACLE:
                            total_passable_cells += 1

                covered_cells = set(p for p in planned_path_coords if grid_obj.get_cell_state(p[0],p[1]) != CellState.OBSTACLE)

                print(f"总步数: {len(planned_path_coords) - 1}")
                print(f"覆盖率: {len(covered_cells)} / {total_passable_cells} ({len(covered_cells)/total_passable_cells:.2%}) 个可通行单元格被访问")

                path_counts = collections.Counter(planned_path_coords)
                repeat_steps = sum(count - 1 for count in path_counts.values() if count > 1)
                print(f"重复步数 (转移): {repeat_steps}")

                print(f"巡查起点: {grid_obj.coords_to_code(*start_coords)}")
                if chosen_landing_zone:
                    print(f"任务完成! 最终到达降落区: {grid_obj.coords_to_code(*chosen_landing_zone)}")
                else:
                    print(f"任务结束。没有可到达的降落区。无人机停留在 {grid_obj.coords_to_code(*planned_path_coords[-1])}。")

                # 将完整路径发送给飞控模块
                send_path_to_flight_controller(ser_2g_module, grid_obj, planned_path_coords, chosen_landing_zone)


                # --- 动态飞行模拟 (V2.0 - 优化版) ---
                print("\n--- 动态飞行模拟 ---")
                path_history = []
                visited_landing_zones_during_flight = set() # 记录飞行过程中经过的降落区

                for i, drone_current_pos in enumerate(planned_path_coords):
                    path_history.append(drone_current_pos) # 记录走过的路径
                    
                    # 实时更新访问次数，用于显示
                    visit_counts_for_display = collections.Counter(path_history)

                    grid_obj.print_grid(drone_pos=drone_current_pos, path_history=path_history, visit_counts=visit_counts_for_display)

                    is_landing = False
                    if drone_current_pos in final_landing_zones_coords:
                        visited_landing_zones_during_flight.add(drone_current_pos)
                        is_landing = True

                    print("\n--- 飞行日志 ---")
                    print(f"步骤: {i} / {len(planned_path_coords) - 1}")
                    print(f"移动至: {grid_obj.coords_to_code(*drone_current_pos)}{' (降落区)' if is_landing else ''}")
                    time.sleep(0.1) # 模拟飞行延时

                # 飞行结束，显示最终状态
                grid_obj.print_grid(drone_pos=planned_path_coords[-1], path_history=planned_path_coords, visit_counts=collections.Counter(planned_path_coords))

            else:
                print(f"{COLOR_RED}路径规划失败。请检查起点、障碍物和降落区配置。{COLOR_RESET}")
                grid_obj.print_grid()

            print(f"\n{COLOR_GREEN}--- 本次规划完成。等待下一次禁飞区输入 (需要3个坐标) ---{COLOR_RESET}")
            # 修改开始: 将 input() 替换为非阻塞的串口监听
            print("按 Enter 键清屏或等待串口屏发送 'clear' 命令...")
            waiting_for_input = True
            while waiting_for_input:
                try:
                    # 读取串口屏发送的行数据，设置短超时
                    line = ser_screen.readline().decode('ascii', errors='ignore').strip()
                    if line:
                        print(f"Received from serial screen: '{line}'")
                        if "clear" in line.lower(): # 检查是否包含 'clear' 字符串 (不区分大小写)
                            print(f"{COLOR_GREEN}收到 'clear' 命令，模拟 Enter 键。{COLOR_RESET}")
                            waiting_for_input = False # 退出等待循环
                            break
                    # 如果没有收到数据，短暂等待，避免CPU空转
                    time.sleep(0.05) 
                except serial.SerialException as e:
                    print(f"{COLOR_RED}串口读取错误: {e}{COLOR_RESET}")
                    time.sleep(1) # 发生串口错误时等待更长时间
                    break # 退出等待循环，避免死循环
                except KeyboardInterrupt:
                    raise # 重新抛出 KeyboardInterrupt，让外层 try-except 捕获

        except KeyboardInterrupt:
            print(f"\n{COLOR_YELLOW}程序被用户中断。{COLOR_RESET}")
            break
        except Exception as e:
            print(f"{COLOR_RED}主循环中发生未知错误: {e}{COLOR_RESET}")
            time.sleep(1) # 发生错误时等待一段时间再重试

    if ser_screen and ser_screen.is_open:
        ser_screen.close()
        print(f"串口 {SERIAL_PORT_SCREEN} 已关闭。")
    if ser_2g_module and ser_2g_module.is_open:
        ser_2g_module.close()
        print(f"串口 {SERIAL_PORT_2G_MODULE} 已关闭。")
    print("程序已退出。")

if __name__ == "__main__":
    main()