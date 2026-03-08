import collections
import heapq
import time
import os
import serial
import struct

# --- 颜色常量 ---
COLOR_RED = "\033[1;31m"
COLOR_GRAY = "\033[1;90m"
COLOR_GREEN = "\033[1;32m"
COLOR_BLUE = "\033[1;34m"
COLOR_YELLOW = "\033[1;33m"
COLOR_RESET = "\033[0m"

# --- 网格和环境配置 ---
GRID_WIDTH_CM = 450
GRID_HEIGHT_CM = 350
CELL_SIZE_CM = 50

NUM_COLS = GRID_WIDTH_CM // CELL_SIZE_CM
NUM_ROWS = GRID_HEIGHT_CM // CELL_SIZE_CM

START_CODE = 'A9B1' # 起点网格代码
LANDING_ZONE_CODES = ["A7B1", "A9B3"] # 降落区网格代码

# --- 单元格状态定义 ---
class CellState:
    EMPTY = '.'
    OBSTACLE = '#'
    PATH = 'P'
    START = 'S'
    LANDING_ZONE = 'L'
    DRONE = 'D'

# --- 网格类 ---
class Grid:
    def __init__(self, num_rows, num_cols):
        self.num_rows = num_rows
        self.num_cols = num_cols
        self.grid = [[CellState.EMPTY for _ in range(num_cols)] for _ in range(num_rows)]
        self.obstacle_count = 0

    def set_cell_state(self, row, col, state):
        """设置指定单元格的状态"""
        if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
            self.grid[row][col] = state
            return True
        return False

    def get_cell_state(self, row, col):
        """获取指定单元格的状态"""
        if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
            return self.grid[row][col]
        return None

    def is_passable(self, row, col):
        """检查单元格是否可通行（非障碍物）"""
        state = self.get_cell_state(row, col)
        return state is not None and state != CellState.OBSTACLE

    def reset_grid(self):
        """重置网格，清空所有障碍物"""
        self.grid = [[CellState.EMPTY for _ in range(self.num_cols)] for _ in range(self.num_rows)]
        self.obstacle_count = 0

    def code_to_coords(self, code):
        """将网格代码（如 'A9B1'）转换为 (行, 列) 坐标"""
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

        # 将屏幕显示行号（从下到上）转换为内部网格索引（从上到下）
        row = self.num_rows - row_original_num
        
        if not (0 <= row < self.num_rows and 0 <= col_index < self.num_cols):
            raise ValueError(f"Coordinates ({row}, {col_index}) derived from code {code} are out of grid bounds ({self.num_rows}x{self.num_cols}).")

        return (row, col_index)

    def coords_to_code(self, row, col):
        """将 (行, 列) 坐标转换为网格代码（如 'A9B1'）"""
        if not (0 <= row < self.num_rows and 0 <= col < self.num_cols):
            return "INVALID"

        col_num_for_display = col + 1
        row_num_for_display = self.num_rows - row # 转换为屏幕显示行号
        
        return f"A{col_num_for_display}B{row_num_for_display}"

    def print_grid(self, drone_pos=None, path=None):
        """打印当前网格的状态，用于可视化调试"""
        os.system('cls' if os.name == 'nt' else 'clear') # 清屏
        print(f"\n--- 当前网格状态 ({self.num_rows}x{self.num_cols}) ---")
        # 打印列号
        print("   " + "".join([f"{c+1:<2}" for c in range(self.num_cols)]))
        print("  " + "-" * (self.num_cols * 2))

        for r in range(self.num_rows):
            # 打印行号（按屏幕显示习惯，从上到下递减）
            row_display_num = self.num_rows - r
            print(f"{row_display_num:<2}|", end="")
            for c in range(self.num_cols):
                cell_char = self.grid[r][c]
                color = COLOR_RESET # 默认颜色

                if (r, c) == drone_pos:
                    cell_char = CellState.DRONE
                    color = COLOR_BLUE
                elif path and (r, c) in path:
                    cell_char = CellState.PATH
                    color = COLOR_GREEN
                elif cell_char == CellState.OBSTACLE:
                    color = COLOR_RED
                elif cell_char == CellState.START:
                    color = COLOR_YELLOW
                elif cell_char == CellState.LANDING_ZONE:
                    color = COLOR_BLUE # 降落区颜色
                elif cell_char == CellState.EMPTY:
                    color = COLOR_GRAY # 空单元格颜色

                print(f"{color}{cell_char}{COLOR_RESET} ", end="")
            print() # 换行
        print("------------------------------------------")

# --- 协议常量 ---
PROTOCOL_HEADER = 0xAA # 协议头
PROTOCOL_TARGET_ADDRESS = 0xFF # 目标地址

FUNC_ID_FORBIDDEN_ZONE = 0x01 # 禁飞区功能ID
FUNC_ID_FULL_PATH = 0x02      # 完整路径功能ID
FUNC_ID_ANIMAL_DATA = 0x03    # 动物数据功能ID

# --- 动物映射 ---
ANIMAL_MAP = {
    0x01: "老虎",
    0x02: "大象",
    0x03: "狼",
    0x04: "猴",
    0x05: "孔雀"
}
ANIMAL_TYPE_TO_ID = {v: k for k, v in ANIMAL_MAP.items()}

# --- 串口通信辅助函数 ---
def calculate_checksum(data_bytes):
    """计算数据包的校验和（所有字节之和的低8位）"""
    checksum = sum(data_bytes) & 0xFF
    return checksum

def init_serial_port(port, baudrate):
    """初始化串口"""
    try:
        ser = serial.Serial(port, baudrate, timeout=0.5) # 设置读取超时
        print(f"串口 {port} 初始化成功，波特率 {baudrate}。")
        return ser
    except serial.SerialException as e:
        print(f"{COLOR_RED}错误: 无法打开串口 {port}: {e}{COLOR_RESET}")
        return None

def _send_protocol_packet(ser_port, func_id, payload_bytes):
    """
    发送一个符合自定义协议的数据包。
    格式: AA FF FuncID DataLength Payload Checksum
    """
    data_length = len(payload_bytes)

    if data_length > 255:
        print(f"{COLOR_RED}错误: 数据包长度 {data_length} 超过最大允许值255字节。无法发送此包。{COLOR_RESET}")
        return False

    # 构建用于校验和计算的临时包
    temp_packet_for_checksum = bytearray([
        PROTOCOL_HEADER,
        PROTOCOL_TARGET_ADDRESS,
        func_id,
        data_length
    ])
    temp_packet_for_checksum.extend(payload_bytes)
    checksum = calculate_checksum(temp_packet_for_checksum)

    # 构建完整的最终数据包
    full_packet = bytearray([
        PROTOCOL_HEADER,
        PROTOCOL_TARGET_ADDRESS,
        func_id,
        data_length
    ])
    full_packet.extend(payload_bytes)
    full_packet.append(checksum)

    try:
        ser_port.write(full_packet)
        print(f"发送到 {ser_port.port} (HEX): {full_packet.hex()}")
        time.sleep(0.05) # 短暂延时，避免发送过快
        return True
    except serial.SerialException as e:
        print(f"{COLOR_RED}发送到 {ser_port.port} 时发生错误: {e}{COLOR_RESET}")
        return False
    except Exception as e:
        print(f"{COLOR_RED}发送到 {ser_port.port} 时发生未知错误: {e}{COLOR_RESET}")
        return False

def read_packet_robustly(ser_port, expected_func_id=None):
    """
    从串口鲁棒地读取并解析一个协议数据包。
    将无限等待直到收到一个有效数据包。
    """
    while True: # 无限循环，直到成功读取到有效数据包
        try:
            # 1. 寻找协议头 (0xAA)
            header_data = ser_port.read_until(bytes([PROTOCOL_HEADER]))

            if not header_data:
                # 如果 0.5 秒内没有读到数据，read_until 会返回空字节串
                # 短暂等待后继续下一次循环尝试读取
                time.sleep(0.01)
                continue 
            
            if not header_data.endswith(bytes([PROTOCOL_HEADER])):
                # 如果读到的数据不以协议头结束（说明前面有冗余数据）
                print(f"{COLOR_YELLOW}警告: 协议头AA前存在冗余数据，尝试重新同步...{COLOR_RESET}")
                # read_until 已经清除了 AA 之前的数据，直接继续即可
                continue

            # 2. 读取后续3个字节：目标地址、功能ID、数据长度
            remaining_header = ser_port.read(3)
            if len(remaining_header) < 3:
                print(f"{COLOR_YELLOW}警告: 收到不完整帧头后续数据 ({len(remaining_header)}/3)，丢弃此包并尝试重新同步...{COLOR_RESET}")
                ser_port.reset_input_buffer() # 强制清空缓冲区以重新同步
                continue 

            target_address = remaining_header[0]
            func_id = remaining_header[1]
            data_length = remaining_header[2]

            # 3. 验证目标地址
            if target_address != PROTOCOL_TARGET_ADDRESS:
                print(f"{COLOR_RED}警告: 目标地址不匹配: 接收到 {hex(target_address)}, 预期 {hex(PROTOCOL_TARGET_ADDRESS)}. 极大可能是数据不同步，丢弃此包并强制重新同步。{COLOR_RESET}")
                ser_port.reset_input_buffer() # 强制清空缓冲区以重新同步
                continue 
            
            # 4. 检查功能ID (如果指定了预期功能ID)
            # 动物数据包 (FUNC_ID_ANIMAL_DATA) 优先级较高，即使不是预期的功能ID也会处理
            if expected_func_id is not None and func_id != expected_func_id:
                if func_id != FUNC_ID_ANIMAL_DATA:
                    print(f"{COLOR_YELLOW}收到非预期功能ID {hex(func_id)} (预期 {hex(expected_func_id)})。丢弃此包并继续等待...{COLOR_RESET}")
                    # 读取并丢弃整个包的剩余部分，避免影响后续包的解析
                    ser_port.read(data_length + 1)
                    continue
                else: 
                    # 如果是动物数据包，即使与 expected_func_id 不匹配，也允许继续处理
                    pass

            # 5. 读取有效载荷和校验和
            payload_and_checksum_bytes = ser_port.read(data_length + 1)
            if len(payload_and_checksum_bytes) < (data_length + 1):
                print(f"{COLOR_RED}警告: 接收数据不足 ({len(payload_and_checksum_bytes)}/{data_length + 1})，可能发生传输错误。丢弃此包。{COLOR_RESET}")
                ser_port.reset_input_buffer() # 强制清空缓冲区以重新同步
                continue

            payload_bytes = payload_and_checksum_bytes[:-1]
            received_checksum = payload_and_checksum_bytes[-1]

            # 6. 计算并验证校验和
            packet_for_checksum_calc = bytearray([PROTOCOL_HEADER, PROTOCOL_TARGET_ADDRESS, func_id, data_length])
            packet_for_checksum_calc.extend(payload_bytes)
            calculated_checksum = calculate_checksum(packet_for_checksum_calc)

            if calculated_checksum != received_checksum:
                print(f"{COLOR_RED}警告: 校验和不匹配。接收: {received_checksum}, 计算: {calculated_checksum}. 数据: {payload_bytes.hex()}. 丢弃此包。{COLOR_RESET}")
                ser_port.reset_input_buffer() # 强制清空缓冲区以重新同步
                continue
            
            # 7. 所有检查通过，返回解析结果
            print(f"{COLOR_GREEN}收到有效协议包，功能ID: {hex(func_id)}{COLOR_RESET}")
            return func_id, payload_bytes 

        except serial.SerialException as e:
            # 捕获串口通信错误，打印警告并继续尝试
            print(f"{COLOR_RED}串口通信错误: {e}{COLOR_RESET}")
            time.sleep(0.05) # 短暂暂停，避免在错误中高频循环
            ser_port.reset_input_buffer() # 尝试清空缓冲区
        except Exception as e:
            # 捕获其他未知错误，打印警告并继续尝试
            print(f"{COLOR_RED}处理串口数据时发生未知错误: {e}{COLOR_RESET}")
            ser_port.reset_input_buffer() # 尝试清空缓冲区
            time.sleep(0.05) # 短暂暂停

# --- 业务逻辑函数 ---
def receive_forbidden_zones(ser_screen, grid_obj):
    """
    从串口屏接收禁飞区坐标，并更新网格。
    将清空网格并重新设置起点和降落区。
    """
    print("\n等待串口屏发送禁飞区数据 (协议包，收集3个坐标)...")

    ser_screen.reset_input_buffer() # 清空串口屏的接收缓冲区，确保从新数据开始

    grid_obj.reset_grid() # 重置网格，移除之前的障碍物

    # 设置起点
    start_coords = grid_obj.code_to_coords(START_CODE)
    grid_obj.set_cell_state(start_coords[0], start_coords[1], CellState.START)

    # 设置降落区
    current_landing_zones_coords = []
    for code in LANDING_ZONE_CODES:
        try:
            lz_coords = grid_obj.code_to_coords(code)
            current_landing_zones_coords.append(lz_coords)
            # 避免降落区覆盖起点
            if not (lz_coords[0] == start_coords[0] and lz_coords[1] == start_coords[1]):
                grid_obj.set_cell_state(lz_coords[0], lz_coords[1], CellState.LANDING_ZONE)
        except ValueError as e:
            print(f"{COLOR_RED}警告: 降落区代码 '{code}' 无效: {e}{COLOR_RESET}")

    received_coords_list = []
    required_coords_count = 3 # 期望接收的禁飞区坐标数量

    while len(received_coords_list) < required_coords_count:
        # 持续读取禁飞区功能ID的数据包
        func_id, payload_bytes = read_packet_robustly(ser_screen, expected_func_id=FUNC_ID_FORBIDDEN_ZONE)
        
        if func_id is None: 
            continue # 如果读取失败，继续尝试

        # 解析禁飞区数据包
        if len(payload_bytes) == 2: # 禁飞区数据包预期是 2 字节 (col, row)
            col_num_1_idx = payload_bytes[0] # 串口屏的列号 (从1开始)
            row_num_1_idx = payload_bytes[1] # 串口屏的行号 (从1开始，自下而上)

            try:
                col = col_num_1_idx - 1 # 转换为0-based索引
                row = grid_obj.num_rows - row_num_1_idx # 转换为内部网格的行索引

                if not (0 <= row < grid_obj.num_rows and 0 <= col < grid_obj.num_cols):
                    print(f"{COLOR_RED}警告: 接收到的坐标 ({col_num_1_idx}, {row_num_1_idx}) 超出网格边界。{COLOR_RESET}")
                    continue

                current_coords = (row, col)
                if current_coords not in received_coords_list:
                    print(f"已接收坐标: {grid_obj.coords_to_code(*current_coords)}")
                    received_coords_list.append(current_coords)
                else:
                    print(f"{COLOR_YELLOW}警告: 坐标 {grid_obj.coords_to_code(*current_coords)} 已接收，跳过重复。{COLOR_RESET}")

            except Exception as e:
                print(f"{COLOR_RED}解析坐标错误: {payload_bytes.hex()} -> {e}{COLOR_RESET}")
        else:
            print(f"{COLOR_RED}警告: 禁飞区数据负载长度错误: {payload_bytes.hex()}. 期望 2 字节 (col, row)。{COLOR_RESET}")

    print(f"\n{COLOR_GREEN}已接收到 {required_coords_count} 个禁飞区坐标。开始设置障碍物。{COLOR_RESET}")
    forbidden_areas = []

    rows = [c[0] for c in received_coords_list]
    cols = [c[1] for c in received_coords_list]

    # 判断禁飞区是水平、垂直还是不连续的
    is_horizontal = len(set(rows)) == 1 and len(set(cols)) == required_coords_count
    is_vertical = len(set(cols)) == 1 and len(set(rows)) == required_coords_count

    if is_horizontal:
        r_fixed = rows[0]
        c_min, c_max = min(cols), max(cols)
        # 检查是否连续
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
        # 检查是否连续
        if all(r_min + i in rows for i in range(required_coords_count)):
            print(f"{COLOR_GREEN}识别为垂直障碍物。{COLOR_RESET}")
            for i in range(required_coords_count):
                forbidden_areas.append((r_min + i, c_fixed))
        else:
            print(f"{COLOR_YELLOW}警告: 坐标在同一列但不连续，按独立障碍物处理。{COLOR_RESET}")
            forbidden_areas.extend(received_coords_list)
    else:
        print(f"{COLOR_YELLOW}警告: 坐标不构成标准的水平或垂直障碍物，按独立障碍物处理。{COLOR_RESET}")
        forbidden_areas.extend(received_coords_list)

    valid_obs_count = 0
    for r, c in forbidden_areas:
        is_start_cell = (r, c) == start_coords
        if is_start_cell:
            print(f"{COLOR_RED}警告: 坐标 {grid_obj.coords_to_code(r,c)} 是起点，不能设置为障碍物。{COLOR_RESET}")
        elif grid_obj.get_cell_state(r, c) == CellState.OBSTACLE:
            # 已经设置过的障碍物，跳过
            pass
        else:
            grid_obj.set_cell_state(r, c, CellState.OBSTACLE)
            valid_obs_count += 1
            print(f"   设置障碍物: {grid_obj.coords_to_code(r, c)}")

    grid_obj.obstacle_count += valid_obs_count
    print(f"{COLOR_GREEN}已设置 {valid_obs_count} 个障碍物。当前总障碍物数量：{grid_obj.obstacle_count}{COLOR_RESET}")

    # 过滤掉被设置为障碍物的降落区
    final_landing_zones_coords = [
        lz for lz in current_landing_zones_coords
        if grid_obj.is_passable(lz[0], lz[1])
    ]
    print(f"可用的降落区（过滤后）: {[grid_obj.coords_to_code(*lz) for lz in final_landing_zones_coords]}")
    grid_obj.print_grid() # 打印更新后的网格

    return forbidden_areas, final_landing_zones_coords

def send_path_to_flight_controller(ser_2g_module, grid_obj, path_coords, chosen_landing_zone):
    """
    将规划好的完整路径发送给飞控模块。
    """
    if not path_coords:
        print(f"{COLOR_YELLOW}无路径可发送给飞控。{COLOR_RESET}")
        return

    print("准备一次性发送完整航线数据到 2.4G 模块...")

    full_path_payload = bytearray()
    for r, c in path_coords:
        col_num_1_idx = c + 1
        row_num_1_idx = grid_obj.num_rows - r # 转换为飞控模块可能需要的行号格式

        full_path_payload.append(col_num_1_idx)
        full_path_payload.append(row_num_1_idx)
    
    if not _send_protocol_packet(ser_2g_module, FUNC_ID_FULL_PATH, full_path_payload):
        print(f"{COLOR_RED}发送完整航线数据失败。{COLOR_RESET}")
    else:
        print(f"{COLOR_GREEN}完整航线数据发送成功！总航点数量: {len(path_coords)}{COLOR_RESET}")

def a_star_search(grid_obj, start, goal):
    """
    使用 A* 算法查找从起点到目标点的最短路径。
    """
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)] # 上下左右四个方向

    # open_list: (f_cost, -g_cost, current_node, current_path)
    # 使用负 g_cost 是为了在 f_cost 相同的情况下优先选择 g_cost 较小的路径 (BFS行为)
    open_list = [(0, 0, start, [start])] 
    g_costs = {start: 0} # 存储从起点到每个节点的实际成本
    heapq.heapify(open_list) # 将列表转换为堆，确保f_cost最小的节点优先出堆

    while open_list:
        f_cost, neg_g_cost, current_node, current_path = heapq.heappop(open_list)
        current_g_cost = -neg_g_cost

        # 如果已经找到了一条更短的到达当前节点的路径，则跳过
        if current_g_cost > g_costs.get(current_node, float('inf')):
            continue

        # 达到目标点
        if current_node == goal:
            return current_path

        # 探索邻居
        for dr, dc in directions:
            neighbor = (current_node[0] + dr, current_node[1] + dc)

            if grid_obj.is_passable(neighbor[0], neighbor[1]):
                new_g_cost = current_g_cost + 1 # 移动到邻居的成本

                if new_g_cost < g_costs.get(neighbor, float('inf')):
                    g_costs[neighbor] = new_g_cost
                    # 曼哈顿距离作为启发式函数
                    h_cost = abs(neighbor[0] - goal[0]) + abs(neighbor[1] - goal[1])
                    new_f_cost = new_g_cost + h_cost

                    new_path = current_path + [neighbor]
                    heapq.heappush(open_list, (new_f_cost, -new_g_cost, neighbor, new_path))
    return None # 没有找到路径

def plan_full_patrol_mission(grid_obj, start_coords, landing_zones_coords):
    """
    规划从起点开始，覆盖所有可通行单元格，并最终返回最佳降落区的完整巡查路径。
    """
    patrol_path = [start_coords]
    current_pos = start_coords
    
    # 获取所有可通行单元格
    all_passable_cells = set()
    for r in range(grid_obj.num_rows):
        for c in range(grid_obj.num_cols):
            if grid_obj.is_passable(r, c):
                all_passable_cells.add((r, c))

    unvisited_cells = all_passable_cells.copy()
    if start_coords in unvisited_cells:
        unvisited_cells.remove(start_coords) # 起点已访问

    print("\n--- 规划巡查路径 (灵活覆盖禁飞区以外所有可通行方格) ---")

    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)] # 上下左右方向

    while unvisited_cells:
        next_target = None
        path_segment_to_add = None

        # 优先寻找相邻的未访问单元格（贪心策略）
        for dr, dc in directions:
            neighbor = (current_pos[0] + dr, current_pos[1] + dc)
            if neighbor in unvisited_cells and grid_obj.is_passable(neighbor[0], neighbor[1]):
                next_target = neighbor
                path_segment_to_add = [neighbor] # 只包含邻居本身
                break

        # 如果没有相邻的未访问单元格，则使用 A* 寻找最近的未访问单元格
        if next_target is None:
            best_path_len = float('inf')
            temp_best_target = None
            temp_best_path = None

            for target_cell in list(unvisited_cells): # 遍历未访问单元格作为潜在目标
                a_star_segment = a_star_search(grid_obj, current_pos, target_cell)
                if a_star_segment:
                    # 找到最短的 A* 路径
                    if len(a_star_segment) < best_path_len:
                        best_path_len = len(a_star_segment)
                        temp_best_target = target_cell
                        temp_best_path = a_star_segment
            
            if temp_best_target:
                next_target = temp_best_target
                path_segment_to_add = temp_best_path[1:] # 移除起点，只添加从当前位置到目标的路径
            else:
                # 如果无法到达任何剩余的未访问单元格（可能被障碍物孤立）
                print(f"{COLOR_RED}警告: 无法从 {grid_obj.coords_to_code(*current_pos)} 到达任何剩余的未访问方格。这些方格可能被障碍物孤立。{COLOR_RESET}")
                # 将这些不可达的单元格从 unvisited_cells 中移除，避免无限尝试
                unreachable_cells = set()
                for cell in unvisited_cells:
                    if a_star_search(grid_obj, current_pos, cell) is None:
                        unreachable_cells.add(cell)
                for cell in unreachable_cells:
                    unvisited_cells.remove(cell)
                    print(f"   方格 {grid_obj.coords_to_code(*cell)} 被视为不可达并跳过。")
                break # 退出循环，因为无法继续覆盖

        if path_segment_to_add:
            for cell in path_segment_to_add:
                patrol_path.append(cell)
                if cell in unvisited_cells:
                    unvisited_cells.remove(cell) # 标记为已访问
            current_pos = patrol_path[-1]
            print(f"已规划到 {grid_obj.coords_to_code(*current_pos)}。 (当前巡查步数: {len(patrol_path)-1})")

    # 规划返回降落区的路径
    return_path = []
    last_patrol_pos = patrol_path[-1]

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
            return_path.extend(best_landing_zone_path[1:]) # 移除起点，只添加返回路径
            print(f"返回路径已规划至 {grid_obj.coords_to_code(*chosen_landing_zone)}，长度: {len(return_path)} 步。")
        elif landing_zones_coords: # 如果定义了降落区但都不可达
            print(f"{COLOR_RED}错误: 无法找到返回任何降落区的路径。无人机将停留在最后一个巡查点。{COLOR_RESET}")
        
    final_full_path_coords = patrol_path + return_path

    return final_full_path_coords, grid_obj, chosen_landing_zone

def process_animal_data_packet(ser_screen, grid_obj, payload_bytes, reported_animal_locations,
                                 animal_address_idx, animal_type_idx, animal_count_idx):
    """
    处理接收到的动物数据包，并将其显示到串口屏。
    """
    EXPECTED_ANIMAL_DATA_LENGTH = 4 # 动物数据负载的预期长度
    if len(payload_bytes) != EXPECTED_ANIMAL_DATA_LENGTH:
        print(f"{COLOR_RED}警告: 动物数据负载长度错误。期望 {EXPECTED_ANIMAL_DATA_LENGTH} 字节，收到 {len(payload_bytes)} 字节。丢弃此包。{COLOR_RESET}")
        return animal_address_idx, animal_type_idx, animal_count_idx

    col_1_idx = payload_bytes[0]
    row_1_idx = payload_bytes[1]
    animal_type_id = payload_bytes[2]
    animal_count = payload_bytes[3]

    try:
        grid_row = grid_obj.num_rows - row_1_idx
        grid_col = col_1_idx - 1
        location_coords = (grid_row, grid_col)
        location_code = grid_obj.coords_to_code(grid_row, grid_col)
    except ValueError as e:
        print(f"{COLOR_RED}错误: 解析动物数据中的坐标 ({col_1_idx}, {row_1_idx}) 时发生错误: {e}{COLOR_RESET}")
        return animal_address_idx, animal_type_idx, animal_count_idx
    
    # 避免重复报告同一区域的动物数据
    if location_coords in reported_animal_locations:
        print(f"{COLOR_GRAY}区域 {location_code} 已报告过动物数据，跳过重复统计。{COLOR_RESET}")
        return animal_address_idx, animal_type_idx, animal_count_idx

    print(f"在 {location_code} ({grid_row}, {grid_col}) 发现动物:")
    
    animal_name = ANIMAL_MAP.get(animal_type_id, f"未知动物 (ID: {hex(animal_type_id)})")
    
    if animal_count > 0:
        reported_animal_locations[location_coords] = {animal_name: animal_count}
        print(f"   - {animal_name}: {animal_count} 只")
        
        # 将动物数据发送到串口屏的对应控件
        addr_cmd = f't{animal_address_idx}.txt="{location_code}"'
        try:
            ser_screen.write(addr_cmd.encode('ascii') + b'\xff\xff\xff')
            print(f"发送地址命令到串口屏: {addr_cmd}")
            animal_address_idx += 1
        except serial.SerialException as e:
            print(f"{COLOR_RED}发送地址到串口屏失败: {e}{COLOR_RESET}")

        type_cmd = f'n{animal_type_idx}.val={animal_type_id}'
        try:
            ser_screen.write(type_cmd.encode('ascii') + b'\xff\xff\xff')
            print(f"发送物种命令到串口屏: {type_cmd}")
            animal_type_idx += 1
        except serial.SerialException as e:
            print(f"{COLOR_RED}发送物种到串口屏失败: {e}{COLOR_RESET}")

        count_cmd = f'n{animal_count_idx}.val={animal_count}'
        try:
            ser_screen.write(count_cmd.encode('ascii') + b'\xff\xff\xff')
            print(f"发送数量命令到串口屏: {count_cmd}")
            animal_count_idx += 1
        except serial.SerialException as e:
            print(f"{COLOR_RED}发送数量到串口屏失败: {e}{COLOR_RESET}")

    else:
        print("   - 未发现具体动物信息。")
        reported_animal_locations[location_coords] = {} # 仍然标记该区域已检查，但无动物
        
    print(f"{COLOR_GREEN}动物数据处理完毕。{COLOR_RESET}")
    return animal_address_idx, animal_type_idx, animal_count_idx

# --- 主程序逻辑 ---
def main():
    grid_obj = Grid(NUM_ROWS, NUM_COLS)

    SERIAL_PORT_SCREEN = '/dev/TJC'        # 串口屏端口
    SERIAL_PORT_2G_MODULE = '/dev/ttyAMA3' # 2.4G模块端口
    BAUDRATE = 115200

    ser_screen = None
    ser_2g_module = None

    try:
        ser_screen = init_serial_port(SERIAL_PORT_SCREEN, BAUDRATE)
        ser_2g_module = init_serial_port(SERIAL_PORT_2G_MODULE, BAUDRATE)

        if not ser_screen or not ser_2g_module:
            print(f"{COLOR_RED}无法初始化所有串口，程序退出。{COLOR_RESET}")
            return # 如果串口初始化失败，直接退出

        print("无人机规划系统已启动，等待串口屏输入...")

        while True:
            # 第一阶段：接收禁飞区数据
            forbidden_areas_coords, final_landing_zones_coords = receive_forbidden_zones(ser_screen, grid_obj)

            # 检查起点是否被禁飞区覆盖
            start_coords = grid_obj.code_to_coords(START_CODE)
            if not grid_obj.is_passable(start_coords[0], start_coords[1]):
                print(f"{COLOR_RED}错误: 起点 {START_CODE} 被设置为障碍物或无法通行，无法规划。请重新设置禁飞区。{COLOR_RESET}")
                continue # 重新进入循环，等待新的禁区设置

            # 第二阶段：规划巡查路径
            planned_path_coords, final_grid_state_obj, chosen_landing_zone = \
                plan_full_patrol_mission(grid_obj, start_coords, final_landing_zones_coords)
            
            # 串口屏绘制路径映射 (根据实际串口屏分辨率和布局调整)
            url_map = {
                "A1": 110, "A2": 180, "A3": 250, "A4": 320, "A5": 390,
                "A6": 460, "A7": 530, "A8": 600, "A9": 670,
                "B7": 110, "B6": 180, "B5": 250, "B4": 320, "B3": 390,
                "B2": 460, "B1": 530
            }

            GREEN_SERIAL_STR = "1024" # 串口屏绿色常量
            RED_SERIAL_STR = "63488"  # 串口屏红色常量

            def get_screen_coords_from_grid_code(grid_code, mapping):
                """辅助函数：将网格代码转换为串口屏像素坐标"""
                b_index = grid_code.find('B')
                if b_index == -1:
                    raise ValueError(f"串口屏映射的网格代码格式无效: {grid_code}。应为 A#B# 格式。")

                col_part = grid_code[0:b_index] # 例如 "A9"
                row_part = grid_code[b_index:]  # 例如 "B1"

                x = mapping[col_part]
                y = mapping[row_part]
                return x, y

            # 统计路径段的遍历次数，用于在串口屏上区分单次和重复路径
            segment_traversal_counts = collections.defaultdict(int)
            if planned_path_coords:
                for i in range(len(planned_path_coords) - 1):
                    node1 = planned_path_coords[i]
                    node2 = planned_path_coords[i+1]
                    physical_segment = tuple(sorted((node1, node2))) # 确保 (A,B) 和 (B,A) 是同一个段
                    segment_traversal_counts[physical_segment] += 1

            print("\n--- 逐段发送串口屏命令 (用于串口屏显示) ---")

            if planned_path_coords:
                for i in range(len(planned_path_coords) - 1):
                    node1_coords = planned_path_coords[i]
                    node2_coords = planned_path_coords[i+1]

                    code1 = grid_obj.coords_to_code(*node1_coords)
                    code2 = grid_obj.coords_to_code(*node2_coords)

                    try:
                        x1, y1 = get_screen_coords_from_grid_code(code1, url_map)
                        x2, y2 = get_screen_coords_from_grid_code(code2, url_map)
                    except ValueError as e:
                        print(f"{COLOR_RED}串口屏坐标映射错误: {e}. 请检查 url_map 和网格代码。{COLOR_RESET}")
                        break # 跳出循环，避免继续发送错误命令

                    physical_segment = tuple(sorted((node1_coords, node2_coords)))
                    traversal_count = segment_traversal_counts[physical_segment]

                    color_to_use_str = GREEN_SERIAL_STR if traversal_count == 1 else RED_SERIAL_STR # 单次绿色，重复红色

                    command = f"line {x1},{y1},{x2},{y2},{color_to_use_str}" # 绘制线条命令

                    try:
                        ser_screen.write(command.encode('ascii') + b'\xff\xff\xff') # 串口屏命令需要以 0xFF 0xFF 0xFF 结尾
                        # print(f"发送串口屏命令: {command}") # 调试信息，可以取消注释
                    except serial.SerialException as e:
                        print(f"{COLOR_RED}发送串口屏命令 '{command}' 时发生错误: {e}{COLOR_RESET}")
                        break # 发生错误，停止发送
                print(f"{COLOR_GREEN}线条逐段绘制命令发送完成。{COLOR_RESET}")
            else:
                print(f"{COLOR_YELLOW}路径为空，未生成任何串口屏线条绘制命令。{COLOR_RESET}")

            print(f"\n{COLOR_GREEN}--- 任务规划完成 ---{COLOR_RESET}")
            if planned_path_coords:
                total_passable_cells = 0
                for r in range(grid_obj.num_rows):
                    for c in range(grid_obj.num_cols):
                        if grid_obj.get_cell_state(r, c) != CellState.OBSTACLE:
                            total_passable_cells += 1

                covered_cells = set(p for p in planned_path_coords if grid_obj.get_cell_state(p[0],p[1]) != CellState.OBSTACLE)

                print(f"总步数: {len(planned_path_coords) - 1}")
                print(f"覆盖率: {len(covered_cells)} / {total_passable_cells} ({len(covered_cells)/total_passable_cells:.2%}) 个可通行单元格被访问")

                # 统计重复访问的单元格，以衡量路径效率
                path_counts = collections.Counter(planned_path_coords)
                repeat_steps = sum(count - 1 for count in path_counts.values() if count > 1)
                print(f"重复步数 (转移): {repeat_steps}")

                print(f"巡查起点: {grid_obj.coords_to_code(*start_coords)}")
                if chosen_landing_zone:
                    print(f"任务完成! 最终到达降落区: {grid_obj.coords_to_code(*chosen_landing_zone)}")
                else:
                    print(f"任务结束。没有可到达的降落区。无人机停留在 {grid_obj.coords_to_code(*planned_path_coords[-1])}。")

                # 第三阶段：发送路径给飞控
                send_path_to_flight_controller(ser_2g_module, grid_obj, planned_path_coords, chosen_landing_zone)

            else:
                print(f"{COLOR_RED}路径规划失败。请检查起点、障碍物和降落区配置。{COLOR_RESET}")
            
            # 第四阶段：持续接收动物数据
            reported_animal_locations = {} # 存储已报告的动物位置，避免重复显示
            print(f"\n{COLOR_GREEN}--- 开始持续接收动物数据。请等待无人机发送数据... ---{COLOR_RESET}")
            print(f"{COLOR_BLUE}若要停止当前任务并重新设置禁区，请在串口屏发送 'clear' 命令。{COLOR_RESET}")

            # 串口屏显示动物数据的控件索引
            animal_address_idx = 5 # 对应串口屏文本框 t5, t6, t7...
            animal_type_idx = 8    # 对应串口屏数字控件 n8, n9, n10... (用于动物类型ID)
            animal_count_idx = 17  # 对应串口屏数字控件 n17, n18, n19... (用于动物数量)

            while True: # 持续接收动物数据或串口屏指令
                try:
                    # 读取串口屏的明文输入 (如用户发送 'clear' 命令)
                    screen_data = ser_screen.read_all().decode('ascii', errors='ignore').strip()
                    if screen_data:
                        print(f"{COLOR_BLUE}收到串口屏数据: '{screen_data}'{COLOR_RESET}")
                        if "clear" in screen_data.lower():
                            print(f"{COLOR_GREEN}收到 'clear' 命令，停止当前任务并重新开始设置禁区。{COLOR_RESET}")
                            ser_screen.reset_input_buffer() # 清空串口屏缓冲区
                            break # 跳出当前循环，回到主循环，重新接收禁飞区

                except serial.SerialException as e:
                    print(f"{COLOR_RED}读取串口屏错误: {e}{COLOR_RESET}")
                    time.sleep(0.1)
                except Exception as e:
                    print(f"{COLOR_RED}处理串口屏输入时发生未知错误: {e}{COLOR_RESET}")
                    time.sleep(0.1)

                # 尝试从 2.4G 模块读取数据包 (这里不需要 expected_func_id，因为动物数据随时可能到来)
                func_id, payload_bytes = read_packet_robustly(ser_2g_module) 
                
                if func_id == FUNC_ID_ANIMAL_DATA and payload_bytes is not None:
                    # 如果是动物数据包，则进行处理
                    animal_address_idx, animal_type_idx, animal_count_idx = process_animal_data_packet(
                        ser_screen, grid_obj, payload_bytes, reported_animal_locations,
                        animal_address_idx, animal_type_idx, animal_count_idx
                    )
                elif func_id is None and payload_bytes is None:
                    # 如果没有收到有效包 (比如超时)，短暂等待后继续
                    time.sleep(0.05)

            print(f"\n{COLOR_GREEN}--- 重新开始禁区设置。---{COLOR_RESET}")

    except KeyboardInterrupt:
        print(f"\n{COLOR_YELLOW}程序被用户中断。{COLOR_RESET}")
    except Exception as e:
        print(f"{COLOR_RED}主循环中发生未知错误: {e}{COLOR_RESET}")
        time.sleep(1) # 发生未知错误时暂停一下

    finally: # 确保在程序退出前关闭所有打开的串口
        if ser_screen and ser_screen.is_open:
            ser_screen.close()
            print(f"串口 {SERIAL_PORT_SCREEN} 已关闭。")
        if ser_2g_module and ser_2g_module.is_open:
            ser_2g_module.close()
            print(f"串口 {SERIAL_PORT_2G_MODULE} 已关闭。")
        print("程序已退出。")

if __name__ == "__main__":
    main()