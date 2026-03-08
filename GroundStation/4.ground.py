import collections
import heapq
import time
import os
import serial

COLOR_RED = "\033[1;31m"
COLOR_GRAY = "\033[1;90m"
COLOR_GREEN = "\033[1;32m"
COLOR_BLUE = "\033[1;34m"
COLOR_YELLOW = "\033[1;33m"
COLOR_RESET = "\033[0m"

GRID_WIDTH_CM = 450
GRID_HEIGHT_CM = 350
CELL_SIZE_CM = 50

NUM_COLS = GRID_WIDTH_CM // CELL_SIZE_CM
NUM_ROWS = GRID_HEIGHT_CM // CELL_SIZE_CM

START_CODE = 'A9B1'

LANDING_ZONE_CODES = ["A7B1", "A9B3"]

class CellState:
    EMPTY = '.'
    OBSTACLE = '#'
    PATH = 'P'
    START = 'S'
    LANDING_ZONE = 'L'
    DRONE = 'D'

class Grid:
    def __init__(self, num_rows, num_cols):
        self.num_rows = num_rows
        self.num_cols = num_cols
        self.grid = [[CellState.EMPTY for _ in range(num_cols)] for _ in range(num_rows)]
        self.obstacle_count = 0

    def set_cell_state(self, row, col, state):
        if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
            self.grid[row][col] = state
            return True
        return False

    def get_cell_state(self, row, col):
        if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
            return self.grid[row][col]
        return None

    def is_passable(self, row, col):
        state = self.get_cell_state(row, col)
        return state is not None and state != CellState.OBSTACLE

    def reset_grid(self):
        self.grid = [[CellState.EMPTY for _ in range(self.num_cols)] for _ in range(self.num_rows)]
        self.obstacle_count = 0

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

        row = self.num_rows - row_original_num
        
        if not (0 <= row < self.num_rows and 0 <= col_index < self.num_cols):
            raise ValueError(f"Coordinates ({row}, {col_index}) derived from code {code} are out of grid bounds ({self.num_rows}x{self.num_cols}).")

        return (row, col_index)

    def coords_to_code(self, row, col):
        if not (0 <= row < self.num_rows and 0 <= col < self.num_cols):
            return "INVALID"

        col_num_for_display = col + 1
        row_num_for_display = self.num_rows - row
        
        return f"A{col_num_for_display}B{row_num_for_display}"

    def print_grid(self, drone_pos=None, path_history=None, visit_counts=None):
        pass

PROTOCOL_HEADER = 0xAA
PROTOCOL_TARGET_ADDRESS = 0xFF

FUNC_ID_FORBIDDEN_ZONE = 0x01
FUNC_ID_FULL_PATH = 0x02
FUNC_ID_ANIMAL_DATA = 0x03 # Animal data function ID

ANIMAL_MAP = {
    0x01: "老虎",
    0x02: "大象",
    0x03: "狼",
    0x04: "猴",
    0x05: "孔雀"
}

def calculate_checksum(data_bytes):
    checksum = sum(data_bytes) & 0xFF
    return checksum

def init_serial_port(port, baudrate):
    try:
        ser = serial.Serial(port, baudrate, timeout=0.5)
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

    temp_packet_for_checksum = bytearray([
        PROTOCOL_HEADER,
        PROTOCOL_TARGET_ADDRESS,
        func_id,
        data_length
    ])
    temp_packet_for_checksum.extend(payload_bytes)

    checksum = calculate_checksum(temp_packet_for_checksum)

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
        time.sleep(0.05)
        return True
    except serial.SerialException as e:
        print(f"{COLOR_RED}发送到 {ser_port.port} 时发生错误: {e}{COLOR_RESET}")
        return False

def read_packet_robustly(ser_port, expected_func_id=None):
    while True:
        try:
            first_byte = ser_port.read(1)
            if not first_byte:
                time.sleep(0.01) 
                return None, None
            
            if first_byte[0] != PROTOCOL_HEADER:
                remaining_bytes_to_header = ser_port.read_until(bytes([PROTOCOL_HEADER]))
                if not remaining_bytes_to_header: 
                    return None, None
                continue 

            remaining_header = ser_port.read(3)
            if len(remaining_header) < 3:
                print(f"{COLOR_YELLOW}警告: 收到不完整帧头后续数据，尝试重新同步...{COLOR_RESET}")
                ser_port.reset_input_buffer()
                continue 

            target_address = remaining_header[0]
            func_id = remaining_header[1]
            data_length = remaining_header[2]

            if target_address != PROTOCOL_TARGET_ADDRESS:
                print(f"{COLOR_RED}警告: 目标地址不匹配: {hex(target_address)}. 尝试重新同步...{COLOR_RESET}")
                ser_port.reset_input_buffer()
                continue 
            
            if expected_func_id is not None and func_id != expected_func_id:
                print(f"{COLOR_YELLOW}收到非预期功能ID {hex(func_id)} (预期 {hex(expected_func_id)})。丢弃此包并继续等待...{COLOR_RESET}")
                ser_port.read(data_length + 1)
                continue

            payload_and_checksum_bytes = ser_port.read(data_length + 1)
            if len(payload_and_checksum_bytes) < (data_length + 1):
                print(f"{COLOR_RED}警告: 接收数据不足 ({len(payload_and_checksum_bytes)}/{data_length + 1})，可能发生传输错误。丢弃此包。{COLOR_RESET}")
                ser_port.reset_input_buffer()
                continue

            payload_bytes = payload_and_checksum_bytes[:-1]
            received_checksum = payload_and_checksum_bytes[-1]

            packet_for_checksum_calc = bytearray([PROTOCOL_HEADER, PROTOCOL_TARGET_ADDRESS, func_id, data_length])
            packet_for_checksum_calc.extend(payload_bytes)
            calculated_checksum = calculate_checksum(packet_for_checksum_calc)

            if calculated_checksum != received_checksum:
                print(f"{COLOR_RED}警告: 校验和不匹配。接收: {received_checksum}, 计算: {calculated_checksum}. 数据: {payload_bytes.hex()}. 丢弃此包。{COLOR_RESET}")
                ser_port.reset_input_buffer()
                continue
            
            print(f"{COLOR_GREEN}收到有效协议包，功能ID: {hex(func_id)}{COLOR_RESET}")
            return func_id, payload_bytes 

        except serial.SerialException as e:
            print(f"{COLOR_RED}串口通信错误: {e}{COLOR_RESET}")
            return None, None
        except Exception as e:
            print(f"{COLOR_RED}处理串口数据时发生未知错误: {e}{COLOR_RESET}")
            ser_port.reset_input_buffer()
            time.sleep(0.1)

def receive_forbidden_zones(ser_screen, grid_obj):
    print("\n等待串口屏发送禁飞区数据 (协议包，收集3个坐标)...")

    ser_screen.reset_input_buffer()

    grid_obj.reset_grid()

    start_coords = grid_obj.code_to_coords(START_CODE)
    grid_obj.set_cell_state(start_coords[0], start_coords[1], CellState.START)

    current_landing_zones_coords = []
    for code in LANDING_ZONE_CODES:
        try:
            lz_coords = grid_obj.code_to_coords(code)
            current_landing_zones_coords.append(lz_coords)
            if not (lz_coords[0] == start_coords[0] and lz_coords[1] == start_coords[1]):
                grid_obj.set_cell_state(lz_coords[0], lz_coords[1], CellState.LANDING_ZONE)
        except ValueError as e:
            print(f"{COLOR_RED}警告: 降落区代码 '{code}' 无效: {e}{COLOR_RESET}")

    received_coords_list = []
    required_coords_count = 3

    while len(received_coords_list) < required_coords_count:
        func_id, payload_bytes = read_packet_robustly(ser_screen, expected_func_id=FUNC_ID_FORBIDDEN_ZONE)
        
        if func_id is None: 
            continue 

        if len(payload_bytes) == 2:
            # 根据您上次描述的 -2, 0 错误，推断发送设备可能是先行后列
            # 假设 payload_bytes[0] 是行号，payload_bytes[1] 是列号
            row_num_1_idx = payload_bytes[0] # 第一个字节解析为行
            col_num_1_idx = payload_bytes[1] # 第二个字节解析为列

            try:
                # 转换到网格索引
                row = grid_obj.num_rows - row_num_1_idx
                col = col_num_1_idx - 1

                if not (0 <= row < grid_obj.num_rows and 0 <= col < grid_obj.num_cols):
                    print(f"{COLOR_RED}警告: 接收到的坐标 ({col_num_1_idx}, {row_num_1_idx}) -> 内部 ({row}, {col}) 超出网格边界。{COLOR_RESET}")
                    continue

                current_coords = (row, col)
                if current_coords not in received_coords_list: # 防止重复添加
                    print(f"已接收坐标: {grid_obj.coords_to_code(*current_coords)}")
                    received_coords_list.append(current_coords)
                else:
                    print(f"{COLOR_YELLOW}警告: 坐标 {grid_obj.coords_to_code(*current_coords)} 已接收，跳过重复。{COLOR_RESET}")

            except Exception as e:
                print(f"{COLOR_RED}解析坐标错误: {payload_bytes.hex()} -> {e}{COLOR_RESET}")
        else:
            print(f"{COLOR_RED}警告: 禁飞区数据负载长度错误: {payload_bytes.hex()}. 期望 2 字节 (row, col)。{COLOR_RESET}")


    print(f"\n{COLOR_GREEN}已接收到 {required_coords_count} 个禁飞区坐标。开始设置障碍物。{COLOR_RESET}")
    forbidden_areas = []

    rows = [c[0] for c in received_coords_list]
    cols = [c[1] for c in received_coords_list]

    is_horizontal = len(set(rows)) == 1 and len(set(cols)) == required_coords_count
    is_vertical = len(set(cols)) == 1 and len(set(rows)) == required_coords_count

    if is_horizontal:
        r_fixed = rows[0]
        c_min, c_max = min(cols), max(cols)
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
            pass
        else:
            grid_obj.set_cell_state(r, c, CellState.OBSTACLE)
            valid_obs_count += 1
            print(f"   设置障碍物: {grid_obj.coords_to_code(r, c)}")

    grid_obj.obstacle_count += valid_obs_count
    print(f"{COLOR_GREEN}已设置 {valid_obs_count} 个障碍物。当前总障碍物数量：{grid_obj.obstacle_count}{COLOR_RESET}")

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
        col_num_1_idx = c + 1
        row_num_1_idx = grid_obj.num_rows - r

        full_path_payload.append(col_num_1_idx)
        full_path_payload.append(row_num_1_idx)
    
    if not _send_protocol_packet(ser_2g_module, FUNC_ID_FULL_PATH, full_path_payload):
        print(f"{COLOR_RED}发送完整航线数据失败。{COLOR_RESET}")
    else:
        print(f"{COLOR_GREEN}完整航线数据发送成功！总航点数量: {len(path_coords)}{COLOR_RESET}")

def a_star_search(grid_obj, start, goal):
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    open_list = [(0, 0, start, [start])]
    g_costs = {start: 0}
    heapq.heapq.heapify(open_list)

    while open_list:
        f_cost, neg_g_cost, current_node, current_path = heapq.heapq.heappop(open_list)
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
                    h_cost = abs(neighbor[0] - goal[0]) + abs(neighbor[1] - goal[1])
                    new_f_cost = new_g_cost + h_cost

                    new_path = current_path + [neighbor]
                    heapq.heapq.heappush(open_list, (new_f_cost, -new_g_cost, neighbor, new_path))
    return None

def plan_full_patrol_mission(grid_obj, start_coords, landing_zones_coords):
    patrol_path = [start_coords]
    current_pos = start_coords
    
    all_passable_cells = set()
    for r in range(grid_obj.num_rows):
        for c in range(grid_obj.num_cols):
            if grid_obj.is_passable(r, c):
                all_passable_cells.add((r, c))

    unvisited_cells = all_passable_cells.copy()
    if start_coords in unvisited_cells:
        unvisited_cells.remove(start_coords)

    print("\n--- 规划巡查路径 (灵活覆盖禁飞区以外所有可通行方格) ---")

    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    while unvisited_cells:
        next_target = None
        path_segment_to_add = None

        for dr, dc in directions:
            neighbor = (current_pos[0] + dr, current_pos[1] + dc)
            if neighbor in unvisited_cells and grid_obj.is_passable(neighbor[0], neighbor[1]):
                next_target = neighbor
                path_segment_to_add = [neighbor]
                break

        if next_target is None:
            best_path_len = float('inf')
            temp_best_target = None
            temp_best_path = None

            for target_cell in list(unvisited_cells):
                a_star_segment = a_star_search(grid_obj, current_pos, target_cell)
                if a_star_segment:
                    if len(a_star_segment) < best_path_len:
                        best_path_len = len(a_star_segment)
                        temp_best_target = target_cell
                        temp_best_path = a_star_segment
            
            if temp_best_target:
                next_target = temp_best_target
                path_segment_to_add = temp_best_path[1:]
            else:
                print(f"{COLOR_RED}警告: 无法从 {grid_obj.coords_to_code(*current_pos)} 到达任何剩余的未访问方格。这些方格可能被障碍物孤立。{COLOR_RESET}")
                unreachable_cells = set()
                for cell in unvisited_cells:
                    if a_star_search(grid_obj, current_pos, cell) is None:
                        unreachable_cells.add(cell)
                for cell in unreachable_cells:
                    unvisited_cells.remove(cell)
                    print(f"   方格 {grid_obj.coords_to_code(*cell)} 被视为不可达并跳过。")
                break

        if path_segment_to_add:
            for cell in path_segment_to_add:
                patrol_path.append(cell)
                if cell in unvisited_cells:
                    unvisited_cells.remove(cell) 
            current_pos = patrol_path[-1]
            print(f"已规划到 {grid_obj.coords_to_code(*current_pos)}。 (当前巡查步数: {len(patrol_path)-1})")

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
            if grid_obj.is_passable(lz[0], lz[1]):
                temp_path = a_star_search(grid_obj, last_patrol_pos, lz)
                if temp_path and len(temp_path) < min_landing_path_len:
                    min_landing_path_len = len(temp_path)
                    best_landing_zone_path = temp_path
                    chosen_landing_zone = lz
            else:
                print(f"降落区 {grid_obj.coords_to_code(*lz)} 被障碍物阻挡，无法作为降落点。")

        if best_landing_zone_path:
            return_path.extend(best_landing_zone_path[1:])
            print(f"返回路径已规划至 {grid_obj.coords_to_code(*chosen_landing_zone)}，长度: {len(return_path)} 步。")
        elif landing_zones_coords:
            print(f"{COLOR_RED}错误: 无法找到返回任何降落区的路径。无人机将停留在最后一个巡查点。{COLOR_RESET}")
    
    final_full_path_coords = patrol_path + return_path

    return final_full_path_coords, grid_obj, chosen_landing_zone

def process_animal_data_packet(grid_obj, payload_bytes, reported_animal_locations):
    # 根据新协议，动物数据负载长度固定为 4 字节
    EXPECTED_ANIMAL_DATA_LENGTH = 4
    if len(payload_bytes) != EXPECTED_ANIMAL_DATA_LENGTH:
        print(f"{COLOR_RED}警告: 动物数据负载长度错误。期望 {EXPECTED_ANIMAL_DATA_LENGTH} 字节，收到 {len(payload_bytes)} 字节。丢弃此包。{COLOR_RESET}")
        return

    # 协议顺序：列坐标 (payload_bytes[0]), 行坐标 (payload_bytes[1]), 动物代号 (payload_bytes[2]), 动物数量 (payload_bytes[3])
    col_1_idx = payload_bytes[0] # 第一个字节解析为列
    row_1_idx = payload_bytes[1] # 第二个字节解析为行
    animal_type_id = payload_bytes[2] # 第三个字节解析为动物代号
    animal_count = payload_bytes[3] # 第四个字节解析为动物数量

    try:
        # 转换到网格索引，注意这里根据您之前的反馈，行是 (NUM_ROWS - row_original_num)，列是 (col_original_num - 1)
        grid_row = grid_obj.num_rows - row_1_idx
        grid_col = col_1_idx - 1
        location_coords = (grid_row, grid_col)
        location_code = grid_obj.coords_to_code(grid_row, grid_col)
    except ValueError as e:
        print(f"{COLOR_RED}错误: 解析动物数据中的坐标 ({col_1_idx}, {row_1_idx}) 时发生错误: {e}{COLOR_RESET}")
        return
    
    # 相同区域只统计一次含有的动物数量
    if location_coords in reported_animal_locations:
        print(f"{COLOR_GRAY}区域 {location_code} 已报告过动物数据，跳过重复统计。{COLOR_RESET}")
        return

    print(f"在 {location_code} ({grid_row}, {grid_col}) 发现动物:")
    
    animals_found_in_packet = {}
    if animal_type_id != 0x00 or animal_count != 0x00: # 只有当动物代号或数量不为0时才记录
        animal_name = ANIMAL_MAP.get(animal_type_id, f"未知动物 (ID: {hex(animal_type_id)})")
        if animal_count > 0:
            animals_found_in_packet[animal_name] = animal_count # 一个区域只有一种动物，直接赋值
            print(f"  - {animal_name}: {animal_count} 只")
    
    if not animals_found_in_packet:
        print("  - 未发现具体动物信息。")
    
    # 记录该区域已被报告，并存储其动物数据
    reported_animal_locations[location_coords] = animals_found_in_packet
    print(f"{COLOR_GREEN}动物数据处理完毕。{COLOR_RESET}")


def main():
    grid_obj = Grid(NUM_ROWS, NUM_COLS)

    SERIAL_PORT_SCREEN = '/dev/TJC'
    SERIAL_PORT_2G_MODULE = '/dev/ttyAMA3'
    BAUDRATE = 115200

    ser_screen = init_serial_port(SERIAL_PORT_SCREEN, BAUDRATE)
    ser_2g_module = init_serial_port(SERIAL_PORT_2G_MODULE, BAUDRATE)

    if not ser_screen or not ser_2g_module:
        print(f"{COLOR_RED}无法初始化所有串口，程序退出。{COLOR_RESET}")
        return
    print("无人机规划系统已启动，等待串口屏输入...")

    while True: # 主循环：每次清空并重新设置禁区
        try:
            # 第一阶段：接收禁飞区数据
            forbidden_areas_coords, final_landing_zones_coords = receive_forbidden_zones(ser_screen, grid_obj)

            if forbidden_areas_coords is None:
                print(f"{COLOR_RED}禁飞区数据接收失败或串口错误，重试...{COLOR_RESET}")
                time.sleep(1)
                continue

            start_coords = grid_obj.code_to_coords(START_CODE)
            if not grid_obj.is_passable(start_coords[0], start_coords[1]):
                print(f"{COLOR_RED}错误: 起点 {START_CODE} 被设置为障碍物或无法通行，无法规划。请重新设置禁飞区。{COLOR_RESET}")
                continue # 返回主循环，等待新的禁区设置

            # 第二阶段：路径规划与发送
            planned_path_coords, final_grid_state_obj, chosen_landing_zone = plan_full_patrol_mission(grid_obj, start_coords, final_landing_zones_coords)

            url_map = {
                "A1": 110, "A2": 180, "A3": 250, "A4": 320, "A5": 390,
                "A6": 460, "A7": 530, "A8": 600, "A9": 670,
                "B7": 110, "B6": 180, "B5": 250, "B4": 320, "B3": 390,
                "B2": 460, "B1": 530
            }

            GREEN_SERIAL_STR = "1024"
            RED_SERIAL_STR = "63488"

            def get_screen_coords_from_grid_code(grid_code, mapping):
                b_index = grid_code.find('B')
                if b_index == -1:
                    raise ValueError(f"串口屏映射的网格代码格式无效: {grid_code}。应为 A#B# 格式。")

                col_part = grid_code[0:b_index]
                row_part = grid_code[b_index:]

                x = mapping[col_part]
                y = mapping[row_part]
                return x, y

            segment_traversal_counts = collections.defaultdict(int)
            if planned_path_coords:
                for i in range(len(planned_path_coords) - 1):
                    node1 = planned_path_coords[i]
                    node2 = planned_path_coords[i+1]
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

                    color_to_use_str = GREEN_SERIAL_STR if traversal_count == 1 else RED_SERIAL_STR

                    command = f"line {x1},{y1},{x2},{y2},{color_to_use_str}"

                    try:
                        ser_screen.write(command.encode('ascii') + b'\xff\xff\xff')
                    except serial.SerialException as e:
                        print(f"{COLOR_RED}发送串口屏命令 '{command}' 时发生错误: {e}{COLOR_RESET}")
                        break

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

                path_counts = collections.Counter(planned_path_coords)
                repeat_steps = sum(count - 1 for count in path_counts.values() if count > 1)
                print(f"重复步数 (转移): {repeat_steps}")

                print(f"巡查起点: {grid_obj.coords_to_code(*start_coords)}")
                if chosen_landing_zone:
                    print(f"任务完成! 最终到达降落区: {grid_obj.coords_to_code(*chosen_landing_zone)}")
                else:
                    print(f"任务结束。没有可到达的降落区。无人机停留在 {grid_obj.coords_to_code(*planned_path_coords[-1])}。")

                send_path_to_flight_controller(ser_2g_module, grid_obj, planned_path_coords, chosen_landing_zone)

            else:
                print(f"{COLOR_RED}路径规划失败。请检查起点、障碍物和降落区配置。{COLOR_RESET}")
            
            # 第三阶段：持续接收动物数据直到收到 'clear'
            reported_animal_locations = {} # 存储已报告的动物位置及其发现的动物
            print(f"\n{COLOR_GREEN}--- 开始持续接收动物数据。请等待无人机发送数据... ---{COLOR_RESET}")
            print(f"{COLOR_BLUE}若要停止当前任务并重新设置禁区，请在串口屏发送 'clear' 命令。{COLOR_RESET}")

            while True:
                # 检查串口屏是否有 'clear' 命令
                try:
                    if ser_screen.in_waiting > 0:
                        screen_data = ser_screen.read_all().decode('ascii', errors='ignore').strip()
                        if screen_data:
                            print(f"{COLOR_BLUE}收到串口屏数据: '{screen_data}'{COLOR_RESET}")
                            if "clear" in screen_data.lower():
                                print(f"{COLOR_GREEN}收到 'clear' 命令，停止当前任务并重新开始设置禁区。{COLOR_RESET}")
                                ser_screen.reset_input_buffer()
                                break # 跳出动物数据接收循环，回到主循环重新设置禁区

                except serial.SerialException as e:
                    print(f"{COLOR_RED}读取串口屏错误: {e}{COLOR_RESET}")
                    time.sleep(0.1)
                except Exception as e:
                    print(f"{COLOR_RED}处理串口屏输入时发生未知错误: {e}{COLOR_RESET}")
                    time.sleep(0.1)


                # 尝试读取并处理动物数据包
                # 注意：read_packet_robustly 会根据接收到的data_length读取相应字节数
                # 所以只要发送方发送的data_length是4，且内容是4字节，这里就能正确接收
                func_id, payload_bytes = read_packet_robustly(ser_2g_module, expected_func_id=FUNC_ID_ANIMAL_DATA)
                
                if func_id == FUNC_ID_ANIMAL_DATA and payload_bytes is not None:
                    process_animal_data_packet(grid_obj, payload_bytes, reported_animal_locations)
                elif func_id is None and payload_bytes is None:
                    time.sleep(0.05)

            print(f"\n{COLOR_GREEN}--- 重新开始禁区设置。---{COLOR_RESET}")

        except KeyboardInterrupt:
            print(f"\n{COLOR_YELLOW}程序被用户中断。{COLOR_RESET}")
            break
        except Exception as e:
            print(f"{COLOR_RED}主循环中发生未知错误: {e}{COLOR_RESET}")
            time.sleep(1)

    if ser_screen and ser_screen.is_open:
        ser_screen.close()
        print(f"串口 {SERIAL_PORT_SCREEN} 已关闭。")
    if ser_2g_module and ser_2g_module.is_open:
        ser_2g_module.close()
        print(f"串口 {SERIAL_PORT_2G_MODULE} 已关闭。")
    print("程序已退出。")

if __name__ == "__main__":
    main()