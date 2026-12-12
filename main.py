
import pygame
import math
import heapq
import time
import csv
from datetime import datetime
import tkinter as tk
from tkinter import filedialog, messagebox

pygame.init()

# =====================================================
# LUNABOT - AUTONOMOUS EXPLORATION AND MAPPING
# =====================================================

WIDTH, HEIGHT = 1100, 750
CELL = 40
ROWS, COLS = 12, 25

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("LUNABOT | Autonomous Lunar Exploration")

clock = pygame.time.Clock()

font = pygame.font.SysFont("consolas", 18)
small_font = pygame.font.SysFont("consolas", 14)
large_font = pygame.font.SysFont("consolas", 25, bold=True)

# =====================================================
# 1. LUNAR HABITAT
# =====================================================

# 0 = Free
# 1 = Wall

habitat = [[1 for _ in range(COLS)] for _ in range(ROWS)]


def make_room(x1, y1, x2, y2):
    for y in range(y1, y2 + 1):
        for x in range(x1, x2 + 1):
            habitat[y][x] = 0


make_room(1, 5, 23, 6)
make_room(6, 1, 6, 10)

make_room(1, 1, 5, 4)
make_room(8, 1, 12, 4)
make_room(14, 1, 18, 4)
make_room(20, 1, 23, 4)

make_room(1, 7, 5, 10)
make_room(8, 7, 12, 10)
make_room(14, 7, 18, 10)
make_room(20, 7, 23, 10)

for x in [7, 13, 19]:
    habitat[3][x] = 0
    habitat[8][x] = 0


# =====================================================
# 2. ROBOT AND SIMULATION VARIABLES
# =====================================================

robot = (6, 5)
destination = (21, 5)

# -1 = Unknown
#  0 = Free
#  1 = Occupied

occupancy_map = [
    [-1 for _ in range(COLS)]
    for _ in range(ROWS)
]

obstacle = [14, 6]
obstacle_direction = 1

path = []

autopilot = False
mission_mode = False
mission_complete = False

distance_travelled = 0
exploration_status = "READY"

selected_frontier = None
scan_rays = []

MOVE_DELAY = 0.30
SCAN_DELAY = 0.15
OBSTACLE_DELAY = 1.2

LIDAR_RANGE = 180

# =====================================================
# LUNAR SOIL MODEL (SIMULATED TERRAIN LABELS)
# These are illustrative classes, not real soil measurements.
# =====================================================

SOIL_TYPES = {
    "COMPACT REGOLITH": {"color": (190, 185, 165), "cost": 1.0},
    "FINE DUST": {"color": (215, 205, 175), "cost": 1.5},
    "ROCKY SOIL": {"color": (125, 130, 140), "cost": 1.8},
    "LOOSE REGOLITH": {"color": (180, 145, 105), "cost": 2.8},
}

soil_map = [[None for _ in range(COLS)] for _ in range(ROWS)]
for sy in range(ROWS):
    for sx in range(COLS):
        if habitat[sy][sx] == 0:
            # Deterministic synthetic distribution for repeatable demonstrations.
            soil_index = (sx * 7 + sy * 11 + (sx // 3)) % len(SOIL_TYPES)
            soil_map[sy][sx] = list(SOIL_TYPES.keys())[soil_index]

# One user-selected waypoint. The rover explores from there, then returns home.
selected_target = None
coordinate_input = False
coordinate_text = ""
target_history = []
start_position = robot
mission_phase = "READY"
mission_start_time = None
exploration_end_time = None
mission_end_time = None
exploration_distance = 0
return_distance = 0
detected_features = set()

# Illustrative terrain landmarks on traversable cells (not real lunar observations).
# These are only counted after the simulated LiDAR observes their cells.
TERRAIN_FEATURES = {
    (3, 3): "CRATER",
    (10, 2): "CRATER",
    (16, 3): "CRATER",
    (22, 3): "CRATER",
    (3, 8): "DEPRESSION",
    (10, 8): "DEPRESSION",
    (16, 8): "DEPRESSION",
    (22, 8): "DEPRESSION",
}

last_move_time = 0
last_scan_time = 0
last_obstacle_time = 0


# =====================================================
# 3. MAP UTILITIES
# =====================================================

def inside(x, y):
    return 0 <= x < COLS and 0 <= y < ROWS


def actual_blocked(x, y):

    if not inside(x, y):
        return True

    if habitat[y][x] == 1:
        return True

    if (x, y) == tuple(obstacle):
        return True

    return False


def neighbors(x, y):

    return [
        (x + 1, y),
        (x - 1, y),
        (x, y + 1),
        (x, y - 1)
    ]


def heuristic(a, b):

    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# =====================================================
# 4. A* PATH PLANNING
# =====================================================

def astar(start, goal):

    frontier = []
    heapq.heappush(frontier, (0, start))

    came_from = {}
    cost_so_far = {start: 0}

    while frontier:

        _, current = heapq.heappop(frontier)

        if current == goal:
            break

        for nxt in neighbors(*current):

            x, y = nxt

            if not inside(x, y):
                continue

            if occupancy_map[y][x] == 1:
                continue
            if occupancy_map[y][x] == -1:
                terrain_cost = 2.5
            else:
                soil_type = soil_map[y][x]
                terrain_cost = SOIL_TYPES[soil_type]["cost"] if soil_type else 1.0
            new_cost = cost_so_far[current] + terrain_cost

            if (
                nxt not in cost_so_far
                or new_cost < cost_so_far[nxt]
            ):

                cost_so_far[nxt] = new_cost

                priority = (
                    new_cost + heuristic(nxt, goal)
                )

                heapq.heappush(
                    frontier,
                    (priority, nxt)
                )

                came_from[nxt] = current

    if goal != start and goal not in came_from:
        return []

    result = [goal]
    current = goal

    while current != start:

        current = came_from[current]
        result.append(current)

    result.reverse()

    return result


# =====================================================
# 5. LIDAR SCANNING
# =====================================================

def lidar_scan():

    global scan_rays

    rx, ry = robot

    scan_rays = []

    for angle in range(0, 360, 5):

        radians = math.radians(angle)

        dx = math.cos(radians)
        dy = math.sin(radians)

        start_x = rx * CELL + CELL // 2
        start_y = ry * CELL + CELL // 2

        end_x = start_x
        end_y = start_y

        hit = False

        for distance in range(0, LIDAR_RANGE, 4):

            px = start_x + dx * distance
            py = start_y + dy * distance

            gx = int(px // CELL)
            gy = int(py // CELL)

            end_x = px
            end_y = py

            if not inside(gx, gy):
                break

            if actual_blocked(gx, gy):

                occupancy_map[gy][gx] = 1
                hit = True
                break

            else:

                occupancy_map[gy][gx] = 0
                if (gx, gy) in TERRAIN_FEATURES:
                    detected_features.add((gx, gy))

        if angle % 10 == 0:

            scan_rays.append(
                (
                    (start_x, start_y),
                    (end_x, end_y),
                    hit
                )
            )


# =====================================================
# 6. OCCLUDED CELL DETECTION
# =====================================================

def is_occluded_from_robot(gx, gy):

    start_x = robot[0] * CELL + CELL // 2
    start_y = robot[1] * CELL + CELL // 2

    target_x = gx * CELL + CELL // 2
    target_y = gy * CELL + CELL // 2

    distance = math.hypot(
        target_x - start_x,
        target_y - start_y
    )

    if distance > LIDAR_RANGE:
        return False

    steps = max(1, int(distance / 4))

    for i in range(1, steps):

        fraction = i / steps

        px = start_x + (target_x - start_x) * fraction
        py = start_y + (target_y - start_y) * fraction

        x = int(px // CELL)
        y = int(py // CELL)

        if not inside(x, y):
            continue

        if (x, y) == robot:
            continue

        if occupancy_map[y][x] == 1:
            return True

    return False


# =====================================================
# 7. SOIL REPORT
# =====================================================

def get_soil_percentages():
    counts = {name: 0 for name in SOIL_TYPES}
    observed = 0

    for y in range(ROWS):
        for x in range(COLS):
            if occupancy_map[y][x] == 0 and soil_map[y][x] is not None:
                counts[soil_map[y][x]] += 1
                observed += 1

    if observed == 0:
        return {}, 0

    percentages = {
        name: (count / observed) * 100
        for name, count in counts.items()
    }
    return percentages, observed


def get_path_cost(candidate_path):
    total = 0.0
    for x, y in candidate_path[1:]:
        soil_type = soil_map[y][x]
        total += SOIL_TYPES[soil_type]["cost"] if soil_type else 1.0
    return total


# =====================================================
# 8. FRONTIER-BASED EXPLORATION
# =====================================================

def find_frontiers():

    frontiers = []

    for y in range(ROWS):

        for x in range(COLS):

            if occupancy_map[y][x] != 0:
                continue

            unknown_neighbors = 0

            for nx, ny in neighbors(x, y):

                if (
                    inside(nx, ny)
                    and occupancy_map[ny][nx] == -1
                ):

                    unknown_neighbors += 1

            if unknown_neighbors > 0:

                frontiers.append(
                    ((x, y), unknown_neighbors)
                )

    return frontiers


def choose_frontier():

    global path
    global selected_frontier
    global exploration_status

    frontiers = find_frontiers()
    ranked_targets = []

    for candidate, information_gain in frontiers:
        if candidate == robot:
            continue

        candidate_path = astar(robot, candidate)
        if not candidate_path:
            continue

        travel_cost = get_path_cost(candidate_path)
        score = travel_cost - information_gain * 2.5
        ranked_targets.append((score, candidate, candidate_path))

    if not ranked_targets:
        path = []
        selected_frontier = None
        return False

    ranked_targets.sort(key=lambda item: item[0])
    _, selected_frontier, path = ranked_targets[0]
    exploration_status = "EXPLORING UNKNOWN TERRAIN"
    return True


# =====================================================
# 8. MOVING OBSTACLE
# =====================================================

def update_obstacle():

    global obstacle_direction
    global last_obstacle_time

    now = time.time()

    if now - last_obstacle_time < OBSTACLE_DELAY:
        return

    last_obstacle_time = now

    old_x, old_y = obstacle

    if occupancy_map[old_y][old_x] == 1:
        occupancy_map[old_y][old_x] = -1

    next_x = old_x + obstacle_direction

    if next_x >= 19 or next_x <= 13:

        obstacle_direction *= -1
        next_x = old_x + obstacle_direction

    obstacle[0] = next_x


# =====================================================
# 9. START EXPLORATION
# =====================================================

def set_target_from_coordinates(x, y):
    global selected_target, exploration_status, path, autopilot, mission_complete
    if not inside(x, y):
        exploration_status = f"INVALID TARGET: x 0-{COLS-1}, y 0-{ROWS-1}"
        return False
    if habitat[y][x] == 1:
        exploration_status = "TARGET IS A WALL / NON-TRAVERSABLE CELL"
        return False
    if (x, y) == tuple(obstacle):
        exploration_status = "TARGET IS BLOCKED BY THE MOVING OBSTACLE"
        return False
    selected_target = (x, y)
    path = []
    autopilot = False
    mission_complete = False
    target_history.append({"target": (x, y),
        "set_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "status": "PENDING"})
    exploration_status = f"TARGET SET TO ({x}, {y}) - PRESS SPACE TO START"
    return True


def start_exploration():
    global autopilot, mission_complete, exploration_status
    global path, selected_frontier, mission_phase, mission_start_time
    global detected_features, last_move_time
    if selected_target is None:
        exploration_status = "PRESS T AND ENTER TARGET COORDINATES FIRST"
        return
    if robot == selected_target:
        exploration_status = "ALREADY AT TARGET - ENTER A NEW TARGET"
        return
    path = astar(robot, selected_target)
    if not path:
        exploration_status = "NO ROUTE TO TARGET - CHECK COORDINATES"
        return
    autopilot = True
    mission_complete = False
    selected_frontier = None
    mission_phase = "TO USER TARGET"
    if mission_start_time is None:
        mission_start_time = time.time()
    last_move_time = 0
    detected_features = set()
    exploration_status = f"TRAVELLING TO TARGET ({selected_target[0]}, {selected_target[1]})"


# =====================================================
# 10. DESTINATION MISSION
# =====================================================

def start_mission():
    # The old fixed-destination mission has been removed.
    start_exploration()


# =====================================================
# 11. ROBOT MOVEMENT
# =====================================================

def finish_mission():
    global autopilot, mission_complete, mission_phase, exploration_status, path
    autopilot = False
    mission_complete = True
    mission_phase = "WAITING FOR NEXT TARGET"
    path = []
    exploration_status = f"TARGET REACHED: {robot} - WAITING FOR NEXT TARGET"
    if target_history:
        target_history[-1]["status"] = "REACHED"
        target_history[-1]["reached_at"] = datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def move_robot():
    global robot, path, autopilot, distance_travelled, exploration_status, last_move_time
    if not autopilot:
        return
    now = time.time()
    if now - last_move_time < MOVE_DELAY:
        return
    last_move_time = now
    if robot == selected_target:
        finish_mission()
        return
    if not path or path[0] == robot:
        path = astar(robot, selected_target)
        if path and path[0] == robot:
            path.pop(0)
        if not path:
            autopilot = False
            exploration_status = "NO SAFE ROUTE FOUND - ENTER ANOTHER TARGET"
            if target_history:
                target_history[-1]["status"] = "BLOCKED"
            return
    nx, ny = path[0]
    if actual_blocked(nx, ny):
        occupancy_map[ny][nx] = 1
        path = astar(robot, selected_target)
        if path and path[0] == robot:
            path.pop(0)
        if not path:
            autopilot = False
            exploration_status = "TARGET ROUTE BLOCKED - ENTER ANOTHER TARGET"
            if target_history:
                target_history[-1]["status"] = "BLOCKED"
        return
    robot = (nx, ny)
    path.pop(0)
    distance_travelled += 1
    lidar_scan()
    if robot == selected_target:
        finish_mission()


def save_simulation_report():
    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)
    default_name = f"Lunabot_Report_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    filename = filedialog.asksaveasfilename(parent=root, title="Save Lunabot Simulation Report",
        initialfile=default_name, defaultextension=".csv",
        filetypes=[("CSV report", "*.csv"), ("All files", "*.*")])
    if not filename:
        root.destroy()
        return
    known = sum(1 for row in occupancy_map for cell in row if cell != -1)
    total = ROWS * COLS
    percentages, observed_soil_cells = get_soil_percentages()
    elapsed = time.time() - mission_start_time if mission_start_time else 0.0
    craters = sum(1 for pos in detected_features if TERRAIN_FEATURES[pos] == "CRATER")
    depressions = sum(1 for pos in detected_features if TERRAIN_FEATURES[pos] == "DEPRESSION")
    occupied = sum(1 for row in occupancy_map for cell in row if cell == 1)
    rows = [
        ["LUNABOT SIMULATION REPORT", ""],
        ["Generated", datetime.now().strftime("%Y-%m-%d %H:%M:%S")],
        ["Final status", exploration_status], ["Start position", str(start_position)],
        ["Final robot position", str(robot)], ["Total distance (grid cells)", distance_travelled],
        ["Elapsed time (seconds)", f"{elapsed:.1f}"], ["Map coverage (%)", f"{known / total * 100:.1f}"],
        ["Known cells", f"{known}/{total}"], ["Observed soil cells", observed_soil_cells],
        ["Compact regolith (%)", f"{percentages.get('COMPACT REGOLITH', 0):.1f}"],
        ["Fine dust (%)", f"{percentages.get('FINE DUST', 0):.1f}"],
        ["Rocky soil (%)", f"{percentages.get('ROCKY SOIL', 0):.1f}"],
        ["Loose regolith (%)", f"{percentages.get('LOOSE REGOLITH', 0):.1f}"],
        ["Detected craters", craters], ["Detected depressions", depressions],
        ["Occupied cells", occupied], ["Detected terrain features", len(detected_features)],
        [], ["TARGET HISTORY"], ["Target coordinates", "Set at", "Status", "Reached at"]]
    for item in target_history:
        rows.append([str(item["target"]), item.get("set_at", ""),
                     item.get("status", ""), item.get("reached_at", "")])
    try:
        with open(filename, "w", newline="", encoding="utf-8") as report_file:
            csv.writer(report_file).writerows(rows)
        messagebox.showinfo("Report saved", "Simulation report saved to:\\n" + filename, parent=root)
    except OSError as exc:
        messagebox.showerror("Could not save report", str(exc), parent=root)
    finally:
        root.destroy()


# =====================================================
# 12. DRAW OCCUPANCY MAP
# =====================================================

def draw_map():

    screen.fill((17, 22, 32))

    for y in range(ROWS):

        for x in range(COLS):

            value = occupancy_map[y][x]

            if value == -1:

                if is_occluded_from_robot(x, y):

                    # LIGHT LAVENDER = UNKNOWN BUT OCCLUDED
                    color = (190, 155, 235)

                else:

                    # DARK CHARCOAL = UNKNOWN
                    color = (48, 55, 68)

            elif value == 0:

                # Soil colour is shown only after the rover observes a free cell.
                soil_type = soil_map[y][x]
                color = SOIL_TYPES[soil_type]["color"] if soil_type else (190, 205, 210)

            else:

                # RED = OCCUPIED
                color = (220, 75, 65)

            rect = pygame.Rect(
                x * CELL,
                y * CELL,
                CELL,
                CELL
            )

            pygame.draw.rect(screen, color, rect)

            pygame.draw.rect(
                screen,
                (28, 35, 45),
                rect,
                1
            )


# =====================================================
# 13. DRAW SENSOR RADIUS
# =====================================================

def draw_sensor_radius():

    rx = robot[0] * CELL + CELL // 2
    ry = robot[1] * CELL + CELL // 2

    pygame.draw.circle(
        screen,
        (110, 80, 35),
        (rx, ry),
        LIDAR_RANGE,
        1
    )


# =====================================================
# 14. DRAW ORANGE LIDAR RAYS
# =====================================================

def draw_lidar():

    for start, end, hit in scan_rays:

        pygame.draw.line(
            screen,
            (255, 145, 35),
            start,
            end,
            1
        )

        if hit:

            pygame.draw.circle(
                screen,
                (255, 190, 55),
                (int(end[0]), int(end[1])),
                4
            )


# =====================================================
# 15. DRAW SELECTED FRONTIER
# =====================================================

def draw_selected_frontier():

    if selected_frontier is None:
        return

    x, y = selected_frontier

    rect = pygame.Rect(
        x * CELL + 3,
        y * CELL + 3,
        CELL - 6,
        CELL - 6
    )

    pygame.draw.rect(
        screen,
        (255, 215, 55),
        rect,
        3,
        border_radius=5
    )

    pygame.draw.circle(
        screen,
        (255, 215, 55),
        (
            x * CELL + CELL // 2,
            y * CELL + CELL // 2
        ),
        4
    )


def draw_user_target():

    if selected_target is None:
        return

    x, y = selected_target
    center = (x * CELL + CELL // 2, y * CELL + CELL // 2)
    pygame.draw.circle(screen, (255, 215, 55), center, 14, 3)
    label = small_font.render("TARGET", True, (255, 215, 55))
    screen.blit(label, (x * CELL - 2, y * CELL - 15))


# =====================================================
# 16. DRAW PATH
# =====================================================

def draw_path():

    if not path:
        return

    points = [
        (
            robot[0] * CELL + CELL // 2,
            robot[1] * CELL + CELL // 2
        )
    ]

    for x, y in path:

        points.append(
            (
                x * CELL + CELL // 2,
                y * CELL + CELL // 2
            )
        )

    if len(points) > 1:

        pygame.draw.lines(
            screen,
            (255, 205, 65),
            False,
            points,
            4
        )


# =====================================================
# 17. DRAW ROBOT
# =====================================================

def draw_robot():

    x = robot[0] * CELL + CELL // 2
    y = robot[1] * CELL + CELL // 2

    pygame.draw.circle(
        screen,
        (30, 130, 255),
        (x, y),
        13
    )

    pygame.draw.circle(
        screen,
        (220, 240, 255),
        (x, y),
        13,
        2
    )


# =====================================================
# 18. DRAW MOVING OBSTACLE
# =====================================================

def draw_obstacle():

    x = obstacle[0] * CELL
    y = obstacle[1] * CELL

    pygame.draw.rect(
        screen,
        (230, 85, 65),
        (x + 5, y + 5, CELL - 10, CELL - 10),
        border_radius=5
    )


# =====================================================
# 19. DRAW DESTINATION
# =====================================================

def draw_start_marker():

    x, y = start_position
    center = (x * CELL + CELL // 2, y * CELL + CELL // 2)
    pygame.draw.circle(screen, (80, 220, 120), center, 15, 2)


# =====================================================
# 20. DASHBOARD
# =====================================================

def draw_dashboard():

    panel_y = ROWS * CELL
    pygame.draw.rect(screen, (25, 32, 45), (0, panel_y, WIDTH, HEIGHT - panel_y))
    pygame.draw.line(screen, (80, 100, 125), (0, panel_y), (WIDTH, panel_y), 2)

    title = large_font.render("LUNABOT | EXPLORATION MISSION REPORT", True, (100, 200, 255))
    screen.blit(title, (18, panel_y + 8))

    known = sum(1 for row in occupancy_map for cell in row if cell != -1)
    total = ROWS * COLS
    coverage = (known / total) * 100
    frontiers = len(find_frontiers())
    percentages, observed_soil_cells = get_soil_percentages()

    now = mission_end_time or time.time()
    elapsed = (now - mission_start_time) if mission_start_time else 0.0
    exploration_time = (
        exploration_end_time - mission_start_time
        if exploration_end_time and mission_start_time
        else (elapsed if mission_start_time else 0.0)
    )
    return_time = (
        mission_end_time - exploration_end_time
        if mission_end_time and exploration_end_time
        else (now - exploration_end_time if exploration_end_time else 0.0)
    )

    crater_count = sum(1 for pos in detected_features if TERRAIN_FEATURES[pos] == "CRATER")
    depression_count = sum(1 for pos in detected_features if TERRAIN_FEATURES[pos] == "DEPRESSION")
    obstacle_count = sum(1 for row in occupancy_map for cell in row if cell == 1)

    left_lines = [
        f"STATUS             : {exploration_status}",
        f"Start / home       : {start_position}",
        f"User target        : {selected_target if selected_target else 'Not selected'}",
        f"Current position   : {robot}",
        f"Total distance     : {distance_travelled} grid cells",
        f"Exploration / return: {exploration_distance} / {return_distance} cells",
        f"Total elapsed time : {elapsed:.1f} seconds",
        f"Explore / return   : {exploration_time:.1f} / {return_time:.1f} sec",
        f"Map coverage       : {coverage:.1f}% ({known}/{total} cells)",
        f"Frontiers remaining: {frontiers}",
    ]

    right_lines = [
        f"SOIL DISTRIBUTION ({observed_soil_cells} observed free cells)",
        f"Compact regolith   : {percentages.get('COMPACT REGOLITH', 0):5.1f}%",
        f"Fine dust          : {percentages.get('FINE DUST', 0):5.1f}%",
        f"Rocky soil         : {percentages.get('ROCKY SOIL', 0):5.1f}%",
        f"Loose regolith     : {percentages.get('LOOSE REGOLITH', 0):5.1f}%",
        f"Detected craters   : {crater_count}",
        f"Detected depressions: {depression_count}",
        f"Occupied cells     : {obstacle_count}",
        f"Detected features  : {len(detected_features)}",
        "MODEL NOTE: soil/features are synthetic simulation data",
    ]

    for i, line in enumerate(left_lines):
        color = (100, 230, 145) if i == 0 and mission_complete else (225, 230, 240)
        screen.blit(small_font.render(line, True, color), (18, panel_y + 43 + i * 20))

    for i, line in enumerate(right_lines):
        color = (100, 200, 255) if i == 0 else (225, 230, 240)
        screen.blit(small_font.render(line, True, color), (570, panel_y + 43 + i * 20))

    help_text = "T: enter target (x,y)   SPACE: start/pause   E: export report   R: reset | Green = start"
    screen.blit(small_font.render(help_text, True, (180, 195, 210)), (18, 718))

    if coordinate_input:
        overlay = pygame.Rect(250, 300, 600, 110)
        pygame.draw.rect(screen, (35, 45, 62), overlay, border_radius=10)
        pygame.draw.rect(screen, (100, 200, 255), overlay, 2, border_radius=10)
        prompt = font.render("Enter target coordinates as x,y then press ENTER:", True, (235, 240, 250))
        value = large_font.render(coordinate_text + "|", True, (255, 215, 80))
        screen.blit(prompt, (270, 320))
        screen.blit(value, (270, 360))



# =====================================================
# 21. RESET SIMULATION
# =====================================================

def reset_simulation():

    global robot, occupancy_map, obstacle, obstacle_direction
    global autopilot, mission_mode, mission_complete, path
    global distance_travelled, exploration_status
    global last_move_time, last_scan_time, last_obstacle_time
    global selected_frontier, scan_rays, selected_target, coordinate_input, coordinate_text, target_history
    global start_position, mission_phase, mission_start_time
    global exploration_end_time, mission_end_time
    global exploration_distance, return_distance, detected_features

    robot = (6, 5)
    start_position = robot
    occupancy_map = [[-1 for _ in range(COLS)] for _ in range(ROWS)]
    obstacle = [14, 6]
    obstacle_direction = 1

    autopilot = False
    mission_mode = False
    mission_complete = False
    path = []
    distance_travelled = 0
    exploration_status = "READY"
    selected_frontier = None
    selected_target = None
    coordinate_input = False
    coordinate_text = ""
    target_history = []
    scan_rays = []

    mission_phase = "READY"
    mission_start_time = None
    exploration_end_time = None
    mission_end_time = None
    exploration_distance = 0
    return_distance = 0
    detected_features = set()

    last_move_time = 0
    last_scan_time = 0
    last_obstacle_time = 0
    lidar_scan()


# =====================================================
# 22. MAIN LOOP
# =====================================================

def main():

    global autopilot, last_scan_time, selected_target, exploration_status, coordinate_input, coordinate_text

    running = True
    lidar_scan()

    while running:
        clock.tick(60)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                if target_history:
                    save_simulation_report()
                running = False

            if event.type == pygame.KEYDOWN:
                if coordinate_input:
                    if event.key == pygame.K_RETURN:
                        try:
                            parts = coordinate_text.replace(" ", "").split(",")
                            if len(parts) != 2:
                                raise ValueError
                            set_target_from_coordinates(int(parts[0]), int(parts[1]))
                        except ValueError:
                            exploration_status = "INVALID FORMAT - ENTER x,y (example 18,7)"
                        coordinate_input = False
                        coordinate_text = ""
                    elif event.key == pygame.K_ESCAPE:
                        coordinate_input = False
                        coordinate_text = ""
                        exploration_status = "TARGET ENTRY CANCELLED"
                    elif event.key == pygame.K_BACKSPACE:
                        coordinate_text = coordinate_text[:-1]
                    else:
                        char = event.unicode
                        if char.isdigit() or (char == "," and "," not in coordinate_text):
                            coordinate_text += char
                else:
                    if event.key == pygame.K_t and not autopilot:
                        coordinate_input = True
                        coordinate_text = ""
                        exploration_status = "ENTER TARGET COORDINATES"
                    elif event.key == pygame.K_SPACE:
                        if autopilot:
                            autopilot = False
                            exploration_status = "PAUSED"
                        else:
                            start_exploration()
                    elif event.key == pygame.K_e:
                        save_simulation_report()
                    elif event.key == pygame.K_r:
                        reset_simulation()

        update_obstacle()

        if time.time() - last_scan_time > SCAN_DELAY:
            lidar_scan()
            last_scan_time = time.time()

        if autopilot:
            move_robot()

        draw_map()
        draw_sensor_radius()
        draw_lidar()
        draw_path()
        draw_selected_frontier()
        draw_user_target()
        draw_start_marker()
        draw_obstacle()
        draw_robot()
        draw_dashboard()

        pygame.display.flip()

    pygame.quit()


# =====================================================
# PROGRAM ENTRY POINT
# =====================================================

if __name__ == "__main__":
    main()
