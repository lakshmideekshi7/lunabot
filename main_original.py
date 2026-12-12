
import pygame
import math
import heapq
import time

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

            if occupancy_map[y][x] != 0:
                continue

            new_cost = cost_so_far[current] + 1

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
# 7. FRONTIER-BASED EXPLORATION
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

    best_goal = None
    best_score = float("inf")
    best_path = []

    for candidate, information_gain in frontiers:

        if candidate == robot:
            continue

        candidate_path = astar(robot, candidate)

        if not candidate_path:
            continue

        travel_cost = len(candidate_path) - 1

        score = travel_cost - information_gain * 2.5

        if score < best_score:

            best_score = score
            best_goal = candidate
            best_path = candidate_path

    if best_goal is None:

        path = []
        selected_frontier = None
        exploration_status = "EXPLORATION COMPLETE"

        return False

    path = best_path
    selected_frontier = best_goal
    exploration_status = "EXPLORING"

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

def start_exploration():

    global autopilot
    global mission_mode
    global mission_complete
    global path
    global selected_frontier

    autopilot = True
    mission_mode = False
    mission_complete = False

    path = []
    selected_frontier = None

    lidar_scan()
    choose_frontier()


# =====================================================
# 10. DESTINATION MISSION
# =====================================================

def start_mission():

    global autopilot
    global mission_mode
    global mission_complete
    global path
    global selected_frontier
    global exploration_status

    lidar_scan()

    mission_mode = True
    mission_complete = False
    selected_frontier = None

    path = astar(robot, destination)

    if path:

        autopilot = True
        exploration_status = "GOING TO DESTINATION"

    else:

        autopilot = False
        exploration_status = "DESTINATION NOT MAPPED"


# =====================================================
# 11. ROBOT MOVEMENT
# =====================================================

def move_robot():

    global robot
    global path
    global autopilot
    global distance_travelled
    global exploration_status
    global mission_complete
    global last_move_time

    if not autopilot:
        return

    now = time.time()

    if now - last_move_time < MOVE_DELAY:
        return

    last_move_time = now

    if path and path[0] == robot:
        path.pop(0)

    if not path:

        lidar_scan()

        if mission_mode:

            if robot == destination:

                autopilot = False
                mission_complete = True
                exploration_status = "MISSION COMPLETE"

                return

            path = astar(robot, destination)

            if not path:

                autopilot = False
                exploration_status = "NO KNOWN ROUTE"

                return

        else:

            if not choose_frontier():

                autopilot = False
                return

            if path and path[0] == robot:
                path.pop(0)

            if not path:
                return

    nx, ny = path[0]

    if actual_blocked(nx, ny):

        occupancy_map[ny][nx] = 1
        path = []

        if mission_mode:

            path = astar(robot, destination)

            if not path:

                autopilot = False
                exploration_status = "ROUTE BLOCKED"

        else:

            choose_frontier()

        return

    robot = (nx, ny)
    distance_travelled += 1

    lidar_scan()

    if len(path) > 1:

        next_x, next_y = path[1]

        if occupancy_map[next_y][next_x] == 1:
            path = []

    if mission_mode and robot == destination:

        autopilot = False
        mission_complete = True
        exploration_status = "MISSION COMPLETE"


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

                # GREY = KNOWN FREE SPACE
                color = (190, 205, 210)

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

def draw_destination():

    x = destination[0] * CELL + CELL // 2
    y = destination[1] * CELL + CELL // 2

    pygame.draw.circle(
        screen,
        (70, 220, 120),
        (x, y),
        12,
        3
    )


# =====================================================
# 20. DASHBOARD
# =====================================================

def draw_dashboard():

    panel_y = 490

    pygame.draw.rect(
        screen,
        (25, 32, 45),
        (0, panel_y, WIDTH, HEIGHT - panel_y)
    )

    pygame.draw.line(
        screen,
        (80, 100, 125),
        (0, panel_y),
        (WIDTH, panel_y),
        2
    )

    title = large_font.render(
        "LUNABOT | AUTONOMOUS EXPLORATION",
        True,
        (100, 200, 255)
    )

    screen.blit(title, (20, 505))

    known = sum(
        1
        for row in occupancy_map
        for cell in row
        if cell != -1
    )

    total = ROWS * COLS
    coverage = (known / total) * 100

    frontiers = len(find_frontiers())

    lines = [
        f"Robot position       : {robot}",
        f"Destination          : {destination}",
        f"Distance travelled   : {distance_travelled} cells",
        f"Mapped area          : {coverage:.1f}%",
        f"Frontier cells       : {frontiers}",
        f"Moving obstacle      : {tuple(obstacle)}"
    ]

    for i, line in enumerate(lines):

        screen.blit(
            font.render(
                line,
                True,
                (225, 230, 240)
            ),
            (25, 545 + i * 27)
        )

    status_color = (
        (80, 220, 130)
        if autopilot or mission_complete
        else (255, 190, 80)
    )

    screen.blit(
        font.render(
            f"STATUS: {exploration_status}",
            True,
            status_color
        ),
        (570, 545)
    )

    legend = [
        ("FREE", (190, 205, 210)),
        ("OCCUPIED", (220, 75, 65)),
        ("UNKNOWN", (48, 55, 68)),
        ("OCCLUDED", (190, 155, 235)),
        ("LIDAR", (255, 145, 35)),
        ("FRONTIER", (255, 215, 55))
    ]

    for i, (label, color) in enumerate(legend):

        x = 570 + (i % 3) * 165
        y = 585 + (i // 3) * 30

        pygame.draw.rect(
            screen,
            color,
            (x, y, 16, 16)
        )

        screen.blit(
            small_font.render(
                label,
                True,
                (220, 225, 235)
            ),
            (x + 23, y)
        )

    screen.blit(
        small_font.render(
            "SPACE: Explore/Pause    M: Destination    R: Reset",
            True,
            (180, 195, 210)
        ),
        (570, 655)
    )

    screen.blit(
        small_font.render(
            "Simulated LiDAR and robot localization",
            True,
            (130, 150, 170)
        ),
        (25, 715)
    )


# =====================================================
# 21. RESET SIMULATION
# =====================================================

def reset_simulation():

    global robot
    global occupancy_map
    global obstacle
    global obstacle_direction

    global autopilot
    global mission_mode
    global mission_complete

    global path
    global distance_travelled
    global exploration_status

    global last_move_time
    global last_scan_time
    global last_obstacle_time

    global selected_frontier
    global scan_rays

    robot = (6, 5)

    occupancy_map = [
        [-1 for _ in range(COLS)]
        for _ in range(ROWS)
    ]

    obstacle = [14, 6]
    obstacle_direction = 1

    autopilot = False
    mission_mode = False
    mission_complete = False

    path = []
    distance_travelled = 0

    exploration_status = "READY"

    selected_frontier = None
    scan_rays = []

    last_move_time = 0
    last_scan_time = 0
    last_obstacle_time = 0

    lidar_scan()


# =====================================================
# 22. MAIN LOOP
# =====================================================

def main():

    global autopilot
    global last_scan_time

    running = True

    lidar_scan()

    while running:

        clock.tick(60)

        for event in pygame.event.get():

            if event.type == pygame.QUIT:
                running = False

            if event.type == pygame.KEYDOWN:

                if event.key == pygame.K_SPACE:

                    if autopilot:

                        autopilot = False
                        exploration_status = "PAUSED"

                    else:

                        start_exploration()

                elif event.key == pygame.K_m:

                    start_mission()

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
        draw_destination()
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
