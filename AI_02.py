import pygame
import sys
import heapq
import random
import time
import math

pygame.init()

# ── CONSTANTS ──────────────────────────────
CELL   = 26
MENU_W = 520
MENU_H = 680

# ── COLORS ─────────────────────────────────
BG         = (8,   4,   20)
PANEL      = (18,  8,   40)
BORDER     = (100, 50,  200)
WHITE      = (240, 240, 255)
GREY       = (120, 120, 150)
START_C    = (0,   255, 0)      # Bright Green = Start
GOAL_C     = (255, 30,  30)     # Bright Red = Goal
PATH_C     = (240, 25, 25)      # dull red = Path
AGENT_C    = (255, 255, 255)    # White = Agent
WALL_C     = (55,  55,  75)     # Dark Grey = Wall
EMPTY_C    = (20,  10,  45)     # Dark = Empty
GRID_LINE  = (35,  18,  65)
FRONTIER_C = (255, 220, 0)      # Yellow = Frontier
VISITED_C  = (60,  80,  200)    # Blue = Visited
YELLOW     = (255, 220, 0)
CYAN       = (0,   220, 255)
PINK       = (255, 100, 180)
GREEN      = (0,   220, 120)
RED        = (255, 80,  80)
SELECTED   = (120, 60,  255)
HOVER      = (60,  30,  120)

font_title = pygame.font.SysFont("consolas", 36, bold=True)
font_big   = pygame.font.SysFont("consolas", 22, bold=True)
font_med   = pygame.font.SysFont("consolas", 17)
font_small = pygame.font.SysFont("consolas", 14)

# ── BUTTON ─────────────────────────────────
class Button:
    def __init__(self, x, y, w, h, text, color=SELECTED):
        self.rect    = pygame.Rect(x, y, w, h)
        self.text    = text
        self.color   = color
        self.hovered = False

    def draw(self, surface, selected=False):
        c = (180,100,255) if selected else (self.color if not self.hovered else HOVER)
        pygame.draw.rect(surface, c, self.rect, border_radius=8)
        pygame.draw.rect(surface, BORDER, self.rect, 2, border_radius=8)
        txt = font_med.render(self.text, True, WHITE)
        surface.blit(txt, (self.rect.centerx - txt.get_width()//2,
                           self.rect.centery - txt.get_height()//2))

    def is_hovered(self, pos):
        self.hovered = self.rect.collidepoint(pos)
        return self.hovered

    def is_clicked(self, pos):
        return self.rect.collidepoint(pos)

# ── SLIDER ─────────────────────────────────
class Slider:
    def __init__(self, x, y, w, min_val, max_val, val):
        self.x, self.y, self.w = x, y, w
        self.min_val  = min_val
        self.max_val  = max_val
        self.val      = val
        self.dragging = False

    def draw(self, surface):
        pygame.draw.rect(surface, WALL_C, (self.x, self.y+8, self.w, 6), border_radius=3)
        ratio  = (self.val - self.min_val) / (self.max_val - self.min_val)
        knob_x = int(self.x + ratio * self.w)
        pygame.draw.circle(surface, SELECTED, (knob_x, self.y+11), 11)
        pygame.draw.circle(surface, BORDER,   (knob_x, self.y+11), 11, 2)
        pct = int(ratio * 100)
        txt = font_small.render(f"{pct}%", True, WHITE)
        surface.blit(txt, (knob_x - txt.get_width()//2, self.y - 18))

    def handle(self, event):
        if event.type == pygame.MOUSEBUTTONDOWN:
            mx, my = event.pos
            ratio  = (self.val - self.min_val) / (self.max_val - self.min_val)
            kx     = int(self.x + ratio * self.w)
            if abs(mx-kx) < 14 and abs(my-(self.y+11)) < 14:
                self.dragging = True
        if event.type == pygame.MOUSEBUTTONUP:
            self.dragging = False
        if event.type == pygame.MOUSEMOTION and self.dragging:
            mx    = max(self.x, min(event.pos[0], self.x+self.w))
            ratio = (mx - self.x) / self.w
            self.val = self.min_val + ratio*(self.max_val - self.min_val)

# ── HEURISTICS ─────────────────────────────
def get_h(a, b, htype):
    if htype == "euclidean":
        return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

# ── GBFS ───────────────────────────────────
def gbfs(s, goal, grid, ROWS, COLS, htype):
    t0 = time.time()
    frontier_set  = set()
    visited_set   = set()
    frontier_heap = []
    heapq.heappush(frontier_heap, (get_h(s, goal, htype), s))
    frontier_set.add(s)
    came_from = {}
    nodes = 0

    while frontier_heap:
        _, cur = heapq.heappop(frontier_heap)
        frontier_set.discard(cur)
        visited_set.add(cur)
        nodes += 1

        if cur == goal:
            path = []
            while cur in came_from:
                path.append(cur); cur = came_from[cur]
            path.reverse()
            return path, nodes, round((time.time()-t0)*1000,2), visited_set, frontier_set

        for dr,dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr,nc = cur[0]+dr, cur[1]+dc
            nb    = (nr,nc)
            if (0<=nr<ROWS and 0<=nc<COLS and
                grid[nr][nc]!=1 and nb not in visited_set and nb not in frontier_set):
                frontier_set.add(nb)
                came_from[nb] = cur
                heapq.heappush(frontier_heap, (get_h(nb,goal,htype), nb))

    return [], nodes, 0, visited_set, frontier_set

# ── A* ─────────────────────────────────────
def astar(s, goal, grid, ROWS, COLS, htype):
    t0 = time.time()
    frontier_set  = set()
    visited_set   = set()
    frontier_heap = []
    heapq.heappush(frontier_heap, (0, s))
    frontier_set.add(s)
    came_from = {}
    g_score   = {s: 0}
    nodes     = 0

    while frontier_heap:
        _, cur = heapq.heappop(frontier_heap)
        frontier_set.discard(cur)
        visited_set.add(cur)
        nodes += 1

        if cur == goal:
            path = []
            while cur in came_from:
                path.append(cur); cur = came_from[cur]
            path.reverse()
            return path, nodes, round((time.time()-t0)*1000,2), visited_set, frontier_set

        for dr,dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr,nc = cur[0]+dr, cur[1]+dc
            nb    = (nr,nc)
            if 0<=nr<ROWS and 0<=nc<COLS and grid[nr][nc]!=1:
                ng = g_score[cur]+1
                if nb not in g_score or ng < g_score[nb]:
                    g_score[nb] = ng
                    heapq.heappush(frontier_heap, (ng+get_h(nb,goal,htype), nb))
                    frontier_set.add(nb)
                    came_from[nb] = cur

    return [], nodes, 0, visited_set, frontier_set

# ══════════════════════════════════════════
#  MENU SCREEN
# ══════════════════════════════════════════
def run_menu():
    screen = pygame.display.set_mode((MENU_W, MENU_H))
    pygame.display.set_caption("✦ AI Pathfinding — Menu ✦")

    algo_btns = [Button(60,200,180,44,"GBFS"), Button(280,200,180,44,"A*  Search")]
    h_btns    = [Button(60,310,180,44,"Manhattan"), Button(280,310,180,44,"Euclidean")]
    size_btns = [Button(40,420,120,44,"15 x 15"), Button(200,420,120,44,"20 x 20"), Button(360,420,120,44,"25 x 25")]
    start_btn = Button(160,580,200,52,"  START", color=(60,180,80))
    density_slider = Slider(60, 510, 400, 0.1, 0.5, 0.3)

    sel_algo = 1
    sel_h    = 0
    sel_size = 1
    sizes    = [(15,15),(20,20),(25,25)]
    clock    = pygame.time.Clock()

    while True:
        mx, my = pygame.mouse.get_pos()
        screen.fill(BG)

        t1 = font_title.render("AI PATHFINDING", True, (180,80,255))
        t2 = font_title.render("   AGENT",       True, CYAN)
        screen.blit(t1, (MENU_W//2 - t1.get_width()//2, 30))
        screen.blit(t2, (MENU_W//2 - t2.get_width()//2, 72))

        sub = font_small.render("FAST NUCES | Assignment 02", True, GREY)
        screen.blit(sub, (MENU_W//2 - sub.get_width()//2, 118))
        pygame.draw.line(screen, BORDER, (40,145), (MENU_W-40,145), 1)

        screen.blit(font_med.render("Algorithm", True, YELLOW), (60,168))
        for i,b in enumerate(algo_btns):
            b.is_hovered((mx,my)); b.draw(screen, i==sel_algo)

        screen.blit(font_med.render("Heuristic", True, YELLOW), (60,278))
        for i,b in enumerate(h_btns):
            b.is_hovered((mx,my)); b.draw(screen, i==sel_h)

        screen.blit(font_med.render("Grid Size", True, YELLOW), (60,390))
        for i,b in enumerate(size_btns):
            b.is_hovered((mx,my)); b.draw(screen, i==sel_size)

        screen.blit(font_med.render("Obstacle Density", True, YELLOW), (60,470))
        density_slider.draw(screen)

        # Color legend
        pygame.draw.rect(screen, PANEL, (40,545,440,30), border_radius=6)
        items = [(START_C,"Start"),(GOAL_C,"Goal"),(PATH_C,"Path"),
                 (FRONTIER_C,"Frontier"),(VISITED_C,"Visited"),(AGENT_C,"Agent")]
        lx = 50
        for col, label in items:
            pygame.draw.rect(screen, col, (lx, 553, 10, 10), border_radius=2)
            lt = font_small.render(label, True, GREY)
            screen.blit(lt, (lx+13, 552))
            lx += lt.get_width() + 22

        start_btn.is_hovered((mx,my))
        start_btn.draw(screen)
        pygame.display.flip()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit(); sys.exit()
            density_slider.handle(event)
            if event.type == pygame.MOUSEBUTTONDOWN:
                for i,b in enumerate(algo_btns):
                    if b.is_clicked((mx,my)): sel_algo=i
                for i,b in enumerate(h_btns):
                    if b.is_clicked((mx,my)): sel_h=i
                for i,b in enumerate(size_btns):
                    if b.is_clicked((mx,my)): sel_size=i
                if start_btn.is_clicked((mx,my)):
                    return sizes[sel_size][0], sizes[sel_size][1], \
                           ["GBFS","A*"][sel_algo], \
                           ["manhattan","euclidean"][sel_h], \
                           density_slider.val
        clock.tick(60)

# ══════════════════════════════════════════
#  GAME SCREEN
# ══════════════════════════════════════════
def run_game(ROWS, COLS, algo_name, htype, density):
    W = COLS * CELL
    H = ROWS * CELL + 120
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("AI Pathfinding Agent")

    grid  = [[0]*COLS for _ in range(ROWS)]
    start = (0, 0)
    goal  = (ROWS-1, COLS-1)

    for r in range(ROWS):
        for c in range(COLS):
            if (r,c)!=start and (r,c)!=goal:
                if random.random() < density:
                    grid[r][c] = 1

    path         = []
    visited_set  = set()
    frontier_set = set()
    agent_pos    = list(start)
    agent_path   = []
    agent_index  = 0
    dynamic_mode = False
    nodes_count  = 0
    exec_time    = 0
    result_text  = ""
    clock        = pygame.time.Clock()

    def run_algo(s):
        nonlocal nodes_count, exec_time, result_text, visited_set, frontier_set
        if algo_name == "GBFS":
            p, n, t, vs, fs = gbfs(tuple(s), goal, grid, ROWS, COLS, htype)
        else:
            p, n, t, vs, fs = astar(tuple(s), goal, grid, ROWS, COLS, htype)
        nodes_count  = n
        exec_time    = t
        visited_set  = vs
        frontier_set = fs
        result_text  = f"Path Found!  Cost={len(p)}  Nodes={n}  Time={t}ms" if p else "No Path Found!"
        return p

    def draw_scene():
        screen.fill(BG)
        path_set = set(path)

        for r in range(ROWS):
            for c in range(COLS):
                x, y = c*CELL, r*CELL
                color = EMPTY_C

                if grid[r][c] == 1:              color = WALL_C
                if (r,c) in visited_set:          color = VISITED_C    # Blue
                if (r,c) in frontier_set:         color = FRONTIER_C   # Yellow
                if (r,c) in path_set:             color = PATH_C       # Orange
                if (r,c) == start:                color = START_C      # Bright Green
                if (r,c) == goal:                 color = GOAL_C       # Bright Red
                if (r,c) == tuple(agent_pos):     color = AGENT_C      # White

                pygame.draw.rect(screen, color, (x+2,y+2,CELL-4,CELL-4), border_radius=4)
                pygame.draw.rect(screen, GRID_LINE, (x,y,CELL,CELL), 1)

        # S / G labels
        sl = font_small.render("S", True, BG)
        gl = font_small.render("G", True, BG)
        screen.blit(sl, (start[1]*CELL+CELL//2-4, start[0]*CELL+CELL//2-7))
        screen.blit(gl, (goal[1]*CELL+CELL//2-4,  goal[0]*CELL+CELL//2-7))

        # Dashboard
        dy = ROWS*CELL
        pygame.draw.rect(screen, PANEL, (0,dy,W,120))
        pygame.draw.line(screen, (180,80,255), (0,dy), (W,dy), 2)

        # Row 1
        ac = YELLOW if algo_name=="GBFS" else CYAN
        screen.blit(font_big.render(f"{algo_name}", True, ac), (10, dy+6))
        hc = PINK if htype=="euclidean" else GREEN
        screen.blit(font_big.render(f"{htype.upper()}", True, hc), (W//2-60, dy+6))
        dc = GREEN if dynamic_mode else RED
        screen.blit(font_med.render(f"DYN: {'ON' if dynamic_mode else 'OFF'}", True, dc), (W-100, dy+8))

        # Row 2 - metrics
        screen.blit(font_med.render(f"Nodes: {nodes_count}", True, WHITE), (10,  dy+38))
        screen.blit(font_med.render(f"Cost:  {len(path)}",  True, WHITE), (W//3, dy+38))
        screen.blit(font_med.render(f"Time:  {exec_time}ms",True, WHITE), (W*2//3, dy+38))

        # Row 3 - result
        rc = GREEN if "Found" in result_text and "No" not in result_text else RED
        screen.blit(font_small.render(result_text, True, rc), (10, dy+68))

        # Row 4 - color legend
        items = [(START_C,"Start"),(GOAL_C,"Goal"),(PATH_C,"Path"),
                 (FRONTIER_C,"Frontier"),(VISITED_C,"Visited"),(AGENT_C,"Agent")]
        lx = 10
        for col, label in items:
            pygame.draw.rect(screen, col, (lx, dy+88, 10, 10), border_radius=2)
            lt = font_small.render(label, True, GREY)
            screen.blit(lt, (lx+13, dy+87))
            lx += lt.get_width() + 20

        # Row 5 - controls
        screen.blit(font_small.render("SPACE=Run  D=Dynamic  G=NewMap  R=Reset  M=Menu  RightClick=RemoveWall", True, (90,90,120)), (10, dy+104))

        pygame.display.flip()

    while True:
        mx, my = pygame.mouse.get_pos()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit(); sys.exit()

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    path        = run_algo(start)
                    agent_path  = path.copy()
                    agent_index = 0
                    agent_pos   = list(start)

                if event.key == pygame.K_d:
                    dynamic_mode = not dynamic_mode

                if event.key == pygame.K_g:
                    grid = [[0]*COLS for _ in range(ROWS)]
                    for r in range(ROWS):
                        for c in range(COLS):
                            if (r,c)!=start and (r,c)!=goal:
                                if random.random() < density:
                                    grid[r][c] = 1
                    path=[]; agent_path=[]; agent_index=0
                    agent_pos=list(start); result_text=""
                    visited_set=set(); frontier_set=set()

                if event.key == pygame.K_r:
                    grid = [[0]*COLS for _ in range(ROWS)]
                    path=[]; agent_path=[]; agent_index=0
                    agent_pos=list(start); result_text=""
                    visited_set=set(); frontier_set=set()

                if event.key == pygame.K_m:
                    return

            # Left click = wall
            if pygame.mouse.get_pressed()[0]:
                r, c = my//CELL, mx//CELL
                if 0<=r<ROWS and 0<=c<COLS:
                    if (r,c)!=start and (r,c)!=goal:
                        grid[r][c] = 1

            # Right click = remove wall
            if pygame.mouse.get_pressed()[2]:
                r, c = my//CELL, mx//CELL
                if 0<=r<ROWS and 0<=c<COLS:
                    grid[r][c] = 0

        # Agent move
        if agent_path and agent_index < len(agent_path):
            nxt = agent_path[agent_index]
            if grid[nxt[0]][nxt[1]] == 1:
                agent_path  = run_algo(agent_pos)
                agent_index = 0
            else:
                agent_pos   = list(nxt)
                agent_index += 1

            if dynamic_mode and random.random() < 0.2:
                for _ in range(10):
                    r = random.randint(0, ROWS-1)
                    c = random.randint(0, COLS-1)
                    pos = (r,c)
                    if (pos!=start and pos!=goal and
                        pos!=tuple(agent_pos) and
                        pos not in set(agent_path) and
                        grid[r][c]==0):
                        grid[r][c]=1; break

        draw_scene()
        clock.tick(8)

# ── MAIN ───────────────────────────────────
while True:
    ROWS, COLS, algo, htype, density = run_menu()

    run_game(ROWS, COLS, algo, htype, density)
