# main.py
# main.py (initialization and helpers)
import pygame, sys, math, csv, time
from config import *
from entities import Target, Missile, compute_guidance
from utils import add, mul  # if used elsewhere

pygame.init()
screen = pygame.display.set_mode((WIDTH, HEIGHT))
clock = pygame.time.Clock()
font = pygame.font.SysFont("Consolas", 16)
last_miss_distance = None 

# helper: world -> screen conversion
# origin: left-bottom corner margin
MARGIN_X = 60
MARGIN_Y = 60
def to_screen(world_pos):
    # world_pos: (x,y) meters, +y is up
    sx = int(MARGIN_X + world_pos[0] * SCALE)
    sy = int(HEIGHT - (MARGIN_Y + world_pos[1] * SCALE))
    return (sx, sy)

def draw_vec_world(world_pos, vec, scale_factor=0.2):
    p1 = to_screen(world_pos)
    p2_world = (world_pos[0] + vec[0]*scale_factor, world_pos[1] + vec[1]*scale_factor)
    pygame.draw.line(screen, VECTOR_COLOR, p1, to_screen(p2_world), 2)


# main.py: add just after helper functions
# Predefined case parameters (meters / m/s)
CASE_PARAMS = {
    'A': {
        'target_pos': (5000.0, 0.0),
        'target_vel': (0.0, 0.0)
    },
    'B': {
        'target_pos': (5000.0, 0.0),
        'target_vel': (0.0, +200.0)   # change sign to +200 if intended
    }
}

N_OPTIONS = [3.0, 4.0, 5.0]    # you will test these
current_case = 'B'             # default
current_N = N_OPTIONS[0]       # default

# missile starting pos (meters) — change if you intended different sign
MISSILE_START = (0.0, 1000.0)

# state holders (will be initialized by init_run)
missile = None
target = None
time_elapsed = 0.0
log_writer = None
log_file = None
running_sim = False
auto_run_mode = False   # set True if you want automatic runs over N list
auto_run_index = 0

def init_run(case_key, N_val):
    global missile, target, time_elapsed, log_file, log_writer, running_sim
    global last_miss_distance
    last_miss_distance = None 
    params = CASE_PARAMS[case_key]
    # init positions and velocities (world units)
    tpos = params['target_pos']
    tvel = params['target_vel']
    # missile initial velocity pointing approximately at target
    dx = tpos[0] - MISSILE_START[0]
    dy = tpos[1] - MISSILE_START[1]
    dnorm = math.hypot(dx, dy)
    if dnorm < 1e-9:
        t_hat = (1.0, 0.0)
    else:
        t_hat = (dx/dnorm, dy/dnorm)
    mvel = (t_hat[0]*MISSILE_SPEED, t_hat[1]*MISSILE_SPEED)

    missile = Missile(MISSILE_START, mvel, MISSILE_SPEED)
    target = Target(tpos, tvel)

    # set guidance N global
    global NAVIGATION_CONST
    NAVIGATION_CONST = N_val

    # logging
    if log_file:
        log_file.close()
    log_file = open(f"data/log_{case_key}_N{int(N_val)}.csv", "w", newline="")
    log_writer = csv.writer(log_file)
    log_writer.writerow(["t","rng","lambda_dot","Vc","a_n"])

    time_elapsed = 0.0
    running_sim = True


# main loop (replace your while running loop)
init_run(current_case, current_N)  # start initial run
paused = False

while True:
    dt = DT
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            if log_file: log_file.close()
            pygame.quit(); sys.exit()
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_1:
                current_N = N_OPTIONS[0]; init_run(current_case, current_N)
            elif event.key == pygame.K_2:
                current_N = N_OPTIONS[1]; init_run(current_case, current_N)
            elif event.key == pygame.K_3:
                current_N = N_OPTIONS[2]; init_run(current_case, current_N)
            elif event.key == pygame.K_a:
                current_case = 'A'; init_run(current_case, current_N)
            elif event.key == pygame.K_b:
                current_case = 'B'; init_run(current_case, current_N)
            elif event.key == pygame.K_r:
                init_run(current_case, current_N)
            elif event.key == pygame.K_SPACE:
                paused = not paused
            elif event.key == pygame.K_t:  # toggle auto-run over N list
                auto_run_mode = not auto_run_mode
                if auto_run_mode:
                    auto_run_index = 0
                    init_run(current_case, N_OPTIONS[auto_run_index])

    if paused or not running_sim:
        # still draw HUD and wait
        pass
    else:
        # target maneuver: for Case B we use constant velocity (no change)
        # compute guidance using world units
                # compute guidance using world units (uses positions at start of step)
        a_n, lambda_dot, Vc, rng_before = compute_guidance(missile, target, NAVIGATION_CONST)

        # store previous world positions (for closest-approach math)
        m_pos_prev = missile.pos
        t_pos_prev = target.pos

        # apply accel and update to end-of-step
        missile.apply_normal_accel(a_n, dt)
        missile.update(dt)
        target.update(dt)  # constant velocity for these cases

        # new positions after step
        m_pos_new = missile.pos
        t_pos_new = target.pos

        # relative vector at start and end of step (target - missile)
        r_old_x = t_pos_prev[0] - m_pos_prev[0]
        r_old_y = t_pos_prev[1] - m_pos_prev[1]
        r_new_x = t_pos_new[0] - m_pos_new[0]
        r_new_y = t_pos_new[1] - m_pos_new[1]

        dr_x = r_new_x - r_old_x
        dr_y = r_new_y - r_old_y

        # find s in [0,1] that minimizes |r_old + s*dr|
        denom = dr_x*dr_x + dr_y*dr_y
        if denom > 1e-12:
            s = - (r_old_x*dr_x + r_old_y*dr_y) / denom
            s_clamp = max(0.0, min(1.0, s))
        else:
            s_clamp = 1.0   # no motion or too small: check endpoint

        # closest relative vector and miss distance
        r_closest_x = r_old_x + s_clamp*dr_x
        r_closest_y = r_old_y + s_clamp*dr_y
        miss_dist = math.hypot(r_closest_x, r_closest_y)

        # Logging: log end-of-step state (time = time_elapsed + dt)
        try:
            log_writer.writerow([time_elapsed + dt, math.hypot(r_new_x, r_new_y), lambda_dot, Vc, a_n])
        except Exception:
            pass

        # Check intercept using closest approach during this dt
        if miss_dist <= INTERCEPT_RADIUS:
            # intercept occurred at fractional time s_clamp*dt
            t_of_impact = time_elapsed + s_clamp*dt

            last_miss_distance = miss_dist
            status = "INTERCEPT"

            # print with impact time and miss distance (usually ~0)
            print(f"Case {current_case} N={current_N} finished: {status}, miss_distance = {miss_dist:.3f} m, time = {t_of_impact:.3f} s")

            # optionally append a final log row with impact time and miss distance
            try:
                log_writer.writerow([t_of_impact, miss_dist, lambda_dot, Vc, a_n])
                log_file.close()
            except Exception:
                pass

            running_sim = False

            # handle auto-run advance
            if auto_run_mode:
                auto_run_index += 1
                if auto_run_index < len(N_OPTIONS):
                    current_N = N_OPTIONS[auto_run_index]
                    init_run(current_case, current_N)
                else:
                    auto_run_mode = False

            # update time_elapsed to the impact time for consistency
            time_elapsed = t_of_impact
        else:
            # no intercept this step — continue normally
            time_elapsed += dt


    # --- DRAW ---
    screen.fill(BG_COLOR)

    # draw trails (convert all positions in trails to screen)
    if missile and len(missile.trail) > 1:
        pts = [to_screen(p) for p in missile.trail]
        pygame.draw.lines(screen, TRAIL_COLOR, False, pts, 2)
    if target and len(target.trail) > 1:
        pts2 = [to_screen(p) for p in target.trail]
        pygame.draw.lines(screen, (80,120,200), False, pts2, 1)

    # LOS line
    if missile and target:
        pygame.draw.line(screen, LOS_COLOR, to_screen(missile.pos), to_screen(target.pos), 1)

    # entities
    if missile:
        pygame.draw.circle(screen, MISSILE_COLOR, to_screen(missile.pos), max(3,int(6*SCALE)))
    if target:
        pygame.draw.circle(screen, TARGET_COLOR, to_screen(target.pos), max(3,int(6*SCALE)))

    # velocity vectors (small scale for drawing)
    if missile: draw_vec_world(missile.pos, missile.vel, scale_factor=0.08)
    if target: draw_vec_world(target.pos, target.vel, scale_factor=0.08)

    # HUD
    rng_display = 0.0
    a_n_display = 0.0
    lambda_dot_display = 0.0
    Vc_display = 0.0
    if running_sim and missile and target:
        # recompute for HUD if available (safe)
        a_n_display, lambda_dot_display, Vc_display, rng_display = compute_guidance(missile, target, NAVIGATION_CONST)
    elif last_miss_distance is not None:
        rng_display = last_miss_distance

    hud_lines = [
        f"Case: {current_case}   N: {current_N}   Auto-run: {'ON' if auto_run_mode else 'OFF'}",
        f"t = {time_elapsed:.2f} s",
        f"range = {rng_display:.2f} m",
        f"miss_distance = {rng_display:.2f} m",
        f"lambda_dot = {lambda_dot_display:.5f} rad/s",
        f"Vc = {Vc_display:.2f} m/s",
        f"a_n = {a_n_display:.2f} m/s^2",
        "Controls: 1/2/3: N, A/B: case, R: reset, Space: pause, T: auto-run"
    ]
    for i,l in enumerate(hud_lines):
        surf = font.render(l, True, FONT_COLOR)
        screen.blit(surf, (8, 8 + 18*i))

    pygame.display.flip()
    clock.tick(FPS)
