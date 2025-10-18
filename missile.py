import pygame
import tkinter as tk
from tkinter import ttk
import numpy as np

# ------------------ Proportional Navigation Step ------------------
def pn_step(m_pos, m_vel, t_pos, t_vel, N, dt, hit_threshold=10.0):
    """
    Perform one PN-guided update step
    Inputs:
        m_pos, m_vel: missile position and velocity (2D numpy arrays)
        t_pos, t_vel: target position and velocity (2D numpy arrays)
        N: navigation constant
        dt: timestep
        hit_threshold: distance to consider a hit
    Returns:
        (m_pos_new, m_vel_new, t_pos_new, t_vel_new, hit_flag, distance)
    """
    # ---- Relative position and distance ----
    rel_pos = t_pos - m_pos
    dist = np.linalg.norm(rel_pos)

    # ---- Check for hit ----
    if dist <= hit_threshold:
        # Missile reached target → freeze motion
        return m_pos.copy(), m_vel.copy(), t_pos.copy(), t_vel.copy(), True, dist

    # ---- PN acceleration calculation ----
    # Relative velocity between target and missile
    rel_vel = t_vel - m_vel

    # Closing velocity along line of sight (rate of range decrease)
    closing_velocity = -np.dot(rel_vel, rel_pos) / (dist + 1e-9)

    # Line-of-sight rate (lambda_dot), how fast LOS is rotating
    lambda_dot = (rel_pos[0]*rel_vel[1] - rel_pos[1]*rel_vel[0]) / (dist**2 + 1e-9)

    # PN acceleration magnitude (perpendicular to LOS)
    a_mag = N * closing_velocity * lambda_dot

    # Unit vectors along LOS and perpendicular to LOS
    los_unit = rel_pos / (dist + 1e-9)
    normal_unit = np.array([-los_unit[1], los_unit[0]])

    # Acceleration vector for missile
    accel = a_mag * normal_unit

    # ---- Update missile and target positions ----
    m_vel_new = m_vel + accel * dt             # update missile velocity
    m_pos_new = m_pos + m_vel_new * dt         # update missile position (semi-implicit Euler)
    t_pos_new = t_pos + t_vel * dt             # update target position (constant velocity)
    t_vel_new = t_vel.copy()                   # target velocity stays constant

    return m_pos_new, m_vel_new, t_pos_new, t_vel_new, False, dist

# ------------------ Pygame Simulation ------------------
def run_pygame_simulation(missile_pos, target_pos, target_vel, N, V_m):
    # ---- Initialize Pygame window and clock ----
    pygame.init()
    width, height = 1000, 650
    screen = pygame.display.set_mode((width, height))
    pygame.display.set_caption("Proportional Navigation Simulation (2D)")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Arial", 20)

    # ---- Initialize missile velocity toward target ----
    rel_pos_init = target_pos - missile_pos
    theta = np.arctan2(rel_pos_init[1], rel_pos_init[0])   # initial angle to target
    missile_vel = np.array([V_m * np.cos(theta), V_m * np.sin(theta)])

    # ---- Store trajectory points ----
    missile_traj = [missile_pos.copy()]
    target_traj = [target_pos.copy()]

    # ---- Simulation variables ----
    simulation_over = False
    intercept_time = None
    miss_distance = None
    t = 0.0
    dt = 0.02
    max_time = 200.0
    hit_threshold = 10.0

    # ---- Zoom and initial scaling ----
    initial_distance = max(np.linalg.norm(target_pos - missile_pos), 1.0)
    scale = min(width, height) / (0.5 * (initial_distance * 2.0))
    center = (missile_pos + target_pos) / 2.0
    def to_screen(pos):
        return int(width/2 + (pos[0]-center[0])*scale), int(height/2 - (pos[1]-center[1])*scale)

    prev_distance = np.linalg.norm(target_pos - missile_pos)

    # ---- Main Pygame loop ----
    running = True
    while running:
        # ---- Event handling ----
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False


        if not simulation_over:
            # ---- PN step update ----
            missile_pos, missile_vel, target_pos, target_vel, hit_flag, dist = pn_step(
                missile_pos, missile_vel, target_pos, target_vel, N, dt, hit_threshold
            )

            missile_traj.append(missile_pos.copy())
            target_traj.append(target_pos.copy())

            # ---- Check for hit ----
            if hit_flag:
                simulation_over = True
                intercept_time = t
                miss_distance = 0.0
            # ---- Check for miss: distance increasing after getting close ----
            elif dist > prev_distance and len(missile_traj) > 5:
                simulation_over = True
                intercept_time = float("inf")
                miss_distance = prev_distance
            elif t >= max_time:
                simulation_over = True
                intercept_time = float("inf")
                miss_distance = dist

            prev_distance = dist
            t += dt        

        # ---- Drawing the trajectories ----
        screen.fill((18, 20, 30))
        if len(missile_traj) > 1:
            pygame.draw.lines(screen, (0, 180, 255), False, [to_screen(p) for p in missile_traj], 2)
        if len(target_traj) > 1:
            pygame.draw.lines(screen, (255, 100, 100), False, [to_screen(p) for p in target_traj], 2)
        pygame.draw.circle(screen, (0, 200, 255), to_screen(missile_pos), 6)
        pygame.draw.circle(screen, (255, 100, 100), to_screen(target_pos), 6)
        pygame.draw.line(screen, (120, 120, 120), to_screen(missile_pos), to_screen(target_pos), 1)

        # ---- HUD: current time and distance ----
        current_dist = np.linalg.norm(target_pos - missile_pos)
        hud_text = f"Time: {t:.2f} s    Distance: {current_dist:.2f} m"
        screen.blit(font.render(hud_text, True, (255, 255, 255)), (16, 16))

        # ---- Display final result at bottom ----
        if simulation_over:
            if miss_distance == 0.0:
                msg = f"Intercept! Time to Intercept = {intercept_time:.2f}s, Miss Distance = 0.00 m"
            else:
                msg = f"Missed! Miss Distance = {miss_distance:.2f} m, Time to Intercept = ∞"
            screen.blit(font.render(msg, True, (255, 255, 0)), (width//2-300, height-40))

        pygame.display.flip()
        clock.tick(60)

    pygame.quit()

# ------------------ Tkinter Input UI ------------------
def run_simulation_from_ui():
    try:
        # Missile initial position and speed
        mx = float(missile_x.get())
        my = float(missile_y.get())
        V_m = float(missile_speed.get())
        # Target initial position and velocity
        tx = float(target_x.get())
        ty = float(target_y.get())
        tvx = float(target_vx.get())
        tvy = float(target_vy.get())
        # Navigation constant
        N = float(N_entry.get())
        if N <= 0:
            raise ValueError("N must be > 0")
    except ValueError:
        error_win = tk.Toplevel(root)
        tk.Label(error_win, text="Please enter valid numeric values (N > 0).").pack(padx=10, pady=10)
        return

    m_pos = np.array([mx, my], dtype=float)
    t_pos = np.array([tx, ty], dtype=float)
    t_vel = np.array([tvx, tvy], dtype=float)

    root.destroy()  # close UI before opening pygame window
    run_pygame_simulation(m_pos, t_pos, t_vel, N, V_m)

# ------------------ Tkinter UI ------------------
root = tk.Tk()
root.title("Proportional Navigation Inputs")

frame = ttk.Frame(root, padding=12)
frame.grid()

# Missile inputs
ttk.Label(frame, text="Missile X0:").grid(row=0, column=0, sticky="w")
missile_x = ttk.Entry(frame); missile_x.insert(0, "0"); missile_x.grid(row=0, column=1)
ttk.Label(frame, text="Missile Y0:").grid(row=0, column=2, sticky="w")
missile_y = ttk.Entry(frame); missile_y.insert(0, "0"); missile_y.grid(row=0, column=3)
ttk.Label(frame, text="Missile Speed (m/s):").grid(row=1, column=0, sticky="w")
missile_speed = ttk.Entry(frame); missile_speed.insert(0, "100"); missile_speed.grid(row=1, column=1)

# Target inputs
ttk.Label(frame, text="Target X0:").grid(row=2, column=0, sticky="w")
target_x = ttk.Entry(frame); target_x.insert(0, "1000"); target_x.grid(row=2, column=1)
ttk.Label(frame, text="Target Y0:").grid(row=2, column=2, sticky="w")
target_y = ttk.Entry(frame); target_y.insert(0, "500"); target_y.grid(row=2, column=3)
ttk.Label(frame, text="Target Vx:").grid(row=3, column=0, sticky="w")
target_vx = ttk.Entry(frame); target_vx.insert(0, "-20"); target_vx.grid(row=3, column=1)
ttk.Label(frame, text="Target Vy:").grid(row=3, column=2, sticky="w")
target_vy = ttk.Entry(frame); target_vy.insert(0, "0"); target_vy.grid(row=3, column=3)

# Navigation constant
ttk.Label(frame, text="Navigation Constant N:").grid(row=4, column=0, sticky="w")
N_entry = ttk.Entry(frame); N_entry.insert(0, "3"); N_entry.grid(row=4, column=1)

# Run button
ttk.Button(frame, text="Run Simulation", command=run_simulation_from_ui).grid(row=5, column=0, columnspan=4, pady=12)

root.mainloop()
