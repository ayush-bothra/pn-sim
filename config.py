# config.py
WIDTH, HEIGHT = 1200, 800
FPS = 60
DT = 1.0 / FPS   # keep this same dt across all runs

# WORLD SCALE (pixels per meter) - tune so trajectories fit in the window
SCALE = 0.12    # 0.12 px per meter => 5000 m ~ 600 px; adjust if needed
SCREEN_MARGIN_X = 50
SCREEN_MARGIN_Y = 50

# Entity params (SI units)
MISSILE_SPEED = 600.0        # m/s (as requested)
TARGET_SPEED = 200.0         # m/s (for case B initial guess)

# Guidance (can vary)
NAVIGATION_CONST = 3.0       # N (you will test 3,4,5)
INTERCEPT_RADIUS = 5.0       # meters (stop criteria)

# Visuals (colors)
BG_COLOR = (18, 18, 18)
MISSILE_COLOR = (255, 100, 100)
TARGET_COLOR = (100, 200, 255)
LOS_COLOR = (200, 200, 80)
VECTOR_COLOR = (180, 180, 180)
TRAIL_COLOR = (255, 160, 160)
FONT_COLOR = (220, 220, 220)
