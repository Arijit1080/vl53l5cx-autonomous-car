import time
import numpy as np
import lgpio
import signal
import matplotlib.pyplot as plt
from vl53l5cx_ctypes import VL53L5CX

# ---------------- CONFIGURATION ----------------
LPN_PIN = 23
IN1, IN2, IN3, IN4 = 17, 27, 22, 24
ENA, ENB = 18, 19

# --- THRESHOLDS (mm) ---
THRESHOLD_NEAR = 150   # Bottom rows (Ground objects)
THRESHOLD_FAR  = 300   # Top rows (Walls/Far objects)
MAX_DIST       = 2000

# --- SPEEDS ---
DRIVE_SPEED = 80
TURN_SPEED  = 80
LOOP_HZ     = 20

# --- SWERVE PHASE DURATIONS (seconds) ---
# Adjust these to tune the "S" shape
P1_DURATION = 0.50  # Phase 1: Pivot turn away
P2_DURATION = 1.00  # Phase 2: Drive diagonal
P3_DURATION = 0.70  # Phase 3: Pivot turn back
P4_DURATION = 1.20  # Phase 4: Re-align forward

# ---------------- INITIALIZATION ----------------
running = True
h = lgpio.gpiochip_open(0)

def signal_handler(sig, frame):
    global running
    running = False
    print("\n[!] Shutting down safely...")

signal.signal(signal.SIGINT, signal_handler)

for pin in [IN1, IN2, IN3, IN4, ENA, ENB, LPN_PIN]:
    lgpio.gpio_claim_output(h, pin)

lgpio.gpio_write(h, LPN_PIN, 1)
time.sleep(0.1)

# --- MATPLOTLIB SETUP ---
plt.ion() # Interactive mode on
fig, ax = plt.subplots(figsize=(6, 5))
heatmap = ax.imshow(np.zeros((8, 8)), cmap='RdYlGn', vmin=0, vmax=800, interpolation='gaussian')
plt.colorbar(heatmap, label="Distance (mm)")
plt.title("VL53L5CX 8x8 Live Heatmap")
ax.axis('off')

vl53 = VL53L5CX()
vl53.set_resolution(64)              
vl53.set_ranging_frequency_hz(15)    
vl53.start_ranging()

# ---------------- MOTOR FUNCTIONS ----------------
def set_motors(l_speed, r_speed, d1, d2, d3, d4):
    lgpio.tx_pwm(h, ENA, 1000, int(l_speed))
    lgpio.tx_pwm(h, ENB, 1000, int(r_speed))
    lgpio.gpio_write(h, IN1, d1)
    lgpio.gpio_write(h, IN2, d2)
    lgpio.gpio_write(h, IN3, d3)
    lgpio.gpio_write(h, IN4, d4)

def forward():  set_motors(DRIVE_SPEED, DRIVE_SPEED, 1, 0, 1, 0)
def backward(): set_motors(DRIVE_SPEED, DRIVE_SPEED, 0, 1, 0, 1)
def left():     set_motors(TURN_SPEED, TURN_SPEED, 0, 1, 1, 0)
def right():    set_motors(TURN_SPEED, TURN_SPEED, 1, 0, 0, 1)
def stop():     set_motors(0, 0, 0, 0, 0, 0)

# ---------------- UI DASHBOARD ----------------
def display_ui(matrix, mode, status, swerve_info=""):
    print("\033[H", end="")
    print("==============================================")
    print("      S-CURVE SWERVE NAVIGATION SYSTEM        ")
    print("==============================================")
    
    for row in matrix:
        line = "  "
        for val in row:
            if val < THRESHOLD_NEAR: color = "\033[91m"
            elif val < THRESHOLD_FAR: color = "\033[93m"
            else: color = "\033[92m"
            line += f"{color}{int(val):4}\033[0m "
        print(line)
    
    print("==============================================")
    print(f" MODE:   {mode:<20}")
    print(f" STATUS: {status:<35}")
    if swerve_info:
        print(f" SWERVE: {swerve_info:<35}")
    else:
        print(f" {' '*43}")
    print("==============================================")
    print(" (Press Ctrl+C to stop and shutdown) ")

# ---------------- MAIN CONTROL LOOP ----------------
state_expiry = 0
avoidance_start_time = 0
current_mode = "IDLE"
status_msg = "Initializing..."
last_matrix = np.zeros((8, 8))

# Swerve State Variables
swerve_state = 0 # 0: Cruise, 1: Turn Away, 2: Diagonal, 3: Turn Back, 4: Re-align
swerve_dir = "" # "LEFT" or "RIGHT"
swerve_timer = 0

print("\033[2J\033[H", end="")

try:
    while running:
        now = time.time()
        
        if vl53.data_ready():
            data = vl53.get_data()
            z = np.array(data.distance_mm).reshape((8, 8))
            z[z <= 0] = MAX_DIST
            z = np.rot90(z, k=1) 
            last_matrix = z.copy()

            # Perception zones
            min_far_dist  = np.min(z[0:3, 0:8])  
            min_near_dist = np.min(z[5:8, 0:8])  
            left_side_avg  = np.mean(z[:, 0:3])
            right_side_avg = np.mean(z[:, 5:8])

            # 1. OBSTACLE TRIGGERS
            is_ground_blocked = min_near_dist < THRESHOLD_NEAR
            is_path_blocked   = min_far_dist < THRESHOLD_FAR

            # 2. EMERGENCY ESCAPE (If swerve fails or object is too close)
            if (is_ground_blocked or min_far_dist < 100) and swerve_state == 0:
                if avoidance_start_time == 0: avoidance_start_time = now
                if (now - avoidance_start_time) > 2.0:
                    status_msg = "TRAP DETECTED! ESCAPING..."
                    backward()
                    time.sleep(0.3)
                    stop()
                    time.sleep(0.1)
                    if left_side_avg > right_side_avg: left()
                    else: right()
                    state_expiry = now + 2.5
                    current_mode = "ESCAPING"
                    avoidance_start_time = 0
                    continue

            # 3. SWERVE STATE MACHINE
            if swerve_state == 0:
                # CRUISING MODE
                if is_path_blocked or is_ground_blocked:
                    # Forced Left-Handed Swerve (P1 Left, P3 Right)
                    swerve_dir = "LEFT"
                    swerve_state = 1
                    swerve_timer = now
                    current_mode = "SWERVING"
                    status_msg = "S-CURVE INITIATED (LEFT)"
                else:
                    forward()
                    current_mode = "CRUISING"
                    status_msg = "PATH CLEAR - MOVING FORWARD"
                    avoidance_start_time = 0

            elif swerve_state == 1:
                # PHASE 1: Pivot Turn Away
                if (now - swerve_timer) < P1_DURATION:
                    if swerve_dir == "LEFT": left()
                    else: right()
                else:
                    swerve_state = 2
                    swerve_timer = now

            elif swerve_state == 2:
                # PHASE 2: Drive Diagonal
                if (now - swerve_timer) < P2_DURATION:
                    forward()
                else:
                    swerve_state = 3
                    swerve_timer = now

            elif swerve_state == 3:
                # PHASE 3: Pivot Turn Back
                if (now - swerve_timer) < P3_DURATION:
                    if swerve_dir == "LEFT": right() # Turn opposite
                    else: left()
                else:
                    swerve_state = 4
                    swerve_timer = now

            elif swerve_state == 4:
                # PHASE 4: Re-align Forward
                if (now - swerve_timer) < P4_DURATION:
                    forward()
                else:
                    # Swerve Complete!
                    swerve_state = 0
                    stop()
                    time.sleep(0.05)
            
            # 4. Handle Escape Timer (from ESCAPING mode)
            if now < state_expiry:
                continue

            # 5. Display Dashboard
            s_info = f"Phase {swerve_state}: {swerve_dir}" if swerve_state > 0 else ""
            # 6. Update Display
            display_ui(last_matrix, current_mode, status_msg, s_info)
            
            # 7. Update Matplotlib Plot
            heatmap.set_data(last_matrix)
            plt.draw()
            plt.pause(0.001) # Small pause to allow GUI to refresh

        time.sleep(1 / LOOP_HZ)

except Exception as e:
    print(f"An error occurred: {e}")

finally:
    stop()
    vl53.stop_ranging()
    lgpio.gpiochip_close(h)
