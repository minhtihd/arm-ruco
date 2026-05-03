import cv2
import tkinter as tk
from PIL import Image, ImageTk
import serial
import time
import numpy as np

# --- CONFIGURATION ---
CAMERA_INDEX = 0        # Try 0 or 1 if the camera doesn't show up
ARDUINO_PORT = 'COM3'   # CHECK YOUR PORT (e.g., COM3, /dev/ttyUSB0)
BAUD_RATE = 9600
MAX_REACH_RADIUS = 250  # Safety radius in pixels
CENTER_X, CENTER_Y = 320, 480 # Base of robot on screen

class PIDController:
    def __init__(self, kp, ki, kd, output_limits=(None, None)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_out, self.max_out = output_limits
        self.prev_error = 0
        self.integral = 0
        self.last_time = time.time()
    
    def compute(self, setpoint, measured_value):
        current_time = time.time()
        dt = current_time - self.last_time
        if dt <= 0: return 0 

        error = setpoint - measured_value
        P = self.kp * error
        self.integral += error * dt
        
        # Anti-windup
        if self.min_out and self.max_out:
             if self.integral > self.max_out: self.integral = self.max_out
             elif self.integral < self.min_out: self.integral = self.min_out
        I = self.ki * self.integral

        derivative = (error - self.prev_error) / dt
        D = self.kd * derivative
        
        self.prev_error = error
        self.last_time = current_time
        return P + I + D

class RobotArmGUI:
    def __init__(self, window, window_title):
        self.window = window
        self.window.title(window_title)
        
        # 1. Setup Serial (With error handling so GUI doesn't crash)
        self.arduino = None
        try:
            self.arduino = serial.Serial(ARDUINO_PORT, BAUD_RATE, timeout=1)
            time.sleep(2) 
            print(f"✅ Connected to Arduino on {ARDUINO_PORT}")
        except Exception as e:
            print(f"⚠️ WARNING: Arduino not connected ({e}). Running in SIMULATION MODE.")

        # 2. Setup Camera
        self.cap = cv2.VideoCapture(CAMERA_INDEX)
        if not self.cap.isOpened():
            print("❌ Error: Could not open camera. Check CAMERA_INDEX.")
        
        # 3. GUI Layout
        self.video_frame = tk.Frame(window)
        self.video_frame.pack(side=tk.LEFT, padx=10, pady=10)
        
        self.canvas = tk.Canvas(self.video_frame, width=640, height=480, bg="black")
        self.canvas.pack()
        self.canvas.bind("<Button-1>", self.handle_click)

        self.controls_frame = tk.Frame(window, bg="#f0f0f0")
        self.controls_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=10, pady=10)

        # Labels
        self.lbl_status = tk.Label(self.controls_frame, text="Status: Ready", font=("Arial", 12), fg="blue")
        self.lbl_status.pack(pady=20)
        self.lbl_coords = tk.Label(self.controls_frame, text="Target: (0, 0)", font=("Courier", 10))
        self.lbl_coords.pack(pady=5)

        # Manual Rotation
        tk.Label(self.controls_frame, text="Manual Base Control").pack(pady=(20, 5))
        btn_row = tk.Frame(self.controls_frame)
        btn_row.pack()
        tk.Button(btn_row, text="<< Left", command=lambda: self.send_command("BASE_LEFT"), width=10).pack(side=tk.LEFT, padx=5)
        tk.Button(btn_row, text="Right >>", command=lambda: self.send_command("BASE_RIGHT"), width=10).pack(side=tk.LEFT, padx=5)

        # Claw Button
        self.claw_state = False 
        self.btn_claw = tk.Button(self.controls_frame, text="GRAB", command=self.toggle_claw, bg="red", fg="white", font=("Arial", 14, "bold"), height=2)
        self.btn_claw.pack(pady=40, fill=tk.X)

        # PID Controllers (X and Y axis)
        self.pid_x = PIDController(kp=0.1, ki=0.01, kd=0.05)
        self.pid_y = PIDController(kp=0.1, ki=0.01, kd=0.05)
        
        # State Variables
        self.target_x_mm = 100 
        self.target_y_mm = 0
        self.current_cmd_x = 100
        self.current_cmd_y = 0
        
        # NEW: Store the last click location
        self.last_click_point = None 

        # Start Loop
        self.update_video()

    def map_value(self, x, in_min, in_max, out_min, out_max):
        return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

    def send_command(self, command_str):
        print(f"Sending: {command_str}")
        if self.arduino:
            try:
                self.arduino.write((command_str + '\n').encode())
            except Exception as e:
                print(f"Serial Error: {e}")

    def toggle_claw(self):
        self.claw_state = not self.claw_state
        if self.claw_state:
            self.btn_claw.config(text="RELEASE", bg="green")
            self.send_command("<C,1>") # Close
        else:
            self.btn_claw.config(text="GRAB", bg="red")
            self.send_command("<C,0>") # Open

    def handle_click(self, event):
        x_pixel, y_pixel = event.x, event.y
        
        # 1. Safety Check
        dist_px = np.sqrt((x_pixel - CENTER_X)**2 + (y_pixel - CENTER_Y)**2)
        
        # NEW: Save the click point regardless of safety (we will color it Red or Green later)
        self.last_click_point = (x_pixel, y_pixel)

        if dist_px > MAX_REACH_RADIUS:
            self.lbl_status.config(text="⚠️ OUT OF RANGE", fg="red")
            return # Stop here, don't move robot

        # 2. Pixel to Millimeter Mapping
        real_x_reach = self.map_value(y_pixel, 480, 230, 80, 200) 
        real_y_lateral = self.map_value(x_pixel, 0, 640, -150, 150)

        # Update Targets
        self.target_x_mm = real_x_reach
        self.target_y_mm = real_y_lateral

        self.lbl_coords.config(text=f"Target: {real_x_reach:.1f}mm, {real_y_lateral:.1f}mm")
        self.lbl_status.config(text="Moving...", fg="green")
        
        cmd = f"<M,{real_x_reach:.1f},{real_y_lateral:.1f}>"
        self.send_command(cmd)

    def update_video(self):
        ret, frame = self.cap.read()
        if ret:
            # 1. VISUALIZATION
            # Draw Safe Zone
            cv2.circle(frame, (CENTER_X, CENTER_Y), MAX_REACH_RADIUS, (0, 255, 0), 2)
            cv2.circle(frame, (CENTER_X, CENTER_Y), 5, (255, 0, 0), -1) 
            cv2.putText(frame, "Base", (CENTER_X-20, CENTER_Y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,0,0), 1)

            # --- NEW: Draw the Target Click ---
            if self.last_click_point:
                px, py = self.last_click_point
                
                # Check distance again just to decide Color (Green = Good, Red = Bad)
                dist = np.sqrt((px - CENTER_X)**2 + (py - CENTER_Y)**2)
                color = (0, 255, 0) if dist <= MAX_REACH_RADIUS else (0, 0, 255)
                
                # Draw an 'X' or Crosshair
                cv2.drawMarker(frame, (px, py), color, markerType=cv2.MARKER_CROSS, markerSize=20, thickness=2)
                # Optional: Draw a small circle
                cv2.circle(frame, (px, py), 5, color, 2)
            # ----------------------------------

            # 2. Convert to Tkinter Image
            cv_img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(cv_img)
            imgtk = ImageTk.PhotoImage(image=img)
            
            self.canvas.create_image(0, 0, anchor=tk.NW, image=imgtk)
            self.canvas.image = imgtk 
        
        self.window.after(15, self.update_video)

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotArmGUI(root, "Gemini Robot Commander")
    root.mainloop()