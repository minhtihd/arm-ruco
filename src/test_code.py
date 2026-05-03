import cv2
import tkinter as tk
from PIL import Image, ImageTk
import serial
import time
import numpy as np
import math

# --- CONFIGURATION ---
CAMERA_INDEX = 0        # Try 0 or 1 if the camera doesn't show up
ARDUINO_PORT = 'COM3'   # CHECK YOUR PORT
BAUD_RATE = 9600
MAX_REACH_RADIUS = 250  # Safety radius in pixels
CENTER_X, CENTER_Y = 320, 480 # Base of robot on screen (Simulated if ID 0 is missing)

# ArUco Configuration
JOINT_MAP = {0: "Elbow (Base)", 1: "Wrist", 2: "Gripper"}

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
        
        # 1. Setup Serial
        self.arduino = None
        try:
            self.arduino = serial.Serial(ARDUINO_PORT, BAUD_RATE, timeout=1)
            time.sleep(2) 
            print(f"✅ Connected to Arduino on {ARDUINO_PORT}")
        except Exception as e:
            print(f"⚠️ WARNING: Arduino not connected ({e}). Running in SIMULATION MODE.")

        # 2. Setup Camera
        self.cap = cv2.VideoCapture(CAMERA_INDEX)
        # Set resolution to match the canvas (standard VGA) for performance
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        if not self.cap.isOpened():
            print("❌ Error: Could not open camera. Check CAMERA_INDEX.")

        # 3. Setup ArUco Detector
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
        
        # 4. GUI Layout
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
        
        # ArUco Stats Label
        self.lbl_aruco = tk.Label(self.controls_frame, text="Vision: Waiting...", font=("Courier", 9), justify=tk.LEFT)
        self.lbl_aruco.pack(pady=10)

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
        
        # Save click for visualization
        self.last_click_point = (x_pixel, y_pixel)

        if dist_px > MAX_REACH_RADIUS:
            self.lbl_status.config(text="⚠️ OUT OF RANGE", fg="red")
            return 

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

    def get_pixel_data(self, target_id, corners, ids):
        """Helper from the second script"""
        if ids is not None:
            for i, m_id in enumerate(ids):
                if m_id[0] == target_id:
                    center = np.mean(corners[i][0], axis=0)
                    c = corners[i][0]
                    side_px = np.linalg.norm(c[0] - c[1])
                    return center, side_px
        return None, None

    def process_aruco(self, frame):
        """Runs the vision logic from the second script and draws on the frame"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        
        aruco_text_lines = []

        if ids is not None:
            # Draw standard markers
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            # Get Joint Data
            p0_center, p0_size = self.get_pixel_data(0, corners, ids) # Elbow/Base
            p1_center, p1_size = self.get_pixel_data(1, corners, ids) # Wrist
            p2_center, p2_size = self.get_pixel_data(2, corners, ids) # Gripper

            # Draw Skeleton
            if p0_center is not None and p1_center is not None:
                cv2.line(frame, p0_center.astype(int), p1_center.astype(int), (255, 0, 0), 4) # Blue Link
                dist = np.linalg.norm(p1_center - p0_center)
                aruco_text_lines.append(f"Elbow-Wrist: {dist:.0f}px")

            if p1_center is not None and p2_center is not None:
                cv2.line(frame, p1_center.astype(int), p2_center.astype(int), (0, 255, 255), 4) # Yellow Link
                dist = np.linalg.norm(p2_center - p1_center)
                aruco_text_lines.append(f"Wrist-Grip: {dist:.0f}px")
            
            # If we have the Base Marker (ID 0), update the CENTER_X/Y dynamically?
            # Uncomment below if you want the "Safe Zone" to move with the robot base
            if p0_center is not None:
                global CENTER_X, CENTER_Y
                CENTER_X, CENTER_Y = int(p0_center[0]), int(p0_center[1])

        else:
            aruco_text_lines.append("No Markers Detected")

        # Update Side Panel with Vision Data
        self.lbl_aruco.config(text="\n".join(aruco_text_lines))
        
        return frame

    def update_video(self):
        ret, frame = self.cap.read()
        if ret:
            # 1. ARUCO PROCESSING (The Merge)
            frame = self.process_aruco(frame)

            # 2. GUI VISUALIZATION (Safety & Targets)
            # Draw Safe Zone
            cv2.circle(frame, (CENTER_X, CENTER_Y), MAX_REACH_RADIUS, (0, 255, 0), 2)
            cv2.circle(frame, (CENTER_X, CENTER_Y), 5, (255, 0, 0), -1) 
            cv2.putText(frame, "BASE", (CENTER_X-20, CENTER_Y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,0,0), 1)

            # Draw Target Click
            if self.last_click_point:
                px, py = self.last_click_point
                dist = np.sqrt((px - CENTER_X)**2 + (py - CENTER_Y)**2)
                color = (0, 255, 0) if dist <= MAX_REACH_RADIUS else (0, 0, 255)
                cv2.drawMarker(frame, (px, py), color, markerType=cv2.MARKER_CROSS, markerSize=20, thickness=2)

            # 3. Convert to Tkinter Image
            cv_img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(cv_img)
            imgtk = ImageTk.PhotoImage(image=img)
            
            self.canvas.create_image(0, 0, anchor=tk.NW, image=imgtk)
            self.canvas.image = imgtk 
        
        self.window.after(15, self.update_video)

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotArmGUI(root, "Augmented Robot Controller")
    root.mainloop()