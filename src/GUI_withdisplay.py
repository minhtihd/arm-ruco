import cv2
import tkinter as tk
from PIL import Image, ImageTk
import serial
import time
import numpy as np
import math

# --- CONFIGURATION ---
CAMERA_INDEX = 0        
ARDUINO_PORT = 'COM13'   
BAUD_RATE = 9600
MAX_REACH_RADIUS = 115  # Safety radius in pixels
CENTER_X, CENTER_Y = 320, 480 # Default Base (Updates if ID 0 is found)

# --- ARUCO CONFIGURATION ---
JOINT_MAP = {0: "Elbow (Base)", 1: "Wrist", 2: "Gripper"}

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
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        # 3. Setup ArUco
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

        # Labels & Controls
        self.lbl_status = tk.Label(self.controls_frame, text="Status: Ready", font=("Arial", 12), fg="blue")
        self.lbl_status.pack(pady=20)
        self.lbl_coords = tk.Label(self.controls_frame, text="Target: (0, 0)", font=("Courier", 10))
        self.lbl_coords.pack(pady=5)
        
        # Simple text status for side panel
        self.lbl_vision = tk.Label(self.controls_frame, text="Vision: Init...", font=("Courier", 9), justify=tk.LEFT)
        self.lbl_vision.pack(pady=10)

        # Buttons
        tk.Label(self.controls_frame, text="Manual Base Control").pack(pady=(20, 5))
        btn_row = tk.Frame(self.controls_frame)
        btn_row.pack()
        tk.Button(btn_row, text="<< Left", command=lambda: self.send_command("BASE_LEFT"), width=10).pack(side=tk.LEFT, padx=5)
        tk.Button(btn_row, text="Right >>", command=lambda: self.send_command("BASE_RIGHT"), width=10).pack(side=tk.LEFT, padx=5)

        self.claw_state = False 
        self.btn_claw = tk.Button(self.controls_frame, text="GRAB", command=self.toggle_claw, bg="red", fg="white", font=("Arial", 14, "bold"), height=2)
        self.btn_claw.pack(pady=40, fill=tk.X)

        self.target_x_mm = 100 
        self.target_y_mm = 0
        self.last_click_point = None 
        
        # Data storage for Dashboard
        self.poses_px = {} 
        self.link_distances = {}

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
            self.send_command("<C,1>") 
        else:
            self.btn_claw.config(text="GRAB", bg="red")
            self.send_command("<C,0>") 

    def handle_click(self, event):
        x_pixel, y_pixel = event.x, event.y
        
        # Safety Check
        dist_px = np.sqrt((x_pixel - CENTER_X)**2 + (y_pixel - CENTER_Y)**2)
        self.last_click_point = (x_pixel, y_pixel)

        if dist_px > MAX_REACH_RADIUS:
            self.lbl_status.config(text="⚠️ OUT OF RANGE", fg="red")
            return 

        # Pixel to Millimeter Mapping
        real_x_reach = self.map_value(y_pixel, 480, 230, 80, 200) 
        real_y_lateral = self.map_value(x_pixel, 0, 640, -150, 150)

        self.lbl_coords.config(text=f"Target: {real_x_reach:.1f}mm, {real_y_lateral:.1f}mm")
        self.lbl_status.config(text="Moving...", fg="green")
        
        cmd = f"<M,{real_x_reach:.1f},{real_y_lateral:.1f}>"
        self.send_command(cmd)

    def get_pixel_data(self, target_id, corners, ids):
        if ids is not None:
            for i, m_id in enumerate(ids):
                if m_id[0] == target_id:
                    center = np.mean(corners[i][0], axis=0)
                    c = corners[i][0]
                    side_px = np.linalg.norm(c[0] - c[1]) # Size proxy
                    return center, side_px
        return None, None

    def process_vision(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        
        # Reset Data
        self.poses_px = {}
        self.link_distances = {}
        
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            
            p0, s0 = self.get_pixel_data(0, corners, ids) # Base
            p1, s1 = self.get_pixel_data(1, corners, ids) # Wrist
            p2, s2 = self.get_pixel_data(2, corners, ids) # Gripper
            
            # Update Base Center if found
            if p0 is not None:
                global CENTER_X, CENTER_Y
                CENTER_X, CENTER_Y = int(p0[0]), int(p0[1])

            # Calculate Relatives (Dashboard Data)
            if p0 is not None and p1 is not None:
                diff_01 = p1 - p0
                self.poses_px["Wrist (ID 1)"] = (diff_01[0], diff_01[1], s1)
                self.link_distances["Elbow-Wrist"] = np.linalg.norm(diff_01)
                
                # Draw Blue Line
                cv2.line(frame, p0.astype(int), p1.astype(int), (255, 0, 0), 3) 

                if p2 is not None:
                    diff_02 = p2 - p0
                    self.poses_px["Gripper (ID 2)"] = (diff_02[0], diff_02[1], s2)
                    
                    diff_12 = p2 - p1
                    self.link_distances["Wrist-Gripper"] = np.linalg.norm(diff_12)
                    
                    # Draw Yellow Line
                    cv2.line(frame, p1.astype(int), p2.astype(int), (0, 255, 255), 3)

        return frame

    def draw_overlays(self, frame):
        h, w, _ = frame.shape
        
        # --- 1. CONTROL HUD (Semi-Circle & Axes) ---
        # Draw the Green Safety Arc
        cv2.ellipse(frame, (CENTER_X, CENTER_Y), (MAX_REACH_RADIUS, MAX_REACH_RADIUS), 
                    0, 270, 90, (0, 255, 0), 2)
        
        # --- DRAW X-AXIS (Reach / Forward) ---
        # Purple Arrow pointing Up (Forward)
        arrow_tip_y = CENTER_Y - MAX_REACH_RADIUS + 20
        cv2.arrowedLine(frame, (CENTER_X, CENTER_Y), (CENTER_X, arrow_tip_y), (255, 0, 255), 2)
        
        # Labels for X limits
        # "80" near the base (Minimum reach)
        cv2.putText(frame, "80", (CENTER_X + 10, CENTER_Y - 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        # "200" near the tip (Maximum reach)
        cv2.putText(frame, "200", (CENTER_X + 10, arrow_tip_y), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        # Axis Name
        cv2.putText(frame, "X (Depth)", (CENTER_X + 10, arrow_tip_y - 15), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)

        # --- DRAW Y-AXIS (Lateral / Side-to-Side) ---
        # Cyan Line from Left to Right
        left_limit_x = CENTER_X - MAX_REACH_RADIUS + 20
        right_limit_x = CENTER_X + MAX_REACH_RADIUS - 20
        
        # Draw left side line
        cv2.line(frame, (CENTER_X, CENTER_Y), (left_limit_x, CENTER_Y), (255, 255, 0), 1)
        # Draw right side arrow
        cv2.arrowedLine(frame, (CENTER_X, CENTER_Y), (right_limit_x, CENTER_Y), (255, 255, 0), 2)
        
        # Labels for Y limits
        # "-150" on the far Left
        cv2.putText(frame, "-150", (left_limit_x, CENTER_Y + 20), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        # "150" on the far Right
        cv2.putText(frame, "150", (right_limit_x - 30, CENTER_Y + 20), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        # Axis Name
        cv2.putText(frame, "Y", (right_limit_x + 5, CENTER_Y + 5), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

        # Base Dot
        cv2.circle(frame, (CENTER_X, CENTER_Y), 5, (255, 0, 0), -1) 

        # --- 2. DASHBOARD & TARGET CLICK (Kept Same) ---
        # (Copy the rest of your dashboard/click logic here)
        # ...
        
        box_w = 200 
        start_x = w - box_w - 5
        cv2.rectangle(frame, (start_x, 5), (w - 5, 200), (0, 0, 0), -1)
        cv2.putText(frame, "REL POS (X,Y) px", (start_x + 5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        y_off = 50
        # Print Coordinates relative to Base
        for name in ["Wrist (ID 1)", "Gripper (ID 2)"]:
            pos = self.poses_px.get(name)
            if pos:
                # Format: (X, Y)
                pos_txt = f"({int(pos[0])}, {int(pos[1])})"
                color = (255, 200, 0) # Orange
            else:
                pos_txt = "LOST"
                color = (0, 0, 255) # Red
                
            cv2.putText(frame, f"{name}:", (start_x + 5, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
            cv2.putText(frame, pos_txt, (start_x + 5, y_off + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            y_off += 35
        
        y_off += 10
        # Print Distances (Link Lengths)
        for link in ["Elbow-Wrist", "Wrist-Gripper"]:
            dist = self.link_distances.get(link)
            dist_txt = f"{link}: {dist:.0f}" if dist else f"{link}: --"
            cv2.putText(frame, dist_txt, (start_x + 5, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            y_off += 20


        # Simple Dashboard Box
        box_w = 200 
        start_x = w - box_w - 5
        cv2.rectangle(frame, (start_x, 5), (w - 5, 200), (0, 0, 0), -1)
        cv2.putText(frame, "REL POS", (start_x + 5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        y_off = 50
        for name in ["Wrist (ID 1)", "Gripper (ID 2)"]:
            pos = self.poses_px.get(name)
            if pos:
                pos_txt = f"({int(pos[0])}, {int(pos[1])})"
                color = (255, 200, 0)
            else:
                pos_txt = "LOST"
                color = (0, 0, 255)
            cv2.putText(frame, f"{name}:", (start_x + 5, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
            cv2.putText(frame, pos_txt, (start_x + 5, y_off + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            y_off += 35

        if self.last_click_point:
            px, py = self.last_click_point
            dist = np.sqrt((px - CENTER_X)**2 + (py - CENTER_Y)**2)
            is_safe = (dist <= MAX_REACH_RADIUS) and (py < CENTER_Y)
            color = (0, 255, 0) if is_safe else (0, 0, 255)
            cv2.drawMarker(frame, (px, py), color, markerType=cv2.MARKER_CROSS, markerSize=15, thickness=2)

        return frame

    def update_video(self):
        ret, frame = self.cap.read()
        if ret:
            # 1. Vision Logic (Update positions)
            frame = self.process_vision(frame)

            # 2. Drawing Logic (HUD + Dashboard)
            frame = self.draw_overlays(frame)

            # 3. Render
            cv_img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(cv_img)
            imgtk = ImageTk.PhotoImage(image=img)
            self.canvas.create_image(0, 0, anchor=tk.NW, image=imgtk)
            self.canvas.image = imgtk 
        
        self.window.after(15, self.update_video)

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotArmGUI(root, "Robot Dashboard & Control")
    root.mainloop()