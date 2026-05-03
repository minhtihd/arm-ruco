import cv2
import tkinter as tk
from PIL import Image, ImageTk
import serial
import time
import numpy as np
import math

# --- CONFIG ---
CAMERA_INDEX = 0        
ARDUINO_PORT = 'COM13'   
BAUD_RATE = 9600

# PID
KP, KI, KD = 0.1, 0.0, 0.05
DEADBAND = 3.0

class PIDController:
    # (Same PID Code as before - No changes needed)
    def __init__(self, kp, ki, kd, output_limits=(0, 180)):
        self.kp = kp; self.ki = ki; self.kd = kd
        self.output_limits = output_limits
        self.prev_error = 0; self.integral = 0; self.last_time = time.time()

    def get_shortest_angle(self, target, current):
        return (target - current + 180) % 360 - 180

    def update(self, setpoint, measured_value, current_output):
        now = time.time(); dt = now - self.last_time if (now - self.last_time) > 0 else 1e-3
        error = self.get_shortest_angle(setpoint, measured_value)
        
        if abs(error) < DEADBAND:
            self.prev_error = error; self.integral = 0
            return None, error 
        
        self.integral += error * dt
        output_change = (self.kp * error) + (self.ki * self.integral) + (self.kd * (error - self.prev_error) / dt)
        new_output = max(self.output_limits[0], min(self.output_limits[1], current_output + output_change))
        
        self.prev_error = error; self.last_time = now
        return new_output, error

class RobotArmGUI:
    def __init__(self, window, window_title):
        self.window = window
        self.window.title(window_title)
        
        try:
            self.arduino = serial.Serial(ARDUINO_PORT, BAUD_RATE, timeout=0.05)
            time.sleep(2)
            print("✅ Arduino Connected")
        except:
            self.arduino = None
            print("⚠️ Simulation Mode")

        self.cap = cv2.VideoCapture(CAMERA_INDEX)
        
        # ArUco
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
        
        # Logic
        self.pid = PIDController(KP, KI, KD)
        self.target_angle = None
        self.current_servo_angle = 90.0
        self.base_center = (320, 240)
        self.active_tracking = False
        
        # Auto-Dip Logic
        self.locked_start_time = None
        self.pickup_in_progress = False

        self.setup_ui()
        self.update_video()

    def setup_ui(self):
        # Frame: Video (Left)
        self.video_frame = tk.Frame(self.window)
        self.video_frame.pack(side=tk.LEFT, padx=10, pady=10)
        self.canvas = tk.Canvas(self.video_frame, width=640, height=480, bg="black")
        self.canvas.pack()
        self.canvas.bind("<Button-1>", self.handle_click)

        # Frame: Controls (Right)
        self.controls_frame = tk.Frame(self.window, bg="#f0f0f0", width=250)
        self.controls_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # 1. Status
        self.lbl_status = tk.Label(self.controls_frame, text="IDLE", font=("Arial", 16, "bold"), fg="gray", bg="#f0f0f0")
        self.lbl_status.pack(pady=15)

        # 2. Main Action Buttons
        self.btn_claw = tk.Button(self.controls_frame, text="GRAB / RELEASE", command=self.toggle_claw, bg="#333", fg="white", height=2)
        self.btn_claw.pack(fill=tk.X, pady=5)
        self.claw_state = False
        
        # 3. Manual Sliders
        tk.Label(self.controls_frame, text="--- MANUAL OVERRIDE ---", bg="#f0f0f0", font=("Arial", 10, "bold")).pack(pady=10)
        
        self.slider_s = self.create_slider("Shoulder", 'S', 90)
        self.slider_e = self.create_slider("Elbow", 'E', 180) # Default 180
        self.slider_w = self.create_slider("Wrist", 'W', 0)   # Default 0

        # 4. Reset Button (The strict constraint enforcer)
        self.btn_reset = tk.Button(self.controls_frame, text="🔒 RESET TO LOCKED (180/0)", 
                                   command=self.reset_positions, bg="blue", fg="white")
        self.btn_reset.pack(fill=tk.X, pady=20)

    def create_slider(self, label, cmd_char, default):
        frame = tk.Frame(self.controls_frame, bg="#f0f0f0")
        frame.pack(fill=tk.X, pady=2)
        tk.Label(frame, text=label, bg="#f0f0f0", width=8, anchor="w").pack(side=tk.LEFT)
        
        # Command wrapper to send data when slider moves
        def on_change(val):
            self.send_command(cmd_char, val)
            
        scale = tk.Scale(frame, from_=0, to=180, orient=tk.HORIZONTAL, command=on_change, showvalue=0)
        scale.set(default)
        scale.pack(side=tk.RIGHT, expand=True, fill=tk.X)
        
        # Value Label
        val_lbl = tk.Label(frame, text=str(default), bg="#f0f0f0", width=3)
        val_lbl.pack(side=tk.RIGHT)
        
        # Update label when slider moves
        scale.config(command=lambda v: [on_change(v), val_lbl.config(text=v)])
        
        return scale

    def reset_positions(self):
        # Force the sliders back to your strict requirements
        self.slider_s.set(90)
        self.slider_e.set(180) # Force Elbow 180
        self.slider_w.set(0)   # Force Wrist 0
        # The sliders automatically send the command when set() is called

    def send_command(self, cmd_type, val):
        if self.arduino:
            # Format: <S,90>
            cmd_str = f"<{cmd_type},{int(val)}>\n"
            self.arduino.write(cmd_str.encode())

    def toggle_claw(self):
        self.claw_state = not self.claw_state
        if self.claw_state:
            self.btn_claw.config(text="RELEASE", bg="green")
            self.send_command("C", 1)  # Sends <C,1> -> Arduino writes 160
        else:
            self.btn_claw.config(text="GRAB", bg="red")
            self.send_command("C", 0)  # Sends <C,0> -> Arduino writes 30

    def get_angle(self, origin, target):
        return math.degrees(math.atan2(origin[1] - target[1], target[0] - origin[0]))

    def handle_click(self, event):
        self.target_angle = self.get_angle(self.base_center, (event.x, event.y))
        self.active_tracking = True
        self.lbl_status.config(text="TRACKING...", fg="orange")

    def process_vision(self, frame):
        # (Copy your existing process_vision logic here)
        # Be sure to include the Base/Gripper detection
        # and the PID Loop we wrote in the previous step.
        # ...
        
        # SIMPLE VISUALIZATION FOR CONTEXT
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        
        gripper_pos = None
        
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for i, m_id in enumerate(ids):
                c = corners[i][0]
                cx, cy = int(np.mean(c[:, 0])), int(np.mean(c[:, 1]))
                if m_id[0] == 0: self.base_center = (cx, cy)
                elif m_id[0] == 2: gripper_pos = (cx, cy)

        if self.active_tracking and gripper_pos:
            curr_angle = self.get_angle(self.base_center, gripper_pos)
            res, err = self.pid.update(self.target_angle, curr_angle, self.current_servo_angle)
            
            if res is not None:
                self.current_servo_angle = res
                self.send_command("A", res)
                self.lbl_status.config(text=f"ERR: {err:.1f}", fg="orange")
            else:
                self.lbl_status.config(text="LOCKED", fg="green")
                # Add your Auto-Dip Logic Here if desired

        if self.target_angle is not None:
             # Draw red target line
             pass 

        return frame

    def update_video(self):
        ret, frame = self.cap.read()
        if ret:
            frame = self.process_vision(frame)
            cv_img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(cv_img)
            imgtk = ImageTk.PhotoImage(image=img)
            self.canvas.create_image(0, 0, anchor=tk.NW, image=imgtk)
            self.canvas.image = imgtk 
        self.window.after(15, self.update_video)

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotArmGUI(root, "MEArm Visual Control")
    root.mainloop()