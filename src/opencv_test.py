import cv2
import cv2.aruco as aruco
import numpy as np
import serial
import time

# --- CONFIGURATION ---
SERIAL_PORT = 'COM3'  # CHECK YOUR ARDUINO PORT (e.g., /dev/ttyUSB0 on Mac/Linux)
BAUD_RATE = 9600
MARKER_ID_TO_TRACK = 0 # Print an ArUco ID 0 to test
MARKER_SIZE = 50       # Size of the printed marker in mm (optional for now)

# --- COORDINATE MAPPING (Calibration) ---
# You must tune these! 
# Camera pixels (0,0 is top left) -> Robot mm (0,0 is robot base)
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
ROBOT_ORIGIN_X = CAMERA_WIDTH // 2  # Assuming robot is centered in camera view
ROBOT_ORIGIN_Y = CAMERA_HEIGHT      # Assuming robot is at the bottom of the view
SCALE_FACTOR = 0.5                  # 1 pixel = 0.5 mm (Estimate this!)

# --- SETUP SERIAL ---
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    time.sleep(2) # Allow Arduino to reset
    print(f"Connected to {SERIAL_PORT}")
except:
    print("WARNING: Arduino not connected. Running in Vision-Only mode.")t
    ser = None

# --- SETUP ARUCO ---
# Use the standard 4x4 dictionary
aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
parameters = aruco.DetectorParameters()
detector = aruco.ArucoDetector(aruco_dict, parameters)

# Start Webcam
cap = cv2.VideoCapture(0)
cap.set(3, CAMERA_WIDTH)
cap.set(4, CAMERA_HEIGHT)

def send_to_arduino(x, y):
    if ser is None: return
    # Format matches Arduino code: <X,Y>
    # Note: We send integers to keep it simple, or floats with .2f
    command = f"<{x:.1f},{y:.1f}>"
    ser.write(command.encode())
    print(f"Sent: {command}")

print("Press 'q' to quit...")

while True:
    ret, frame = cap.read()
    if not ret: break

    # Convert to grayscale
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect markers
    corners, ids, rejected = detector.detectMarkers(gray)

    if ids is not None:
        # Loop through detected markers
        for i, marker_id in enumerate(ids):
            if marker_id == MARKER_ID_TO_TRACK:
                # Get the 4 corners of the marker
                c = corners[i][0]
                
                # Calculate center (centroid) of the marker
                cx = int((c[0][0] + c[1][0] + c[2][0] + c[3][0]) / 4)
                cy = int((c[0][1] + c[1][1] + c[2][1] + c[3][1]) / 4)

                # --- DRAW VISUALS ---
                cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
                aruco.drawDetectedMarkers(frame, corners)

                # --- COORDINATE TRANSFORMATION ---
                # 1. Shift Origin: Move (0,0) from Top-Left to Robot Base Position
                pixel_x = cx - ROBOT_ORIGIN_X
                pixel_y = ROBOT_ORIGIN_Y - cy # Invert Y because camera Y is down, Robot Y is forward
                
                # 2. Scale: Convert Pixels to Millimeters
                real_x = pixel_x * SCALE_FACTOR
                real_y = pixel_y * SCALE_FACTOR

                # 3. Send to Robot
                # Limit speed of sending to avoid flooding Arduino
                send_to_arduino(real_x, real_y)
                
                # Display text on screen
                cv2.putText(frame, f"Tgt: {real_x:.1f}, {real_y:.1f} mm", 
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    # Show the frame
    cv2.imshow('ArUco Tracker', frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
if ser: ser.close()