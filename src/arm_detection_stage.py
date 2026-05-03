import cv2
import numpy as np
import math

# --- CONFIGURATION ---
# In pixel mode, we don't need MARKER_SIZE or CAMERA_HEIGHT in meters.
# 'Z' will be represented by the side-length of the marker in pixels.

# iPhone 12 Calibration (Optional for pure pixels, but kept for consistency)
camera_matrix = np.array([[1580.0, 0, 960.0], [0, 1580.0, 540.0], [0, 0, 1]], dtype=np.float32)
dist_coeffs = np.zeros((5, 1)) 

# Initialize ArUco
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(dictionary, parameters)

JOINT_MAP = {0: "Elbow (Base)", 1: "Wrist", 2: "Gripper"}

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

def get_pixel_data(target_id, corners, ids):
    """Returns the center pixel (x, y) and the average side length in pixels."""
    if ids is not None:
        for i, m_id in enumerate(ids):
            if m_id[0] == target_id:
                # Calculate center point
                center = np.mean(corners[i][0], axis=0)
                
                # Calculate side length (as a proxy for Z/Height)
                # Distance between top-left and top-right corners
                c = corners[i][0]
                side_px = np.linalg.norm(c[0] - c[1])
                
                return center, side_px
    return None, None

while True:
    ret, frame = cap.read()
    if not ret: break

    h, w, _ = frame.shape
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)

    # Storage for display
    pixel_heights = {} # Represented by marker width in pixels
    poses_px = {}      # (x, y) relative to ID 0
    link_distances = {}

    if ids is not None:
        # 1. Get Origin (ID 0)
        p0_center, p0_size = get_pixel_data(0, corners, ids)
        p1_center, p1_size = get_pixel_data(1, corners, ids)
        p2_center, p2_size = get_pixel_data(2, corners, ids)

        # 2. Process Data
        for i, m_id in enumerate(ids):
            name = JOINT_MAP.get(m_id[0], f"ID {m_id[0]}")
            # Calculate individual "height" (size in pixels)
            c = corners[i][0]
            pixel_heights[name] = np.linalg.norm(c[0] - c[1])

        if p0_center is not None:
            # Marker 1 relative to Marker 0
            if p1_center is not None:
                diff_01 = p1_center - p0_center
                # Store as (X, Y, Size)
                poses_px["Wrist (ID 1)"] = (diff_01[0], diff_01[1], p1_size)
                link_distances["Elbow-Wrist"] = np.linalg.norm(diff_01)
                cv2.line(frame, p0_center.astype(int), p1_center.astype(int), (255, 0, 0), 3)

                if p2_center is not None:
                    diff_02 = p2_center - p0_center
                    poses_px["Gripper (ID 2)"] = (diff_02[0], diff_02[1], p2_size)
                    
                    # Distance 1 to 2
                    diff_12 = p2_center - p1_center
                    link_distances["Wrist-Gripper"] = np.linalg.norm(diff_12)
                    cv2.line(frame, p1_center.astype(int), p2_center.astype(int), (0, 255, 255), 3)

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)

    # --- UI: TOP LEFT (PIXEL SIZE / HEIGHT PROXY) ---
    cv2.rectangle(frame, (5, 5), (350, 150), (0, 0, 0), -1)
    cv2.putText(frame, "PX SIZE (Z-Proxy)", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    y_off = 70
    for name in ["Elbow (Base)", "Wrist", "Gripper"]:
        val = pixel_heights.get(name)
        txt = f"{name}: {val:.1f} px" if val is not None else f"{name}: LOST"
        cv2.putText(frame, txt, (15, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if val else (0, 0, 255), 2)
        y_off += 30

    # --- UI: TOP RIGHT (RELATIVE PIXEL COORDINATES) ---
    box_w = 420 
    start_x = w - box_w - 10
    cv2.rectangle(frame, (start_x, 5), (w - 5, 280), (0, 0, 0), -1)
    cv2.putText(frame, "REL POS (X,Y,SIZE) px", (start_x + 10, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    
    y_off = 75
    for name in ["Wrist (ID 1)", "Gripper (ID 2)"]:
        pos = poses_px.get(name)
        if pos:
            # (X relative px, Y relative px, Marker Size px)
            pos_txt = f"({int(pos[0])}, {int(pos[1])}, {int(pos[2])})"
            color = (255, 200, 0)
        else:
            pos_txt = "LOST"
            color = (0, 0, 255)
            
        cv2.putText(frame, f"{name}:", (start_x + 10, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, pos_txt, (start_x + 10, y_off + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        y_off += 65
    
    for link in ["Elbow-Wrist", "Wrist-Gripper"]:
        dist = link_distances.get(link)
        dist_txt = f"{link}: {dist:.1f} px" if dist else f"{link}: LOST"
        cv2.putText(frame, dist_txt, (start_x + 10, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        y_off += 35

    cv2.imshow('Robot Pixel Analysis', frame)
    if cv2.waitKey(1) & 0xFF == ord('q'): break

cap.release()
cv2.destroyAllWindows()