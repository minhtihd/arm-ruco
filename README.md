# AruCo Robot Arm Controller

A Python-based GUI controller for a robot arm using OpenCV and ArUco markers for real-time tracking and positioning. The system communicates with an Arduino-based servo controller to execute movements based on visual feedback or direct user interaction.

## Features

- **Real-time Tracking**: Uses ArUco markers (IDs 0, 1, 2) to track the Base, Wrist, and Gripper in real-time.
- **Interactive GUI**: Click anywhere on the camera feed to move the robot arm to that location (within safety limits).
- **PID Control**: Implements PID controllers for smooth and accurate positioning.
- **Manual Control**: Includes buttons for manual base rotation and claw (gripper) operation.
- **Live Dashboard**: Displays relative coordinates (X, Y) and link lengths on the video overlay.
- **Safety Zone**: Visualizes the robot's reach limits and prevents out-of-range commands.

## Hardware Requirements

1. **Camera**: USB Webcam or integrated camera for visual tracking.
2. **Arduino**: Compatible board (e.g., Uno, Nano) to control the servos.
3. **Robot Arm**: 3-DOF or 4-DOF arm with servos for Base, Elbow, Wrist, and Gripper.
4. **ArUco Markers**:
    - ID 0: Elbow/Base
    - ID 1: Wrist
    - ID 2: Gripper

## Software Requirements

- Python 3.x
- Arduino IDE (for firmware upload)

### Dependencies

Install the required Python packages using:
```bash
pip install -r requirements.txt
```

## Setup & Installation

### 1. Firmware
- Connect your Arduino to your computer.
- Open `firmware/arduino_controller/main.cpp` (or rename to `.ino`) in the Arduino IDE.
- Adjust `PIN_BASE`, `PIN_ELBOW`, `PIN_WRIST`, and `PIN_CLAW` to match your wiring.
- Upload the code to your Arduino.

### 2. Software Configuration
- Open `src/GUI_withdisplay.py`.
- Update `ARDUINO_PORT` (e.g., `COM3` on Windows or `/dev/ttyUSB0` on Linux) and `CAMERA_INDEX`.
- Calibrate the `MAX_REACH_RADIUS` and coordinate mapping if necessary.

## Usage

Run the main application:
```bash
python src/GUI_withdisplay.py
```

- **Green Circle**: Indicates the safe operating zone.
- **Left/Right Buttons**: Rotate the base manually.
- **GRAB/RELEASE**: Toggle the gripper.
- **Click on Feed**: Move the gripper to the clicked location.

## Project Structure

```
AruCo/
├── data/               # Calibration and matrix files
├── firmware/           # Arduino source code
├── src/                # Python GUI and logic scripts
├── .gitignore          # Git exclusion rules
├── LICENSE             # MIT License
├── README.md           # Project documentation
└── requirements.txt    # Python dependencies
```

## License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.
