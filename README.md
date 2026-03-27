# Nikam Engineering CNC Controller

A modern, PyQt5-based desktop application for controlling custom Arduino-powered CNC machines. This project provides a robust interface for manual jogging, path recording, and precision motion execution using both spline and linear interpolation.

## 🚀 Features

- **Modern PyQt5 Dashboard**: A clean, light-mode interface with real-time feedback.
- **Dual Interpolation Modes**:
  - **Point-to-Point (Linear)**: Simple straight-line movement between waypoints.
  - **Spline**: Smooth, continuous path execution using Catmull-Rom spline interpolation.
- **Mouse Execute Mode**: Captures mouse drag gestures to step through recorded paths forward or backward.
- **Real-Time Control**:
  - Manual jogging via UI buttons or Arduino-connected joysticks.
  - Digital Read-Out (DRO) for X, Y, and Z positions.
  - Variable speed control (1-100%).
- **Safety**: Built-in Pause/Hold and Resume functionality for mid-path stops.
- **Serial Logging**: Integrated console for monitoring raw communication with the Arduino.

## 🛠 Setup & Installation

### 1. Requirements
- Python 3.8+
- Arduino IDE (for flashing firmware)

### 2. Python Dependencies
Install the required libraries:
```bash
pip install pyserial PyQt5
```

### 3. Hardware Setup
- Flash the `Arduino.ino` file to your Arduino (standard baud rate: 115200).
- Connect your stepper motor drivers to the defined pins (default: X=2/5, Y=3/6, Z=4/7).
- (Optional) Connect analog joysticks to pins A0, A1, and A2 for manual control.

## 📖 Usage Guide

1. **Connect**: Launch `python main.py`, select the correct COM/Serial port, and click **Connect**.
2. **Jogging**: Use the direction buttons or the Z-up/down controls to move the machine.
3. **Recording**: 
   - Click **Start Recording**.
   - Move the machine to a desired position and click **Save Waypoint**.
   - Repeat for as many points as needed (minimum 2 for Linear, 4 for Spline).
4. **Execution**:
   - Select the interpolation mode.
   - Click **Execute Path** for automated movement.
   - Click **Mouse Execute** to control the motion manually by dragging your mouse.

## 📜 License

This project is developed for Nikam Engineering. All rights reserved.
