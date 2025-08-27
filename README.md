# RoboSyntax Code Documentation

This folder contains Python code for controlling a 3-axis robotic leg system using Moteus motor controllers. The system implements smooth motion interpolation and inverse kinematics for coordinated movement.

## File Overview

### 📁 `v1.py` - Main Control System
The primary control file that orchestrates the robotic leg movement.

**Key Features:**
- **Motor Controllers**: Controls 3 Moteus motors (IDs 1, 2, 3)
- **Inverse Kinematics**: Converts 3D coordinates to motor angles
- **Smooth Interpolation**: Uses ramp functions for fluid motion
- **Coordinate Movement**: Handles X, Y, Z positioning

**Main Functions:**
- `coordMove(x, y, z, accel)`: Moves to specific 3D coordinates
- `interpolatedMove(target_x, target_y, target_z, duration_ms, accel)`: Smooth movement over time
- `interpolation_x/y/z()`: Individual axis interpolation functions

**System Parameters:**
- Link lengths: a=70mm, b=160mm, c=160mm
- Motor gear ratios: 6:1
- End Effector offsets: X=+70mm, Z=+226.274mm

### 📁 `stop.py` - Emergency Stop Utility
Simple utility to safely stop all motors and return them to home position.

**Functionality:**
- Moves all motors to position 0 with controlled acceleration
- Applies stop commands to prevent further movement
- Useful for emergency situations or system shutdown

### 📁 `ramp.py` - Motion Interpolation Library
A comprehensive interpolation library ported from Arduino/C++ to Python.

**Features:**
- **Multiple Easing Functions**: 30+ different interpolation curves
- **Flexible Timing**: Configurable duration and update rates
- **Loop Modes**: Forward, backward, ping-pong, and more
- **State Management**: Pause, resume, and status checking

**Easing Types Available:**
- Linear, Quadratic, Cubic, Quartic, Quintic
- Sinusoidal, Exponential, Circular
- Elastic, Back, Bounce effects

**Key Methods:**
- `go(target, duration, mode, loop)`: Start interpolation
- `update()`: Update current value
- `isRunning()`, `isFinished()`: Status checks
- `pause()`, `resume()`: Control flow

## System Architecture

```
┌─────────────────┐    ┌─────────────────┐    ┌─────────────────┐
│   User Input    │───▶│  v1.py (Main)   │───▶│  Moteus Motors  │
│  (Coordinates)  │    │                 │    │   (1, 2, 3)     │
└─────────────────┘    └─────────────────┘    └─────────────────┘
                              │
                              ▼
                       ┌─────────────────┐
                       │   ramp.py       │
                       │ (Interpolation) │
                       └─────────────────┘
```

## Usage Examples

### Basic Movement
```python
# Move to specific coordinates
await coordMove(0, 0, 50, accel=10)

# Smooth movement over 2 seconds
await interpolatedMove(0, 0, -50, 2000, accel=10)
```

### Emergency Stop
```python
# Run stop.py to safely halt all motors
python stop.py
```

### Custom Interpolation
```python
from ramp import Ramp, QUADRATIC_INOUT, ONCEFORWARD

ramp = Ramp(0)
ramp.go(100, 1000, QUADRATIC_INOUT, ONCEFORWARD)

while ramp.isRunning():
    value = ramp.update()
    # Use value for motor control
```

## Dependencies

- **numpy**: Mathematical calculations and array operations
- **moteus**: Motor controller communication
- **asyncio**: Asynchronous programming for motor control
- **math**: Mathematical functions
- **time**: Timing functions for interpolation

## Hardware Requirements

- 3x Moteus motor controllers (IDs 1, 2, 3)
- Robotic leg assembly with specified link lengths
- USB connection for motor communication - CANFD USB Tranceiver

## Safety Notes

- Always use `stop.py` for emergency shutdown
- Monitor motor temperatures and loads
- Ensure proper mechanical limits are set
- Test movements in safe areas before full operation

## Development Notes

- The system uses inverse kinematics for 3D positioning
- Interpolation provides smooth motion between waypoints
- Motor positions are scaled by gear ratios (6:1)
- The main loop in `v1.py` demonstrates a simple up/down movement pattern
