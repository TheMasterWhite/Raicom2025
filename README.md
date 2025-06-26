# Go2 Line Following and ArUco Detection Example

## Important Notice
1. DO NOT USE THIS PYTHON DEMO IF YOU ARE DOING THE GRASPING JOB BY USING UNITREE"S D1 ROBOT ARM SINCE THE ARM SDK DOES NOT HAVE A PYTHON VERSION (ONLY IN C++)
2. This demo is able to use your own robot arm that has support of python environment.

This project demonstrates how to use the Unitree Go2 robot to:

1. Follow a black line on the ground using its camera.
2. Detect ArUco markers near black blocks (物资平台) and stop to perform a specific job.

## Structure
- `main.py`: Main script to run the behavior.
- `line_follower.py`: Contains logic for black line detection and following.
- `aruco_detector.py`: Contains logic for ArUco marker detection and handling.
- `utils.py`: Utility functions for image processing.

## Requirements
- OpenCV (`opencv-python`)
- numpy
- Unitree Go2 Python SDK (already included in this repo)
- Your own robot arm with python sdk support.

## Usage
This is a pseudocode-level example. It is meant for educational and prototyping purposes. You will need to adapt it to your actual robot and environment.

```bash
python main.py
```

## Logic Flow
1. Initialize robot and camera interfaces.
2. Continuously capture images from the robot's camera.
3. Detect the black line and compute steering commands to follow it.
4. Detect ArUco markers. If a marker is found near a black block, stop and perform the gripper movement.
5. Resume line following after the job is done. 