# Object Detection with YOLOv8

This directory contains the YOLOv8 model and supporting programs for training, testing, and deploying the cardboard box detection system on the robot. The system uses a trained YOLOv8 model to detect cardboard boxes and determine their positions from camera images.

The detection programs support three environments: Laptop/PC webcam, Raspberry Pi 4 camera, and ROS 2 Gazebo simulation. The detection results provide visual information for the robot's autonomous approach and pick-and-place tasks.

## Model Training Result

![Training Result](results.png)

## Object Detection Testing

**1. Laptop/PC Webcam**

Test cardboard box detection using the built-in webcam or an external camera connected to a Laptop/PC.

```powershell
python predict_webcam.py
```

**2. Raspberry Pi 4 Camera**

Run the object detection program on Raspberry Pi 4 using a connected camera.

```powershell
python test_pi_webcam.py
```

**3. ROS 2 Gazebo Simulator**

Test object detection using camera images published by the simulated robot in Gazebo through ROS 2.

```powershell
python test_ros_detect.py
```

## Project Files

| File | Description |
|---|---|
| `best.pt` | Trained YOLOv8 model weights for cardboard box detection |
| `yolov8n.pt` | Pretrained YOLOv8n model weights |
| `train.py` | Model training program |
| `predict_webcam.py` | Object detection using a Laptop/PC webcam |
| `test_pi_webcam.py` | Object detection using Raspberry Pi 4 camera |
| `test_ros_detect.py` | Object detection using the ROS 2 Gazebo camera |
| `results.png` | Model training results and evaluation metrics |

## Execution Requirements

Install the required Python libraries before running the detection programs:

```powershell
python -m pip install ultralytics opencv-python
```

For Raspberry Pi 4 and ROS 2 Gazebo testing, additional dependencies and the corresponding camera and ROS 2 environments must be configured.
