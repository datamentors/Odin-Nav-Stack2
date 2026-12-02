"""ROS-free, torch-free logic shared by the ROS nodes (nodes/, florence_cmd_relay.py, scripts/yolo_cmd_bridge.py) and
the GPU services (services/): geometry, per-frame perception, the object store, the semantic grid, the service client
(Python 3.8+, numpy, OpenCV). A ROS 2 node can use it unchanged."""
