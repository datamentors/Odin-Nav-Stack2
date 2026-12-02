"""ROS-free logic of the GPU detector, the semantic map and follow-with-tracker (Python 3.8+, numpy, OpenCV).
The ROS nodes are thin wrappers around it: detector/detector_node.py, florence_cmd_relay.py,
go2_agx/semantic_map/semantic_map_node.py, scripts/yolo_cmd_bridge.py. A ROS 2 node can use it unchanged."""
