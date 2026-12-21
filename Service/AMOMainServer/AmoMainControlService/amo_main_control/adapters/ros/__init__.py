"""ROS 2 vehicle link (IF-04, IF-05): Main Control talks to each Pinky with rclpy.

`vehicle_link.RosVehicleLink` is the VehicleCommandPort. It does not import
rclpy itself: it works on a `Bus` per ROS domain (`bus.py`). `rclpy_bus.RclpyBus`
is the real one; `bus.MemoryBus` runs the same code in tests without ROS.
"""
