控制器参数在 teleop_controllers/config/teleop_controllers.yaml，桥接参数在 teleop_bridge/config/bridge.yaml。
做参数研究时可以把改过的 yaml 放在这里，然后：
  ros2 launch teleop_bringup teleop_sim.launch.py controller_params:=$(ros2 pkg prefix teleop_bringup)/share/teleop_bringup/config/my.yaml
