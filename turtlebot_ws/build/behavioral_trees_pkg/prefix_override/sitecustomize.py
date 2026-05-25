import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/angelo/Intelligent_Robot_Navigation/Intelligent_robot_navigation_project/turtlebot_ws/install/behavioral_trees_pkg'
