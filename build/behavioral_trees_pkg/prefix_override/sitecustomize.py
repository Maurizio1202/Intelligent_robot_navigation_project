import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/thatsrux/Scrivania/Intelligent_robot_navigation_project/install/behavioral_trees_pkg'
