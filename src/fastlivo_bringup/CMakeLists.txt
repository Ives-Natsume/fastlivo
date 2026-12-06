cmake_minimum_required(VERSION 3.0.2)
project(fastlivo_bringup)

find_package(catkin REQUIRED)

catkin_package()

# 纯配置/启动包：把 yaml、launch、scripts 装到 share 下即可
install(DIRECTORY config launch rviz_cfg
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS
        scripts/preflight.sh
        scripts/robot_env.sh
        scripts/img_time_check.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
