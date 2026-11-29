cmake_minimum_required(VERSION 3.0.2)
project(arrest)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  actionlib
  actionlib_msgs
  move_base_msgs
  tf
  tf_conversions
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs
)

#############
## Install ##
#############

catkin_install_python(PROGRAMS
  scripts/auto_slam.py
  scripts/face_rec.py
  scripts/voicecontroller.py
  scripts/speaker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch scripts/cascades
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  USE_SOURCE_PERMISSIONS
)

# 提示音目录可能为空（未放 zhuabu.mp3 时节点会退化为 TTS 播报）
if(EXISTS ${PROJECT_SOURCE_DIR}/voice)
  install(DIRECTORY voice
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  )
endif()

if(EXISTS "${PROJECT_SOURCE_DIR}/data/waypoints.xml")
  install(FILES data/waypoints.xml
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/data
  )
endif()

# 训练集体积较大（data/kobe、data/sunxiaochuan），只在源码树中使用，不随 install 拷贝
# install(DIRECTORY data/kobe data/sunxiaochuan DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/data)
