# 正常情况下该文件是 catkin_init_workspace 生成的软链接：
#   ln -sf /opt/ros/melodic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
# 本工程从 Windows 拷贝而来、带不了符号链接，这里直接 include 同一个文件，
# 效果等价，catkin_make / catkin build 均可正常使用。
file(GLOB _catkin_toplevel_cmake "/opt/ros/*/share/catkin/cmake/toplevel.cmake")

if(_catkin_toplevel_cmake)
  list(GET _catkin_toplevel_cmake 0 _catkin_toplevel_cmake_first)
  message(STATUS "Using catkin toplevel.cmake: ${_catkin_toplevel_cmake_first}")
  include(${_catkin_toplevel_cmake_first})
else()
  message(FATAL_ERROR
    "找不到 catkin 的 toplevel.cmake（是否已安装 ROS 并 source /opt/ros/<distro>/setup.bash？）。"
    "也可以手工创建软链接后删除本文件：ln -sf /opt/ros/melodic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt")
endif()
