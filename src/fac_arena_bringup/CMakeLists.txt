cmake_minimum_required(VERSION 3.16)
project(fac_arena_bringup NONE)

find_package(ament_cmake REQUIRED)

# Data-only package: install whichever of these folders exist.
foreach(dir launch rviz config)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${dir})
    install(DIRECTORY ${dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
