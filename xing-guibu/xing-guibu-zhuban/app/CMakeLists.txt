set(_app_sources
    ${CMAKE_CURRENT_LIST_DIR}/chassis/chassis_dynamics.c
    ${CMAKE_CURRENT_LIST_DIR}/can_device/can_device.c
    ${CMAKE_CURRENT_LIST_DIR}/pid_device/pid_device.c
    ${CMAKE_CURRENT_LIST_DIR}/board_comm/board_comm.c
    ${CMAKE_CURRENT_LIST_DIR}/vision/vision_comm.c
)
target_sources(${PROJECT_NAME} PRIVATE ${_app_sources})
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/chassis
    ${CMAKE_CURRENT_LIST_DIR}/can_device
    ${CMAKE_CURRENT_LIST_DIR}/pid_device
    ${CMAKE_CURRENT_LIST_DIR}/board_comm
    ${CMAKE_CURRENT_LIST_DIR}/vision
)
