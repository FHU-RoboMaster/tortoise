set(_module_sources
    ${CMAKE_CURRENT_LIST_DIR}/game/game.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dj_motor/dj_motor_drv.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dj_motor/dj_motor_ctrl.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dm_motor/dm_motor_drv.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dm_motor/dm_motor_ctrl.c
)

target_sources(${PROJECT_NAME} PRIVATE ${_module_sources})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/game
    ${CMAKE_CURRENT_LIST_DIR}/motor/dj_motor
    ${CMAKE_CURRENT_LIST_DIR}/motor/dm_motor
)
