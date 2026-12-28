target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/friction_control/friction_control.c
    ${CMAKE_CURRENT_LIST_DIR}/gantry_control/gantry_control.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/friction_control
    ${CMAKE_CURRENT_LIST_DIR}/gantry_control
)
