target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/comm_task/comm_task.c
    ${CMAKE_CURRENT_LIST_DIR}/slave_ctrl_task/slave_ctrl_task.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/comm_task
    ${CMAKE_CURRENT_LIST_DIR}/slave_ctrl_task
)
