if(NOT TARGET can_interface)
    add_subdirectory(
        "${CMAKE_CURRENT_LIST_DIR}/../../ICANController"
        "${CMAKE_CURRENT_BINARY_DIR}/ICANController"
    )
endif()

add_library(zephyr_can_controller STATIC
    zephyr_can_controller.cpp
)

target_include_directories(zephyr_can_controller
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(zephyr_can_controller
    PUBLIC
        can_interface
        zephyr_interface
)

add_dependencies(zephyr_can_controller zephyr_generated_headers)
