if(NOT TARGET can_interface)
    add_subdirectory(
        "${CMAKE_CURRENT_LIST_DIR}/../../ICANController"
        "${CMAKE_CURRENT_BINARY_DIR}/ICANController"
    )
endif()

add_library(stmhalcan_controller STATIC
    STMHALCANController.cpp
)

target_include_directories(stmhalcan_controller
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(stmhalcan_controller
    PUBLIC
        can_interface
        stm32cubemx
)
