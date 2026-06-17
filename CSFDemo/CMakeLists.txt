add_executable(csfdemo CSFDemo.cpp)

target_link_libraries(csfdemo PUBLIC CSF)

if(OpenMP_CXX_FOUND)
    target_link_libraries(csfdemo PUBLIC OpenMP::OpenMP_CXX)
endif()

add_custom_command(TARGET csfdemo POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_CURRENT_SOURCE_DIR}/params.cfg
        $<TARGET_FILE_DIR:csfdemo>/params.cfg
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_CURRENT_SOURCE_DIR}/samp311.txt
        $<TARGET_FILE_DIR:csfdemo>/samp311.txt
)

install(TARGETS csfdemo DESTINATION bin)
