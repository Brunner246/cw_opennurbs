# Copies the built plugin and its example configs into the cadwork plugin directory
# so a rebuild is immediately visible in a running installation.
#
# Enable by configuring with -DCADWORK_API_DIR="<cadwork install>/API.x64".

function(deploy_to_cadwork target)
    if (NOT CADWORK_API_DIR)
        message(STATUS "CADWORK_API_DIR not set - skipping deployment of ${target}")
        return()
    endif ()

    set(deployDirectory "${CADWORK_API_DIR}/${target}")
    message(STATUS "Deploying ${target} to ${deployDirectory}")

    add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory "${deployDirectory}"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:${target}>" "${deployDirectory}"
            COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_SOURCE_DIR}/examples" "${deployDirectory}/examples"
            COMMENT "Deploying ${target} to ${deployDirectory}"
            VERBATIM
    )
endfunction()
