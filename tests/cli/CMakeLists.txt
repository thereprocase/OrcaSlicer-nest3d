# Runs the real orca-slicer binary, so it needs the built app and resources/, not just build/tests.
# The CI unit-test job only receives build/tests, so the test carries the RequiresApp label that
# scripts/run_unit_tests.sh excludes. Run it with `ctest -C Release -L RequiresApp`. It also exits 77
# (skipped) when the binary is missing.

find_program(ORCA_CLI_TEST_PYTHON NAMES python3)
if (NOT ORCA_CLI_TEST_PYTHON)
    message(STATUS "python3 not found, not registering the CLI tests")
    return()
endif ()

add_test(NAME cli_strict_mode
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_strict.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON})
add_test(NAME cli_empty_project_config
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_empty_project_config.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON} ${CMAKE_SOURCE_DIR})
set_tests_properties(cli_empty_project_config PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 300)

set_tests_properties(cli_strict_mode PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_project_missing_keys
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_project_missing_keys.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_project_missing_keys PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_arrange_rotations
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_arrange_rotations.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_arrange_rotations PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_no_suitable_objects
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_no_suitable_objects.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_no_suitable_objects PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_filament_colour_count
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_filament_colour_count.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_filament_colour_count PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 300)

add_test(NAME cli_load_filaments_count
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_load_filaments_count.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_load_filaments_count PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 300)

add_test(NAME cli_malformed_input
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_malformed_input.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON})
set_tests_properties(cli_malformed_input PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_retraction_guard
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_retraction_guard.py
        $<TARGET_FILE:OrcaSlicer> ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_retraction_guard PROPERTIES
    LABELS "CLI;RequiresApp;RetractionLimiter"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_agent_profiles
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_agent_profiles.py)
set_tests_properties(cli_agent_profiles PROPERTIES
    LABELS "CLI;RequiresApp;Profiles"
    ENVIRONMENT "ORCA_PROFILE_COMMAND=[\"$<TARGET_FILE:OrcaSlicer>\"]"
    TIMEOUT 120)

# Standalone transport coverage: no GUI, wxWidgets, cloud account or app resources.
find_package(Threads REQUIRED)
add_executable(local_agent_api_transport
    local_agent_api_transport.cpp
    ${CMAKE_SOURCE_DIR}/src/slic3r/GUI/LocalAgentApi.cpp)
target_include_directories(local_agent_api_transport PRIVATE ${CMAKE_SOURCE_DIR}/src/slic3r)
# Match the application's third-party-header treatment under the Flatpak SDK's -Werror.
target_include_directories(local_agent_api_transport SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/deps_src)
target_compile_definitions(local_agent_api_transport PRIVATE BOOST_ERROR_CODE_HEADER_ONLY)
target_link_libraries(local_agent_api_transport PRIVATE boost_headeronly Threads::Threads)
if (WIN32)
    target_link_libraries(local_agent_api_transport PRIVATE ws2_32 mswsock)
endif ()
add_test(NAME cli_local_agent_api_transport
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_local_agent_api_transport.py
        $<TARGET_FILE:local_agent_api_transport>)
set_tests_properties(cli_local_agent_api_transport PROPERTIES LABELS "CLI;LocalAgentApi" TIMEOUT 45)

add_test(NAME cli_agent_gui
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_agent_gui.py)
set_tests_properties(cli_agent_gui PROPERTIES LABELS "CLI;LocalAgentApi" TIMEOUT 45)

add_test(NAME cli_calibration
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_calibration.py
        $<TARGET_FILE:OrcaSlicer> ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_calibration PROPERTIES
    LABELS "CLI;RequiresApp;FlowRatioCalibration"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_tower_calibration
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_tower_calibration.py
        $<TARGET_FILE:OrcaSlicer> ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_tower_calibration PROPERTIES
    LABELS "CLI;RequiresApp;TowerCalibration;PressureAdvanceCalibration"
    SKIP_RETURN_CODE 77
    TIMEOUT 1800)

add_test(NAME cli_motion_calibration
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_motion_calibration.py
        $<TARGET_FILE:OrcaSlicer> ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_motion_calibration PROPERTIES
    LABELS "CLI;RequiresApp;TowerCalibration"
    SKIP_RETURN_CODE 77
    TIMEOUT 1800)

add_test(NAME cli_pa_pattern_calibration
    COMMAND ${ORCA_CLI_TEST_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/test_pa_pattern_calibration.py
        $<TARGET_FILE:OrcaSlicer> ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_pa_pattern_calibration PROPERTIES
    LABELS "CLI;RequiresApp;PressureAdvanceCalibration"
    SKIP_RETURN_CODE 77
    TIMEOUT 600)

add_test(NAME cli_nozzle_volume_type
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_nozzle_volume_type.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles)
set_tests_properties(cli_nozzle_volume_type PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_retarget_plate_grid
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_retarget_plate_grid.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/BBL)
set_tests_properties(cli_retarget_plate_grid PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 900)

add_test(NAME cli_prime_tower_offset_bed
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_cli_prime_tower_offset_bed.sh $<TARGET_FILE:OrcaSlicer> ${ORCA_CLI_TEST_PYTHON}
        ${CMAKE_SOURCE_DIR}/resources/profiles/Flashforge)
set_tests_properties(cli_prime_tower_offset_bed PROPERTIES
    LABELS "CLI;RequiresApp"
    SKIP_RETURN_CODE 77
    TIMEOUT 600)
