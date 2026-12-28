find_package(Boost REQUIRED COMPONENTS filesystem serialization)

add_executable(test_TraversabilityGenerator3d test_TraversabilityGenerator3d.cpp)
target_link_libraries(test_TraversabilityGenerator3d
  traversability_generator3d
  Boost::filesystem 
  Boost::serialization
)

add_executable(travgen3d_walkthrough travgen3d_walkthrough.cpp)
target_link_libraries(travgen3d_walkthrough
  traversability_generator3d
)

# Thread-count invariance / repeatability tests of the wave-parallel expansion.
# OpenMP is linked directly so the test can set the thread count itself.
add_executable(test_ParallelExpansion test_ParallelExpansion.cpp)
target_link_libraries(test_ParallelExpansion
  traversability_generator3d
)
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
  target_link_libraries(test_ParallelExpansion OpenMP::OpenMP_CXX)
endif()

# The command without GUI against the library
add_executable(test_TravgenFromPly test_TravgenFromPly.cpp)
target_link_libraries(test_TravgenFromPly
  traversability_generator3d
  Boost::filesystem
)
target_compile_definitions(test_TravgenFromPly PRIVATE TRAVGEN3D_FROM_PLY="$<TARGET_FILE:travgen3d_from_ply>")
add_dependencies(test_TravgenFromPly travgen3d_from_ply)

add_test(NAME TravgenFromPly COMMAND test_TravgenFromPly)
add_test(NAME TraversabilityGenerator3d COMMAND test_TraversabilityGenerator3d)
add_test(NAME ParallelExpansion COMMAND test_ParallelExpansion)

# Install into a staging prefix (the .pc files are relocatable), then build the unit test
# with the flags of the installed .pc file only, as Rock packages (e.g. orogen typekits) use
# the library. The dependencies are expected in CMAKE_INSTALL_PREFIX (INSTALL_DEPS) or in
# PKG_CONFIG_PATH.
set(_stage "${CMAKE_BINARY_DIR}/install-test")
add_test(NAME install.clean COMMAND ${CMAKE_COMMAND} -E rm -rf "${_stage}")
set_tests_properties(install.clean PROPERTIES FIXTURES_SETUP install_clean)
add_test(NAME install.run
  COMMAND ${CMAKE_COMMAND} --install "${CMAKE_BINARY_DIR}" --prefix "${_stage}")
set_tests_properties(install.run PROPERTIES
  FIXTURES_REQUIRED install_clean
  FIXTURES_SETUP installed)
add_test(NAME pkgconfig
  COMMAND ${CMAKE_COMMAND} -E env CXX=${CMAKE_CXX_COMPILER}
    bash ${CMAKE_CURRENT_SOURCE_DIR}/check_pkgconfig.bash
    "${_stage}" "${CMAKE_INSTALL_PREFIX}"
    ${CMAKE_CURRENT_SOURCE_DIR}/test_TraversabilityGenerator3d.cpp -lboost_serialization)
set_tests_properties(pkgconfig PROPERTIES FIXTURES_REQUIRED installed)