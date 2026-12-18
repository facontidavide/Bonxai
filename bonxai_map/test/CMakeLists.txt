enable_testing()

add_executable(probabilistic_map_test probabilistic_map_test.cpp)
target_link_libraries(probabilistic_map_test PRIVATE bonxai_map)

target_link_libraries(probabilistic_map_test PRIVATE GTest::gtest GTest::gtest_main)

add_test(NAME probabilistic_map_test COMMAND probabilistic_map_test)

# fcl_collision.hpp is header only and optional: the test is built when FCL is installed.
if(fcl_FOUND)
  add_executable(fcl_collision_test fcl_collision_test.cpp)
  target_link_libraries(fcl_collision_test PRIVATE bonxai_map fcl GTest::gtest GTest::gtest_main)
  if(octomap_FOUND)
    target_compile_definitions(fcl_collision_test PRIVATE BONXAI_TEST_WITH_OCTOMAP)
    target_link_libraries(fcl_collision_test PRIVATE ${OCTOMAP_LIBRARIES})
    target_include_directories(fcl_collision_test PRIVATE ${OCTOMAP_INCLUDE_DIRS})
  endif()
  add_test(NAME fcl_collision_test COMMAND fcl_collision_test)
endif()
