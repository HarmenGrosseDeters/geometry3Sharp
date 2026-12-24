cmake_minimum_required(VERSION 3.15)
project(zdriver CXX C)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
set(TBB_TEST OFF CACHE BOOL "" FORCE)
add_subdirectory(${ZOMBIE}/deps/tbb tbb EXCLUDE_FROM_ALL)
add_subdirectory(${ZOMBIE}/deps/fcpw fcpw EXCLUDE_FROM_ALL)
add_executable(zdriver main.cpp)
target_include_directories(zdriver PRIVATE ${FCPW_EIGEN_INCLUDES} ${FCPW_ENOKI_INCLUDES}
  ${ZOMBIE}/include ${ZOMBIE}/deps/nanoflann/include
  ${ZOMBIE}/deps/pcg32 ${ZOMBIE}/deps/fcpw/include)
target_link_libraries(zdriver tbb fcpw)
target_compile_options(zdriver PRIVATE -O3 -march=native)
