cmake_minimum_required(VERSION 3.22)
project(croc_bench CXX)
set(CMAKE_CXX_STANDARD 14)
find_package(hpp-bezier-com-traj REQUIRED)
add_executable(croc_bench croc_bench.cpp)
target_link_libraries(croc_bench hpp-bezier-com-traj::hpp-bezier-com-traj)
target_compile_definitions(croc_bench PRIVATE USE_GLPK_SOLVER=1)  # library built with USE_GLPK=ON
