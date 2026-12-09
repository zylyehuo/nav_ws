# 引入该目录下的.cmake文件
list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)




#       system config
message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)" )
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")
  if(N GREATER 4)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=3)
    message("core for MP: 3")
  elseif(N GREATER 3)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=2)
    message("core for MP: 2")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

# eigen 3
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIRS})

# sophus
include_directories(${PROJECT_SOURCE_DIR}/thirdparty/sophus)

# pcl
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})

# opencv
find_package(OpenCV REQUIRED)
# find_package(OpenCV 4 REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# Dependency paths are selected by the package CMakeLists.txt.
find_package(gflags REQUIRED CONFIG PATHS "${gflags_DIR}" NO_DEFAULT_PATH)
find_package(glog REQUIRED CONFIG PATHS "${glog_DIR}" NO_DEFAULT_PATH)
find_package(Ceres 2.1.0 EXACT REQUIRED CONFIG PATHS "${Ceres_DIR}" NO_DEFAULT_PATH)

# Preserve the archive's g2o link dependencies, using only bundled libraries.
set(G2O_LIBRARY_DIRS "${CT_WORKSPACE}/lib/g2o-20201223_git/lib" CACHE PATH "Local g2o libraries" FORCE)
set(g2o_libs)
foreach(component stuff core solver_dense solver_csparse csparse_extension types_sba)
  set(local_library "${G2O_LIBRARY_DIRS}/libg2o_${component}.so")
  if(NOT EXISTS "${local_library}")
    message(FATAL_ERROR "Missing ${local_library}; run ./build.sh first")
  endif()
  list(APPEND g2o_libs "${local_library}")
endforeach()
find_library(CSPARSE_LIBRARY NAMES cxsparse REQUIRED)
find_library(CHOLMOD_LIBRARY NAMES cholmod REQUIRED)
list(APPEND g2o_libs "${CSPARSE_LIBRARY}" "${CHOLMOD_LIBRARY}")

# yaml-cpp
find_package(yaml-cpp REQUIRED)
include_directories(${yaml-cpp_INCLUDE_DIRS})

# 其他thirdparty下的内容
include_directories(${PROJECT_SOURCE_DIR}/thirdparty/)

## third part
include(FetchContent)

FetchContent_Declare(
        tessil 
	SOURCE_DIR ${PROJECT_SOURCE_DIR}/thirdparty/tessil-src)

if (NOT tessil_POPULATED)
    set(BUILD_TESTING OFF)
    FetchContent_Populate(tessil)

    add_library(robin_map INTERFACE)
    add_library(tsl::robin_map ALIAS robin_map)

    target_include_directories(robin_map INTERFACE
            "$<BUILD_INTERFACE:${tessil_SOURCE_DIR}/include>")

    list(APPEND headers "${tessil_SOURCE_DIR}/include/tsl/robin_growth_policy.h"
            "${tessil_SOURCE_DIR}/include/tsl/robin_hash.h"
            "${tessil_SOURCE_DIR}/include/tsl/robin_map.h"
            "${tessil_SOURCE_DIR}/include/tsl/robin_set.h")
    target_sources(robin_map INTERFACE "$<BUILD_INTERFACE:${headers}>")

    if (MSVC)
        target_sources(robin_map INTERFACE
                "$<BUILD_INTERFACE:${tessil_SOURCE_DIR}/tsl-robin-map.natvis>")
    endif ()
endif ()

            # glog gflags

    set(third_party_libs
            ${g2o_libs}
            ${OpenCV_LIBS}
            ${PCL_LIBRARIES}
            ${CERES_LIBRARIES}
            glog::glog
            # ${Glog_LIBRARIES}  
        #     ${Pangolin_LIBRARIES}

            ${yaml-cpp_LIBRARIES}
            yaml-cpp
        #     TBB::tbb
        robin_map
            )
