cmake_minimum_required(VERSION 2.8.3)
project(clean_global_planner)

# set(CMAKE_CXX_STANDARD 17)
# add_compile_options(-std=c++17)

add_definitions(-DBOOST_BIND_GLOBAL_PLACEHOLDERS)
set(CMAKE_BUILD_TYPE Release)
find_package(catkin REQUIRED
        COMPONENTS
            roscpp
            tf
            nav_core
            costmap_2d
            base_local_planner
            pluginlib
            hantewin_util
            dynamic_reconfigure
        )
        
find_package(OpenCV REQUIRED)

set (DYNAMIC_RECONFIGURE_PATH cfg/CleanGlobalPlanner.cfg)
execute_process(COMMAND chmod a+x ${DYNAMIC_RECONFIGURE_PATH}
      		  	WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
      		  	RESULT_VARIABLE cmd_result
      		 	  OUTPUT_VARIABLE cmd_ver)
message(STATUS "Chmod a+x the dynamic_reconfigure file")
generate_dynamic_reconfigure_options(${DYNAMIC_RECONFIGURE_PATH})



include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS})
add_definitions(${EIGEN3_DEFINITIONS})

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}
    CATKIN_DEPENDS
        dynamic_reconfigure
        roscpp
        pluginlib
        costmap_2d
        base_local_planner
        nav_core
        hantewin_util
)

add_library(${PROJECT_NAME} src/clean_global_planner.cpp src/coverage_planner.cpp)
add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}  ${catkin_LIBRARIES} ${OpenCV_LIBS})

set(clean_param_src src/clean_param.cpp)
add_executable(clean_param ${clean_param_src})
add_dependencies(clean_param  ${${PROJECT_NAME}_EXPORTED_TARGETS}  ${catkin_EXPORTED_TARGETS})
target_link_libraries(clean_param  ${catkin_LIBRARIES} )

install(TARGETS clean_param   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION} COMPONENT Apps)

install(TARGETS ${PROJECT_NAME}
       ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
       LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        PATTERN ".svn" EXCLUDE)

install(DIRECTORY param/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/param
        FILES_MATCHING PATTERN "*.yaml")

install(FILES bgp_plugin.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
