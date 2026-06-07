#include <stdio.h>
#include <string>
#include <iostream>
#include <ros/ros.h>
#include <hantewin_util/common/common.h>
#include <hantewin_util/common/read_config.h>

int main(int argc, char *argv[])
{

  ROS_INFO("=================>>> CleanManager  Begin <<<====================");
  ros::init(argc, argv, "clean_param");

  // teb_local_planner_params.yaml   clean_params.yaml
  hantewin::ReadConfig writeConfig("/home/hantewin/hbox/hbox_ws/install_isolated/share/navigation_bringup/param/clean_params.yaml");
  hantewin::ReadConfig readConfig("/home/hantewin/hbox/hbox_ws/install_isolated/share/clean_global_planner/param/clean_params.yaml");
  std::map<std::string, std::string> paramMap = readConfig.readAllParam();
  std::cout<< "paramMap, size: " << paramMap.size() <<std::endl;

  for (auto it : paramMap)
  {
    std::cout << it.first << " " << it.second << std::endl;
  }

  // paramMap["/CleanGlobalPlanner/coverage_radius"] = "0.4"; // 2024-12-23, HTW_TJ, new add
  // paramMap["/CleanGlobalPlanner/safety_distance"] = "0.1"; // 2024-12-23, HTW_TJ, new add




  // if(writeConfig.writeAllParamString(paramMap))
  // {
  //   return 0;
  // }
  // else
  // {
  //   return -1;
  // }
  ros::spin();
  return 1;
}