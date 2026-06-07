#ifndef CLEAN_GLOBAL_PLANNER_H_
#define CLEAN_GLOBAL_PLANNER_H_
#include <ros/ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_2d.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/GetMap.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/Point32.h>
#include <geometry_msgs/PolygonStamped.h>
#include <angles/angles.h>
#include <dynamic_reconfigure/server.h>

#include <tf/tf.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_listener.h>

#include <base_local_planner/world_model.h>
#include <base_local_planner/costmap_model.h>
#include <hantewin_msgs/cleanRegion.h>
#include <hantewin_msgs/cleanTask.h>
#include <std_msgs/Bool.h>
#include <clean_global_planner/CleanGlobalPlannerConfig.h>
#include <clean_global_planner/coverage_planner.hpp>
// boost classes
#include <boost/bind.hpp>
#include <boost/shared_ptr.hpp>

#include <fstream>
#include <list>
#include <vector>
#include <algorithm>
#include <iostream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <queue>


namespace clean_global_planner
{

  // 定义点坐标(浮点型)
  typedef struct
  {
    float x, y;
  } fPoint_t;

  class CleanGlobalPlanner : public nav_core::BaseGlobalPlanner
  {
  public:
    /**
     * @brief  Constructor for the CleanGlobalPlanner
     */
    CleanGlobalPlanner();
    ~CleanGlobalPlanner()
    {
      // if(costmap_ros_)
      // {
      //   delete costmap_ros_;
      // }
      // if(costmap_)
      // {
      //   delete costmap_;
      // }
      if(tf_listener_)
      {
        delete tf_listener_;
      }

      if (dsrv_)
      {
        dsrv_.reset();
      }
    };

    /**
     * @brief  Constructor for the CleanGlobalPlanner
     * @param  name The name of this planner
     * @param  costmap_ros A pointer to the ROS wrapper of the costmap to use for planning
     */
    CleanGlobalPlanner(std::string name, costmap_2d::Costmap2DROS *costmap_ros);

    /**
     * @brief  Initialization function for the CleanGlobalPlanner
     * @param  name The name of this planner
     * @param  costmap_ros A pointer to the ROS wrapper of the costmap to use for planning
     */
    void initialize(std::string name, costmap_2d::Costmap2DROS *costmap_ros);

    /**
     * @brief Given a goal pose in the world, compute a plan
     * @param start The start pose
     * @param goal The goal pose
     * @param plan The plan... filled by the planner
     * @return True if a valid plan was found, false otherwise
     */
    bool makePlan(const geometry_msgs::PoseStamped &start, const geometry_msgs::PoseStamped &goal, std::vector<geometry_msgs::PoseStamped> &plan);


  private:
    coverageplanner::CoveragePlanner coverage_planner_; // 弓形全覆盖规划器
    costmap_2d::Costmap2DROS *costmap_ros_;
    costmap_2d::Costmap2D *costmap_;

    tf::TransformListener *tf_listener_;
    boost::shared_ptr<dynamic_reconfigure::Server<clean_global_planner::CleanGlobalPlannerConfig> > dsrv_;

    bool initialized_ = false;

    double resolution_;    // 地图分辨率(m/cell)
    double origin_x_, origin_y_;
    double map_width_, map_height_;
    double coverage_radius_ = 0.5;    // 覆盖半径(机器人的工作宽度)
    double safety_distance_; // 障碍物安全距离
    double clean_factor_;

    // 工作区域边界
    geometry_msgs::PolygonStamped boundary_;
    bool has_boundary_ = false;
    bool is_receive_region_ = false;
    bool use_shrink_ = true;
    bool static_obstacle_avoidance_first_ = false;

    // 发布可视化路径
    ros::Publisher plan_pub_;
    ros::Publisher boundary_pub_;
    ros::Subscriber region_sub_;
    hantewin_msgs::cleanRegion region_info;
    std::string global_frame_id = "";
    std::string package_path ="";

    //2025-08-14, HTW_TJ, new add
    std::vector<fPoint_t> t_region;

    int clean_mode = 0; // 2025-06-13, HTW_TJ, new add, 应对续扫
    int clean_type = 0; // 2025-06-16, HTW_TJ, new add
    std::string clean_id = ""; // 2025-06-16, HTW_TJ, new add
    
    // 2026-03-25, HTW_TJ,
    ros::Subscriber grid_sub; // 接收栅格地图
    nav_msgs::OccupancyGrid grid; // 栅格地图
    nav_msgs::OccupancyGrid original_grid; // 原始的栅格地图
    void gridCallback(const nav_msgs::OccupancyGridConstPtr& msg); // 接收栅格地图，

    void reconfigureCB(clean_global_planner::CleanGlobalPlannerConfig &config, uint32_t level);

    //  获取区域任务信息
    void regionCallBack(const hantewin_msgs::cleanRegion::ConstPtr &region_msg);

    // 设置工作区域边界
    void setBoundary(const geometry_msgs::PolygonStamped &boundary);

    // 计算工作区域的边界框
    void calculateWorkAreaBounds(double& min_x, double& min_y, double& max_x, double& max_y) const;

    // 转换边界到全局坐标系
    bool transformPolygon(const std::string& target_frame, const geometry_msgs::PolygonStamped& in_polygon, geometry_msgs::PolygonStamped& out_polygon);

    // 坐标转换
    bool transformPose(const std::string& target_frame, const geometry_msgs::PoseStamped& in_pose, geometry_msgs::PoseStamped& out_pose) const;

    // 牛耕路径生成
    void generateBoustrophedonPath(std::vector<geometry_msgs::PoseStamped> &path, const geometry_msgs::PoseStamped &start);

    /////////////////////////////////////////////////////////////////////////////////////////////////////////////
    /**
     * 清空配置文件内容
     * @param filePath 文件完整路径
     * @return void
     */
    inline void clear_param_yaml(std::string file_path)
    {
      std::string fstr("");
      try
      {
        std::fstream fout(file_path.c_str(),std::ios::out|std::ios::trunc);
        fout<<fstr;
        fout.close();
      }
      catch(std::exception& e)
      {
        // std::cout<< "error happened:" <<e.what()<<std::endl;
        ROS_ERROR("error happened: %s",e.what());
      }
    }

    /**
     * 检查指定路径的文件是否存在
     * @param filePath 文件完整路径
     * @return 存在返回 true，否则返回 false
     */
    inline bool fileExists(const std::string& filePath)
    {
      struct stat buffer;
      return (stat(filePath.c_str(), &buffer) == 0);
    }

    /**
     * 检查指定文件夹中是否存在特定文件
     * @param dirPath 文件夹路径
     * @param fileName 文件名
     * @return 存在返回 true，否则返回 false
     */
    inline bool fileExistsInDirectory(const std::string& dirPath, const std::string& fileName)
    {
      // 构建完整文件路径
      std::string fullPath = dirPath;
      if (fullPath.back() != '/')
      {
        fullPath += '/';
      }
      fullPath += fileName;
      return fileExists(fullPath);
    }

    geometry_msgs::PoseStamped parseCSVLine(const std::string& line);
    /////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // 射线法判断点是否在多边形内（支持凹/凸）
    inline bool pointInPolygon(const fPoint_t &pt, const std::vector<fPoint_t> &polygon)
    {
      int crossings = 0;
      int n = polygon.size();
      for (int i = 0; i < n; ++i)
      {
        const fPoint_t &p1 = polygon[i];
        const fPoint_t &p2 = polygon[(i + 1) % n];

        // 检查点是否在顶点上
        if ((pt.x == p1.x && pt.y == p1.y) || (pt.x == p2.x && pt.y == p2.y))
        {
          return true; // 点在顶点上视为内部
        }

        // 处理水平边（不影响交点计数）
        if (p1.y == p2.y)  continue;

        // 确定边的上下端点
        const fPoint_t &lower = p1.y < p2.y ? p1 : p2;
        const fPoint_t &upper = p1.y < p2.y ? p2 : p1;

        // 计算射线与边的交点参数
        if (pt.y > lower.y && pt.y <= upper.y)
        {
          double t = (pt.y - lower.y) / (upper.y - lower.y);
          double intersectX = lower.x + t * (upper.x - lower.x);

          // 交点在右侧时计数
          if (pt.x < intersectX)
          {
            crossings++;
          }
        }
      }
      return (crossings % 2) == 1;
    }
    ///////////////////////////////////////////////

  };

};
#endif // 0
