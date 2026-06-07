#ifndef CLEAN_GLOBAL_PLANNER_H_
#define CLEAN_GLOBAL_PLANNER_H_
#include <ros/ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_2d.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point32.h>
#include <geometry_msgs/PolygonStamped.h>
#include <angles/angles.h>
#include <dynamic_reconfigure/server.h>

#include <tf/tf.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_listener.h>

#include <hantewin_msgs/cleanRegion.h>
#include <clean_global_planner/CleanGlobalPlannerConfig.h>
#include <clean_global_planner/coverage_planner.hpp>
// boost classes
#include <boost/bind.hpp>
#include <boost/shared_ptr.hpp>

#include <vector>
#include <algorithm>
#include <string>


namespace clean_global_planner
{

  class CleanGlobalPlanner : public nav_core::BaseGlobalPlanner
  {
  public:
    /**
     * @brief  Constructor for the CleanGlobalPlanner
     */
    CleanGlobalPlanner();
    ~CleanGlobalPlanner()
    {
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
    double coverage_radius_ = 0.5;    // 覆盖半径(机器人的工作宽度)
    double safety_distance_; // 障碍物安全距离
    double clean_factor_;
    double smooth_factor_ = 1.0; // 路径点朝向平滑滤波强度，[0, 1]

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
    std::string global_frame_id = "";
    std::string package_path ="";

    void reconfigureCB(clean_global_planner::CleanGlobalPlannerConfig &config, uint32_t level);

    //  获取区域任务信息
    void regionCallBack(const hantewin_msgs::cleanRegion::ConstPtr &region_msg);

    // 设置工作区域边界
    void setBoundary(const geometry_msgs::PolygonStamped &boundary);

    // 计算工作区域的边界框
    void calculateWorkAreaBounds(double& min_x, double& min_y, double& max_x, double& max_y) const;

    // 转换边界到全局坐标系
    bool transformPolygon(const std::string& target_frame, const geometry_msgs::PolygonStamped& in_polygon, geometry_msgs::PolygonStamped& out_polygon);

    // 牛耕路径生成
    void generateBoustrophedonPath(std::vector<geometry_msgs::PoseStamped> &path, const geometry_msgs::PoseStamped &start);

    // 根据路径点计算并平滑朝向
    void updatePathOrientations(std::vector<geometry_msgs::PoseStamped> &path) const;

  };

};
#endif // 0
