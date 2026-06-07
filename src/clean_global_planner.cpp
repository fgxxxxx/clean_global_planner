// #include "clean_global_planner/coverage_planner.hpp"
#include <clean_global_planner/clean_global_planner.h>
#include <pluginlib/class_list_macros.h>
#include <visualization_msgs/Marker.h>
#include <hantewin_util/logsend/logsend.h>
#include <hantewin_util/common/common.h>
#include <hantewin_util/common/read_config.h>

// register this planner as a BaseGlobalPlanner plugin
PLUGINLIB_EXPORT_CLASS(clean_global_planner::CleanGlobalPlanner, nav_core::BaseGlobalPlanner)

namespace clean_global_planner
{
  CleanGlobalPlanner::CleanGlobalPlanner() : costmap_ros_(NULL), initialized_(false), costmap_(NULL), tf_listener_(NULL), dsrv_(NULL) {}

  CleanGlobalPlanner::CleanGlobalPlanner(std::string name, costmap_2d::Costmap2DROS *costmap_ros) : costmap_ros_(NULL), initialized_(false), costmap_(NULL), tf_listener_(NULL), dsrv_(NULL)
  {
    initialize(name, costmap_ros);
  }

  void CleanGlobalPlanner::initialize(std::string name, costmap_2d::Costmap2DROS *costmap_ros)
  {
    initialized_ = false;
    if (!initialized_)
    {
      costmap_ros_ = nullptr;
      costmap_ = nullptr;
      tf_listener_ = nullptr;
      if (dsrv_)
      {
        dsrv_.reset();
      }

      ROS_INFO("===>> CleanGlobalPlanner,  initialize <<====");
      ros::NodeHandle private_nh("~/" + name);
      ros::NodeHandle nh;

      costmap_ros_ = costmap_ros;
      costmap_ = costmap_ros_->getCostmap();
      tf_listener_ = new tf::TransformListener();
      origin_x_ = costmap_->getOriginX();
      origin_y_ = costmap_->getOriginY();
      map_width_ = costmap_->getSizeInMetersX();
      map_height_ = costmap_->getSizeInMetersY();
      resolution_ = costmap_->getResolution();
      global_frame_id = costmap_ros_->getGlobalFrameID();
      package_path = ros::package::getPath("clean_global_planner");


      std::string namespace_str = private_nh.getNamespace();
      ROS_INFO("costmap, origin_x: %f", origin_x_);
      ROS_INFO("costmap, origin_y: %f", origin_y_);
      ROS_INFO("costmap, map_width: %f", map_width_);
      ROS_INFO("costmap, map_height: %f", map_height_);
      ROS_INFO("costmap, resolution: %f", resolution_);
      ROS_INFO("costmap_ros, getGlobalFrameID: %s", global_frame_id.c_str());
      ROS_INFO("costmap_ros, namespace: %s", namespace_str.c_str());
      ROS_INFO("costmap_ros, packagepath: %s", package_path.c_str());

      // 加载参数
      private_nh.param("coverage_radius", coverage_radius_, 0.5);
      private_nh.param("safety_distance", safety_distance_, 0.1);
      private_nh.param("clean_factor", clean_factor_, 1.0);
      private_nh.param("is_receive_region", is_receive_region_, false);
      private_nh.param("has_boundary", has_boundary_, false);
      private_nh.param("use_shrink", use_shrink_, false);
      private_nh.param("static_obstacle_avoidance_first", static_obstacle_avoidance_first_, false);
      // 2026-03-25, HTW_TJ, new add
      grid_sub = nh.subscribe("map", 10, &CleanGlobalPlanner::gridCallback, this);

      region_sub_ = nh.subscribe<hantewin_msgs::cleanRegion>("/single_clean_region_info", 10, &CleanGlobalPlanner::regionCallBack, this);

      // 初始化发布器
      plan_pub_ = private_nh.advertise<nav_msgs::Path>("plan", 1, true);
      boundary_pub_ = nh.advertise<geometry_msgs::PolygonStamped>("coverage_boundary", 1, true);

      initialized_ = true;
      dsrv_ = boost::make_shared< dynamic_reconfigure::Server<clean_global_planner::CleanGlobalPlannerConfig> >(private_nh);
      dynamic_reconfigure::Server<clean_global_planner::CleanGlobalPlannerConfig>::CallbackType cb = boost::bind(&CleanGlobalPlanner::reconfigureCB, this, _1, _2);
      dsrv_->setCallback(cb);


      ROS_INFO("=== CleanGlobalPlanner, initialized successfully !!! ===");
    }
    else
      ROS_WARN("This planner has already been initialized... doing nothing");
  }

  void CleanGlobalPlanner::reconfigureCB(clean_global_planner::CleanGlobalPlannerConfig &config, uint32_t level)
  {
    // 启动时参数服务器内的参数
    coverage_radius_ = config.coverage_radius;
    safety_distance_ = config.safety_distance;
    clean_factor_ = config.clean_factor;
    is_receive_region_ = config.is_receive_region;
    has_boundary_ = config.has_boundary;
    use_shrink_ = config.use_shrink;
    static_obstacle_avoidance_first_ = config.static_obstacle_avoidance_first;

    // 默认参数，获取参数服务器中的参数，并传值
    std::string yaml_path = package_path + "/param/clean_params.yaml";
    hantewin::ReadConfig readConfig(yaml_path.c_str());
    std::map<std::string, std::string> paramMap = readConfig.readAllParam();
    paramMap["/CleanGlobalPlanner/coverage_radius"] = std::to_string(coverage_radius_);
    paramMap["/CleanGlobalPlanner/safety_distance"] = std::to_string(safety_distance_);
     paramMap["/CleanGlobalPlanner/clean_factor"] = std::to_string(clean_factor_);
    paramMap["/CleanGlobalPlanner/is_receive_region"] = is_receive_region_ == true ? "True" : "False";
    paramMap["/CleanGlobalPlanner/has_boundary"] = has_boundary_== true ? "True" : "False";
    paramMap["/CleanGlobalPlanner/use_shrink"] = use_shrink_== true ? "True" : "False";
    paramMap["/CleanGlobalPlanner/static_obstacle_avoidance_first"] = static_obstacle_avoidance_first_== true ? "True" : "False";

    // 将修改后的参数保存到参数文件中
    std::string nav_yaml_path = ros::package::getPath("navigation_bringup") + "/param/clean_params.yaml";
    hantewin::ReadConfig writeConfig(nav_yaml_path.c_str());
    if(writeConfig.writeAllParamString(paramMap))
    {
      ROS_INFO(" writeConfig success ...") ;
    }
    else
    {
      ROS_INFO(" writeConfig failed ...") ;
    }

    ROS_INFO("\033[32m === CleanGlobalPlanner, reconfigureCB === \033[0m");
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, coverage_radius: %f \033[0m", coverage_radius_);
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, safety_distance: %f \033[0m", safety_distance_);
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, clean_factor: %f \033[0m", clean_factor_);
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, is_receive_region: %d \033[0m", is_receive_region_);
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, has_boundary: %d \033[0m", has_boundary_);
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, use_shrink_: %d \033[0m", use_shrink_);
    ROS_INFO("\033[32m CleanGlobalPlanner, reconfigureCB, static_obstacle_avoidance_first_: %d \033[0m", static_obstacle_avoidance_first_);
    ROS_INFO("\033[32m ======\033[0m");
  }

  bool CleanGlobalPlanner::makePlan(const geometry_msgs::PoseStamped &start, const geometry_msgs::PoseStamped &goal, std::vector<geometry_msgs::PoseStamped> &plan)
  {
    ROS_INFO("===>> CleanGlobalPlanner,  makePlan <<===");
    // 是否初始化
    if (!initialized_)
    {
      ROS_ERROR("Planner has not been initialized");
      return false;
    }

    // 接收到区域信息
    if (!is_receive_region_)
    {
      ROS_ERROR("No region info, can not make path in one region !");
      return false;
    }

    // 区域信息是否合理
    if (!has_boundary_)
    {
      ROS_ERROR("No work area boundary defined");
      return false;
    }
    plan.clear();

    std::vector<geometry_msgs::PoseStamped> full_path;
    generateBoustrophedonPath(full_path, start);

    if (full_path.empty()) {
        ROS_ERROR("牛耕路径生成失败！");
        return false;
    }

    // 步骤1：找到离当前起点最近的路径点
    int nearest_idx = 0;
    double min_dist = INFINITY;
    for (int i = 0; i < full_path.size(); ++i) {
        double dx = full_path[i].pose.position.x - start.pose.position.x;
        double dy = full_path[i].pose.position.y - start.pose.position.y;
        double dist = hypot(dx, dy);
        if (dist < min_dist) {
            min_dist = dist;
            nearest_idx = i;
        }
    }
    ROS_INFO("找到最近路径点, 索引：%d, 距离：%f", nearest_idx, min_dist);

    // 步骤2：构建最终路径
    std::vector<geometry_msgs::PoseStamped> final_path;

    for (int i = 0; i < full_path.size(); ++i) {
        final_path.push_back(full_path[i]);
    }
    
    // 步骤3：优化路径朝向，确保平滑过渡
    for (int i = 0; i < final_path.size(); ++i) {
        // 对于每个点，计算其前进方向
        if (i < final_path.size() - 1) {
            double dx = final_path[i+1].pose.position.x - final_path[i].pose.position.x;
            double dy = final_path[i+1].pose.position.y - final_path[i].pose.position.y;
            double yaw = atan2(dy, dx);
            final_path[i].pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
        } else if (i > 0) {
            // 最后一个点保持前一个点的方向
            final_path[i].pose.orientation = final_path[i-1].pose.orientation;
        }
    }

    // 步骤4：添加额外的平滑处理
    // 对方向进行平滑滤波，避免急转弯
    for (int i = 1; i < final_path.size() - 1; ++i) {
        double yaw_prev = tf::getYaw(final_path[i-1].pose.orientation);
        double yaw_current = tf::getYaw(final_path[i].pose.orientation);
        double yaw_next = tf::getYaw(final_path[i+1].pose.orientation);

        // 计算角度差异
        double diff1 = angles::shortest_angular_distance(yaw_prev, yaw_current);
        double diff2 = angles::shortest_angular_distance(yaw_current, yaw_next);

        // 如果角度变化太大，进行平滑处理
        if (fabs(diff1) > M_PI/4 || fabs(diff2) > M_PI/4) {
            double smoothed_yaw = yaw_prev + diff1 * 0.5 + diff2 * 0.3;
            final_path[i].pose.orientation = tf::createQuaternionMsgFromYaw(smoothed_yaw);
        }
    }

    plan = final_path;

    // 发布可视化路径
    if (!plan.empty())
    {
      auto& last_pose = plan.back();
      double dx = last_pose.pose.position.x - goal.pose.position.x;
      double dy = last_pose.pose.position.y - goal.pose.position.y;
      ROS_INFO("路径终点与目标点距离: %f", sqrt(dx*dx + dy*dy));
      nav_msgs::Path path;
      path.header.frame_id = global_frame_id;
      path.header.stamp = ros::Time::now();
      path.poses = plan;
      plan_pub_.publish(path);
    }

    return true;
  }
  
  void CleanGlobalPlanner::gridCallback(const nav_msgs::OccupancyGridConstPtr& msg)
  {
    original_grid = *msg; // 保存原始地图


  }

  // HTW_FGX, new add, 调用全覆盖算法规划
  void CleanGlobalPlanner::generateBoustrophedonPath(std::vector<geometry_msgs::PoseStamped> &path, const geometry_msgs::PoseStamped &start) {

    // 1. 计算工作区域边界
    double min_x, min_y, max_x, max_y;
    calculateWorkAreaBounds(min_x, min_y, max_x, max_y);

    // 边界有效性检查
    if (max_x <= min_x || max_y <= min_y) {
        ROS_ERROR("工作区域边界无效！min_x: %f, max_x: %f, min_y: %f, max_y: %f",
                 min_x, max_x, min_y, max_y);
        return;
    }

    // 2. 创建二值地图（原始工作区域）
    int width = static_cast<int>((max_x - min_x) / resolution_ + 0.5);
    int height = static_cast<int>((max_y - min_y) / resolution_ + 0.5);

    if (width <= 0 || height <= 0) {
        ROS_ERROR("地图尺寸无效！width: %d, height: %d", width, height);
        return;
    }

    cv::Mat clean_map = cv::Mat::zeros(height, width, CV_8UC1);

    // 3. 绘制原始工作区域多边形
    std::vector<std::vector<cv::Point>> polygon_points(1);
    for (const auto& pt : t_region) {
        int px = static_cast<int>((pt.x - min_x) / resolution_);
        int py = height - 1 - static_cast<int>((pt.y - min_y) / resolution_);

        px = std::max(0, std::min(px, width-1));
        py = std::max(0, std::min(py, height-1));

        polygon_points[0].emplace_back(px, py);
    }

    // 确保多边形闭合
    if (polygon_points[0].front() != polygon_points[0].back()) {
        polygon_points[0].push_back(polygon_points[0].front());
    }

    // 4. 填充原始工作区域（255=可通行，0=不可通行）
    cv::fillPoly(clean_map, polygon_points, cv::Scalar(255));
    
    // 5. 如果需要收缩 则通过反转+膨胀实现边界向内收缩
    if(use_shrink_){
      int shrink_pixels = 1;
      ROS_INFO("收缩像素个数: %d", shrink_pixels);
      if (shrink_pixels > 0) {
          // 将最外圈设为0，确保膨胀时边缘会收缩
          if (!clean_map.empty()) {
              for (int i = 0; i < width; ++i) {
                  clean_map.at<uchar>(0, i) = 0;          // 第一行
                  clean_map.at<uchar>(height-1, i) = 0;   // 最后一行
              }
              for (int i = 0; i < height; ++i) {
                  clean_map.at<uchar>(i, 0) = 0;          // 第一列
                  clean_map.at<uchar>(i, width-1) = 0;    // 最后一列
              }
          }
  
          // 二值反转（让可通行区域变为0，便于膨胀障碍物区域）
          cv::Mat inverted_map;
          cv::bitwise_not(clean_map, inverted_map);
  
          // 对反转后的图像膨胀（障碍物区域扩大，即工作区域缩小）
          cv::Mat dilated_map;
          cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE,
              cv::Size(shrink_pixels*2 + 1, shrink_pixels*2 + 1));
          cv::dilate(inverted_map, dilated_map, kernel);
  
          // 再次反转，还原为原始二值图
          cv::bitwise_not(dilated_map, clean_map);
      }
    }

    // 6. 标记实际障碍物及安全距离
    int safety_cells = static_cast<int>(safety_distance_ / resolution_);
    if(static_obstacle_avoidance_first_){
      ROS_INFO("static obstacle avoidance first is %d", static_obstacle_avoidance_first_);
      unsigned int mx, my;
      for (int y = 0; y < clean_map.rows; ++y) {
          for (int x = 0; x < clean_map.cols; ++x) {
              if (clean_map.at<uchar>(y, x) == 255) {
                  double wx = x * resolution_ + min_x;
                  double wy = (height-1-y) * resolution_ + min_y;
                  
                  if (costmap_->worldToMap(wx, wy, mx, my)) {
                      unsigned char cost = costmap_->getCost(mx, my);
                      if (cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
                          for (int dy = -safety_cells; dy <= safety_cells; ++dy) {
                              for (int dx = -safety_cells; dx <= safety_cells; ++dx) {
                                  int nx = x + dx;
                                  int ny = y + dy;
                                  if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                                      clean_map.at<uchar>(ny, nx) = 0;
                                  }
                              }
                          }
                      }
                  }
              }
          }
      }
    }

    // 保存处理后的地图用于验证
    cv::imwrite("/home/hantewin/hbox/hbox_ws/clean_map_final.png", clean_map);

    // 7. 执行覆盖率路径规划（基于收缩后的区域）
    int robot_radius_pixels = static_cast<int>(coverage_radius_ / resolution_);
    int clean_pixels = robot_radius_pixels * clean_factor_;
    std::deque<coverageplanner::Point2D> coverage_path = coverage_planner_.planner(clean_map, robot_radius_pixels, clean_pixels);
    
    // 8. 空路径兜底直接返回一个当前点
    if (coverage_path.empty()) {
        ROS_WARN("Coverage planner returned empty path; injecting 3-point fallback with 1 cm spacing.");
        const double d = 0.01;          // 1 cm
        for (int i = 0; i < 3; ++i) {
            geometry_msgs::PoseStamped p;
            p.header.frame_id = global_frame_id;
            p.header.stamp = ros::Time::now();
            p.pose.position.x = start.pose.position.x + i * d;
            p.pose.position.y = start.pose.position.y;
            p.pose.position.z = 0;
            p.pose.orientation = tf::createQuaternionMsgFromYaw(0);
            path.push_back(p);
        }
        return;
    }

    // 9. 转换路径到世界坐标系
    for (const auto& pt : coverage_path) {
        geometry_msgs::PoseStamped pose;
        pose.header.frame_id = global_frame_id;
        pose.header.stamp = ros::Time::now();

        pose.pose.position.x = pt.x * resolution_ + min_x;
        pose.pose.position.y = (height-1-pt.y) * resolution_ + min_y;
        pose.pose.position.z = 0;

        path.push_back(pose);
    }

    // 10. 计算路径点朝向
    for (size_t i = 0; i < path.size(); ++i) {
        double yaw = 0;
        if (i < path.size() - 1) {
            double dx = path[i+1].pose.position.x - path[i].pose.position.x;
            double dy = path[i+1].pose.position.y - path[i].pose.position.y;
            yaw = std::atan2(dy, dx);
        }
        path[i].pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    }
  }

  void CleanGlobalPlanner::regionCallBack(const hantewin_msgs::cleanRegion::ConstPtr &region_msg)
  {
    ROS_INFO("CleanGlobalPlanner, regionCallBack, receiver region ===>>>");
    region_info = *region_msg;
    clean_mode = region_msg->mode;
    clean_id = region_info.id;
    clean_type = region_info.type;

    ROS_INFO("regionCallBack, clean region id: %s", clean_id.c_str());
    ROS_INFO("regionCallBack, clean region type: %d", clean_type);
    ROS_INFO("regionCallBack, clean region mode: %d", clean_mode);

    int region_points_size = region_info.points.size();
    if (region_points_size < 4)
    {
      ROS_WARN("the region have points numbers lower 4");
      return;
    }

    geometry_msgs::PolygonStamped polygon_msgs;
    polygon_msgs.header.frame_id = "map";
    polygon_msgs.header.stamp = ros::Time::now();
    std::vector<geometry_msgs::Point32> points;


    // 2025-08-14, HTW_TJ, new add
    std::vector<fPoint_t>().swap(t_region) ;
    fPoint_t fpt;

    geometry_msgs::Point32 pt32;
    geometry_msgs::Point32 pt32_center;
    pt32_center.x = 0;
    pt32_center.y = 0;
    for (int i = 0; i < region_points_size; i++)
    {
      pt32_center.x = pt32_center.x + (float)region_info.points[i].x;
      pt32_center.y = pt32_center.y + (float)region_info.points[i].y;
    }
    pt32_center.x /= (region_points_size * 1.0);
    pt32_center.y /= (region_points_size * 1.0);

    // 2025-08-14, HTW_TJ, new add
    for(int i = 0; i < region_points_size; i++)
    {
      double dx =  (float)region_info.points[i].x - pt32_center.x;
      double dy =  (float)region_info.points[i].y - pt32_center.y;
      double angle = std::atan2(dy, dx+0.001);
      double dist = std::hypot(dy, dx);
      pt32.x = region_info.points[i].x = pt32_center.x + dist * std::cos(angle);
      pt32.y = region_info.points[i].y = pt32_center.y + dist * std::sin(angle);
      points.push_back(pt32);

      // 2025-08-14, HTW_TJ, new add
      fpt.x = pt32.x;
      fpt.y = pt32.y;
      t_region.push_back(fpt);
    }
    polygon_msgs.polygon.points = points; // 注入点集
    std::vector<geometry_msgs::Point32>().swap(points);
    setBoundary(polygon_msgs);

    is_receive_region_ = true;
    ROS_INFO("is_receive_region is true !");
    ROS_INFO("<<<===");
  }

  void CleanGlobalPlanner::setBoundary(const geometry_msgs::PolygonStamped &boundary)
  {
    boundary_ = boundary;
    // 转换边界到全局坐标系
    geometry_msgs::PolygonStamped global_boundary;
    if (transformPolygon(global_frame_id, boundary_, global_boundary))
    {
      boundary_ = global_boundary;
      has_boundary_ = true;

      // 发布可视化边界
      boundary_pub_.publish(boundary_);
      ROS_INFO("Work area boundary set with %d points", (int)boundary_.polygon.points.size());
    }
    else
    {
      has_boundary_ = false;
    }
  }

  void CleanGlobalPlanner::calculateWorkAreaBounds(double &min_x, double &min_y, double &max_x, double &max_y) const
  {
    if (boundary_.polygon.points.empty())
    {
      // 如果没有设置边界，使用整个地图
      min_x = costmap_->getOriginX();
      min_y = costmap_->getOriginY();
      max_x = min_x + costmap_->getSizeInMetersX();
      max_y = min_y + costmap_->getSizeInMetersY();
      return;
    }

    // 计算边界框
    min_x = max_x = boundary_.polygon.points[0].x;
    min_y = max_y = boundary_.polygon.points[0].y;

    for (const auto &point : boundary_.polygon.points)
    {
      min_x = std::min(min_x, (double)point.x);
      max_x = std::max(max_x, (double)point.x);
      min_y = std::min(min_y, (double)point.y);
      max_y = std::max(max_y, (double)point.y);
    }
  }

  bool CleanGlobalPlanner::transformPolygon(const std::string &target_frame, const geometry_msgs::PolygonStamped &in_polygon, geometry_msgs::PolygonStamped &out_polygon)
  {
    if (in_polygon.header.frame_id == target_frame)
    {
      out_polygon = in_polygon;
      return true;
    }

    try
    {
      // 获取变换
      tf::StampedTransform transform;
      tf_listener_->lookupTransform(target_frame, in_polygon.header.frame_id, in_polygon.header.stamp, transform);

      // 设置输出多边形头信息
      out_polygon.header.frame_id = target_frame;
      out_polygon.header.stamp = in_polygon.header.stamp;
      out_polygon.polygon.points.clear();

      // 转换每个点
      for (const auto &point : in_polygon.polygon.points)
      {
        // 创建TF点
        tf::Point tf_point;
        tf_point.setX(point.x);
        tf_point.setY(point.y);
        tf_point.setZ(point.z);

        // 应用变换
        tf_point = transform * tf_point;

        // 转换回geometry_msgs类型
        geometry_msgs::Point32 transformed_point;
        transformed_point.x = tf_point.x();
        transformed_point.y = tf_point.y();
        transformed_point.z = tf_point.z();

        out_polygon.polygon.points.push_back(transformed_point);
      }

      return true;
    }
    catch (tf::TransformException &ex)
    {
      ROS_ERROR("Failed to transform polygon from '%s' to '%s': %s", in_polygon.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  bool CleanGlobalPlanner::transformPose(const std::string &target_frame, const geometry_msgs::PoseStamped &in_pose, geometry_msgs::PoseStamped &out_pose) const
  {
    if (in_pose.header.frame_id == target_frame)
    {
      out_pose = in_pose;
      return true;
    }

    try
    {
      tf_listener_->waitForTransform(target_frame, in_pose.header.frame_id, in_pose.header.stamp, ros::Duration(1.0));
      tf_listener_->transformPose(target_frame, in_pose, out_pose);
      return true;
    }
    catch (tf::TransformException &ex)
    {
      ROS_ERROR("TF transform failed: %s", ex.what());
      return false;
    }
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // 解析CSV行数据
  geometry_msgs::PoseStamped CleanGlobalPlanner::parseCSVLine(const std::string &line)
  {
    std::istringstream ss(line);
    std::string token;
    std::vector<double> values;

    while (std::getline(ss, token, ','))
    {
      try
      {
        values.push_back(std::stod(token));
      }
      catch (...)
      {
        ROS_WARN("Invalid data format: %s", token.c_str());
      }
    }

    geometry_msgs::PoseStamped pose;
    if (values.size() >= 7)
    {
      pose.pose.position.x = values[1];
      pose.pose.position.y = values[2];
      pose.pose.position.z = values[3];
      pose.pose.orientation.x = values[4];
      pose.pose.orientation.y = values[5];
      pose.pose.orientation.z = values[6];
      pose.pose.orientation.w = values[7];
    }
    return pose;
  }

};
