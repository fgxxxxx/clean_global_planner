/**
 * @author lijun
 * @date 2025-1-1
 * @brief Coverage Path Planning Using BCD Algorithm
 */
#include "clean_global_planner/coverage_planner.hpp"
#include <ros/ros.h>
#include <hantewin_util/logsend/logsend.h>
#include <climits>
#include <cmath>

namespace coverageplanner
{
    // 覆盖路径规划器
    // 覆盖路径规划器
    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1全局双方向试算选择"
    std::deque<Point2D> CoveragePlanner::planner(const cv::Mat &clean_map, int robot_radius, int clean_distance)
    {
        if (clean_map.empty())
        {
            ROS_ERROR("Error, clean map is empty!");
            return std::deque<Point2D>();
        }

        ros::NodeHandle private_nh("~");
        std::string bcd_direction_mode;
        private_nh.param<std::string>("bcd_direction_mode", bcd_direction_mode, std::string("auto"));
        std::string namespaced_bcd_direction_mode;
        if (private_nh.getParam("clean_global_planner/bcd_direction_mode", namespaced_bcd_direction_mode))
        {
            bcd_direction_mode = namespaced_bcd_direction_mode;
        }
        if (bcd_direction_mode != "auto" &&
            bcd_direction_mode != "original" &&
            bcd_direction_mode != "rotated_90")
        {
            ROS_WARN("[BCD Direction Mode] invalid mode: %s, fallback to auto", bcd_direction_mode.c_str());
            bcd_direction_mode = "auto";
        }

        ROS_INFO("[BCD Direction Mode] mode: %s", bcd_direction_mode.c_str());

        auto printFinalPathResult = [](const DirectionPlanningResult &result)
        {
            ROS_INFO("[Selected Direction]");
            ROS_INFO("selected: %s", result.direction_name.c_str());
            ROS_INFO("reason: forced by bcd_direction_mode");
            ROS_INFO("[Final Path In Original Map]");
            ROS_INFO("total_boustrophedon_turns: %d", result.total_boustrophedon_turns);
            ROS_INFO("total_direction_turns: %d", result.total_direction_turns);
            ROS_INFO("breakpoints: %d", result.consistency.breakpoints);
            ROS_INFO("duplicates: %d", result.consistency.duplicates);
            ROS_INFO("path.size(): %zu", result.path.size());
        };

        cv::Mat1b original_map = clean_map.clone();
        cv::threshold(original_map, original_map, 128, 255, cv::THRESH_BINARY);

        if (bcd_direction_mode == "original")
        {
            ROS_INFO("[Phase1] Starting original-direction coverage path planning.");
            DirectionPlanningResult original_result =
                runSingleDirectionPlanning(original_map, robot_radius, clean_distance, false, "original");

            printDirectionPlanningResult(original_result);

            if (!original_result.success)
            {
                ROS_ERROR("[Phase1] Original direction planning failed. Return empty path.");
                return std::deque<Point2D>();
            }

            printFinalPathResult(original_result);
            return original_result.path;
        }

        if (bcd_direction_mode == "rotated_90")
        {
            ROS_INFO("[Phase1] Starting rotated_90-direction coverage path planning.");
            cv::Mat rotated_map = rotateMapClockwise90(original_map);
            DirectionPlanningResult rotated_result =
                runSingleDirectionPlanning(rotated_map, robot_radius, clean_distance, true, "rotated_90");

            if (rotated_result.success)
            {
                rotated_result.path = transformRotatedPathToOriginal(rotated_result.path, original_map.rows);
                rotated_result.total_direction_turns = countDirectionTurns(rotated_result.path);
                rotated_result.consistency = evaluatePathConsistency(rotated_result.path);
            }

            printDirectionPlanningResult(rotated_result);

            if (!rotated_result.success)
            {
                ROS_ERROR("[Phase1] Rotated_90 direction planning failed. Return empty path.");
                return std::deque<Point2D>();
            }

            printFinalPathResult(rotated_result);
            return rotated_result.path;
        }

        ROS_INFO("[Phase1] Starting dual-direction coverage path planning.");

        DirectionPlanningResult original_result =
            runSingleDirectionPlanning(original_map, robot_radius, clean_distance, false, "original");

        cv::Mat rotated_map = rotateMapClockwise90(original_map);
        DirectionPlanningResult rotated_result =
            runSingleDirectionPlanning(rotated_map, robot_radius, clean_distance, true, "rotated_90");

        if (rotated_result.success)
        {
            rotated_result.path = transformRotatedPathToOriginal(rotated_result.path, original_map.rows);
            rotated_result.total_direction_turns = countDirectionTurns(rotated_result.path);
            rotated_result.consistency = evaluatePathConsistency(rotated_result.path);
        }

        printDirectionPlanningResult(original_result);
        printDirectionPlanningResult(rotated_result);

        DirectionPlanningResult selected_result = original_result;
        DirectionPlanningResult other_result = rotated_result;

        if (isBetterPlanningResult(rotated_result, original_result))
        {
            selected_result = rotated_result;
            other_result = original_result;
        }

        if (!selected_result.success)
        {
            ROS_ERROR("[Phase1] Both original and rotated planning failed. Return empty path.");
            return std::deque<Point2D>();
        }

        ROS_INFO("[Selected Direction]");
        ROS_INFO("selected: %s", selected_result.direction_name.c_str());
        ROS_INFO("reason: %s", buildSelectionReason(selected_result, other_result).c_str());

        ROS_INFO("[Final Path In Original Map]");
        ROS_INFO("total_boustrophedon_turns: %d", selected_result.total_boustrophedon_turns);
        ROS_INFO("total_direction_turns: %d", selected_result.total_direction_turns);
        ROS_INFO("breakpoints: %d", selected_result.consistency.breakpoints);
        ROS_INFO("duplicates: %d", selected_result.consistency.duplicates);
        ROS_INFO("path.size(): %zu", selected_result.path.size());

        return selected_result.path;

#if 0
        // 2026-05-06， HTW_CJY, old code reserved  "ROS基础版单方向规划流程，Phase 1 已改为双方向试算选择"

        if (clean_map.empty())
        {
            ROS_ERROR("Error, clean map is empty!");
            return std::deque<Point2D>();
        }
        else
        {
            ROS_INFO("Starting coverage path planning...");
            cv::Mat1b map = clean_map.clone();
            cv::threshold(map, map, 128, 255, cv::THRESH_BINARY);

            std::vector<std::vector<cv::Point>> wall_contours;
            std::vector<std::vector<cv::Point>> obstacle_contours;

            ROS_INFO("Step 1: Extracting contours...");
            extractContours(map, wall_contours, obstacle_contours, robot_radius);
            
            ROS_INFO("Wall contours: %zu, Obstacle contours: %zu", wall_contours.size(), obstacle_contours.size());
            
            // 2025-12-04， HTW_FGX, new add  检查轮廓提取结果
            if (wall_contours.empty())
            {
                ROS_ERROR("[Planner] Failed to extract wall contours!");
                return std::deque<Point2D>();
            }

            if (wall_contours.front().empty())
            {
                ROS_ERROR("[Planner] Wall contour is empty!");
                return std::deque<Point2D>();
            }

            ROS_INFO("Step 2: Constructing obstacles and wall...");
            PolygonList obstacles = constructObstacles(map, obstacle_contours);
            Polygon wall = constructWall(map, wall_contours.front());

            ROS_INFO("Step 3: Building cell graph...");
            std::vector<CellNode> cell_graph = constructCellGraph(map, wall_contours,
                                                                obstacle_contours, wall, obstacles);

            // 2026-04-12, HTW_FGX, new add, clear invalid cell
            int valid_count = cleanInvalidCells(cell_graph);
            
            // 2025-12-04， HTW_FGX, new add 检查cell_graph
            if (valid_count == 0)
            {
                ROS_ERROR("[Planner] No invalid cells generated! Cannot proceed with path planning.");
                CellNode default_cell;
                default_cell.cellIndex = 0;
                
                // 使用wall_contour创建cell
                int min_x = INT_MAX, max_x = INT_MIN, min_y = INT_MAX, max_y = INT_MIN;
                for (const auto& p : wall_contours.front()) {
                    min_x = std::min(min_x, p.x);
                    max_x = std::max(max_x, p.x);
                    min_y = std::min(min_y, p.y);
                    max_y = std::max(max_y, p.y);
                }
                
                for (int x = min_x; x <= max_x; x++) {
                    default_cell.ceiling.emplace_back(Point2D(x, min_y));
                    default_cell.floor.emplace_back(Point2D(x, max_y));
                }
                
                cell_graph.push_back(default_cell);
                ROS_INFO("Create a default cell success.");
            }
            
            if (valid_count < (int)cell_graph.size())
            {
                ROS_WARN("[Planner] Removed %zu invalid cells, remaining %d valid cells",
                         cell_graph.size() - valid_count, valid_count);
            }

            // 确保第一个单元有有效的点
            if (cell_graph.front().ceiling.empty() || cell_graph.front().floor.empty())
            {
                ROS_ERROR("[Planner] First cell has invalid geometry!");
                return std::deque<Point2D>();
            }

            Point2D start = cell_graph.front().ceiling.front();

            ROS_INFO("Step 4: Performing static path planning...");
            std::deque<std::deque<Point2D>> original_planning_path =
                staticPathPlanning(cell_graph, start, clean_distance);

            ROS_INFO("Step 5: Filtering trajectory...");
            std::deque<Point2D> path = filterTrajectory(original_planning_path);

            ROS_INFO("Planning completed. Total path points: %zu", path.size());
            return path;
        }
    
#endif
    }
    


    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1单方向规划试算"
    CoveragePlanner::DirectionPlanningResult CoveragePlanner::runSingleDirectionPlanning(
        const cv::Mat &input_map,
        int robot_radius,
        int clean_distance,
        bool is_rotated,
        const std::string &direction_name)
    {
        DirectionPlanningResult result;
        result.is_rotated = is_rotated;
        result.direction_name = direction_name;
        result.success = false;

        if (input_map.empty())
        {
            ROS_ERROR("[Phase1][%s] Input map is empty.", direction_name.c_str());
            return result;
        }

        ROS_INFO("[Phase1][%s] Starting single direction planning.", direction_name.c_str());

        cv::Mat1b map = input_map.clone();
        cv::threshold(map, map, 128, 255, cv::THRESH_BINARY);

        std::vector<std::vector<cv::Point>> wall_contours;
        std::vector<std::vector<cv::Point>> obstacle_contours;

        ROS_INFO("[Phase1][%s] Step 1: Extracting contours.", direction_name.c_str());
        extractContours(map, wall_contours, obstacle_contours, robot_radius);
        ROS_INFO("[Phase1][%s] Wall contours: %zu, Obstacle contours: %zu",
                 direction_name.c_str(), wall_contours.size(), obstacle_contours.size());

        // 2025-12-04， HTW_FGX, new add  检查轮廓提取结果
        if (wall_contours.empty())
        {
            ROS_ERROR("[Phase1][%s] Failed to extract wall contours!", direction_name.c_str());
            return result;
        }

        if (wall_contours.front().empty())
        {
            ROS_ERROR("[Phase1][%s] Wall contour is empty!", direction_name.c_str());
            return result;
        }

        ROS_INFO("[Phase1][%s] Step 2: Constructing obstacles and wall.", direction_name.c_str());
        PolygonList obstacles = constructObstacles(map, obstacle_contours);
        Polygon wall = constructWall(map, wall_contours.front());

        ROS_INFO("[Phase1][%s] Step 3: Building cell graph.", direction_name.c_str());
        std::vector<CellNode> cell_graph = constructCellGraph(map, wall_contours,
                                                              obstacle_contours, wall, obstacles);

        // 2026-04-12, HTW_FGX, new add, clear invalid cell
        int valid_count = cleanInvalidCells(cell_graph);

        // 2025-12-04， HTW_FGX, new add 检查cell_graph
        if (valid_count == 0)
        {
            ROS_ERROR("[Phase1][%s] No invalid cells generated! Try to create default cell.", direction_name.c_str());
            CellNode default_cell;
            default_cell.cellIndex = 0;

            // 使用wall_contour创建cell
            int min_x = INT_MAX, max_x = INT_MIN, min_y = INT_MAX, max_y = INT_MIN;
            for (const auto &p : wall_contours.front())
            {
                min_x = std::min(min_x, p.x);
                max_x = std::max(max_x, p.x);
                min_y = std::min(min_y, p.y);
                max_y = std::max(max_y, p.y);
            }

            if (min_x != INT_MAX && max_x != INT_MIN && min_y != INT_MAX && max_y != INT_MIN)
            {
                for (int x = min_x; x <= max_x; x++)
                {
                    default_cell.ceiling.emplace_back(Point2D(x, min_y));
                    default_cell.floor.emplace_back(Point2D(x, max_y));
                }

                cell_graph.clear();
                cell_graph.push_back(default_cell);
                valid_count = 1;
                ROS_INFO("[Phase1][%s] Create a default cell success.", direction_name.c_str());
            }
        }

        if (valid_count < (int)cell_graph.size())
        {
            ROS_WARN("[Phase1][%s] Removed %zu invalid cells, remaining %d valid cells",
                     direction_name.c_str(), cell_graph.size() - valid_count, valid_count);
        }

        if (cell_graph.empty())
        {
            ROS_ERROR("[Phase1][%s] Cell graph is empty after cleanup.", direction_name.c_str());
            return result;
        }

        // 确保第一个单元有有效的点
        if (cell_graph.front().ceiling.empty() || cell_graph.front().floor.empty())
        {
            ROS_ERROR("[Phase1][%s] First cell has invalid geometry!", direction_name.c_str());
            return result;
        }

        Point2D start = cell_graph.front().ceiling.front();

        ROS_INFO("[Phase1][%s] Step 4: Performing static path planning.", direction_name.c_str());
        std::deque<std::deque<Point2D>> original_planning_path =
            staticPathPlanning(cell_graph, start, clean_distance, result.total_boustrophedon_turns);

        ROS_INFO("[Phase1][%s] Step 5: Filtering trajectory.", direction_name.c_str());
        result.path = filterTrajectory(original_planning_path);

        result.total_direction_turns = countDirectionTurns(result.path);
        result.consistency = evaluatePathConsistency(result.path);
        result.success = !result.path.empty();

        ROS_INFO("[Phase1][%s] Planning completed. Total path points: %zu",
                 direction_name.c_str(), result.path.size());

        return result;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1地图顺时针旋转90度"
    cv::Mat CoveragePlanner::rotateMapClockwise90(const cv::Mat &src) const
    {
        cv::Mat dst;
        if (src.empty())
        {
            return dst;
        }

        cv::rotate(src, dst, cv::ROTATE_90_CLOCKWISE);
        return dst;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1旋转路径点映射回原图坐标"
    Point2D CoveragePlanner::mapRotatedPointToOriginal(const Point2D &rotated_point, int original_rows) const
    {
        return Point2D(rotated_point.y, original_rows - 1 - rotated_point.x);
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1旋转路径整体映射回原图坐标"
    std::deque<Point2D> CoveragePlanner::transformRotatedPathToOriginal(
        const std::deque<Point2D> &rotated_path,
        int original_rows) const
    {
        std::deque<Point2D> original_path;
        original_path.clear();

        for (const auto &point : rotated_path)
        {
            original_path.emplace_back(mapRotatedPointToOriginal(point, original_rows));
        }

        return original_path;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1双方向规划结果优劣比较"
    bool CoveragePlanner::isBetterPlanningResult(
        const DirectionPlanningResult &candidate,
        const DirectionPlanningResult &current_best) const
    {
        if (candidate.success != current_best.success)
        {
            return candidate.success;
        }

        if (!candidate.success && !current_best.success)
        {
            return false;
        }

        if (candidate.consistency.breakpoints != current_best.consistency.breakpoints)
        {
            return candidate.consistency.breakpoints < current_best.consistency.breakpoints;
        }

        if (candidate.consistency.duplicates != current_best.consistency.duplicates)
        {
            return candidate.consistency.duplicates < current_best.consistency.duplicates;
        }

        if (candidate.total_direction_turns != current_best.total_direction_turns)
        {
            return candidate.total_direction_turns < current_best.total_direction_turns;
        }

        if (candidate.total_boustrophedon_turns != current_best.total_boustrophedon_turns)
        {
            return candidate.total_boustrophedon_turns < current_best.total_boustrophedon_turns;
        }

        return candidate.path.size() < current_best.path.size();
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1生成方向选择原因"
    std::string CoveragePlanner::buildSelectionReason(
        const DirectionPlanningResult &selected,
        const DirectionPlanningResult &other) const
    {
        if (selected.success && !other.success)
        {
            return "selected direction succeeded while the other direction failed";
        }

        if (!selected.success && !other.success)
        {
            return "both directions failed";
        }

        if (selected.consistency.breakpoints != other.consistency.breakpoints)
        {
            return "fewer breakpoints";
        }

        if (selected.consistency.duplicates != other.consistency.duplicates)
        {
            return "fewer duplicates";
        }

        if (selected.total_direction_turns != other.total_direction_turns)
        {
            return "fewer total_direction_turns";
        }

        if (selected.total_boustrophedon_turns != other.total_boustrophedon_turns)
        {
            return "fewer total_boustrophedon_turns";
        }

        if (selected.path.size() != other.path.size())
        {
            return "shorter path.size";
        }

        return "same evaluation cost, keep original priority";
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1打印方向试算结果"
    void CoveragePlanner::printDirectionPlanningResult(const DirectionPlanningResult &result) const
    {
        ROS_INFO("[Direction: %s]", result.direction_name.c_str());
        ROS_INFO("success: %s", result.success ? "true" : "false");
        ROS_INFO("total_boustrophedon_turns: %d", result.total_boustrophedon_turns);
        ROS_INFO("total_direction_turns: %d", result.total_direction_turns);
        ROS_INFO("breakpoints: %d", result.consistency.breakpoints);
        ROS_INFO("duplicates: %d", result.consistency.duplicates);
        ROS_INFO("path.size(): %zu", result.path.size());
    }

    int CoveragePlanner::cleanInvalidCells(std::vector<CellNode>& cell_graph)
    {
        if (cell_graph.empty())
        {
            ROS_WARN("[cleanInvalidCells] Cell graph is empty, nothing to clean");
            return 0;
        }
        
        // 标记需要删除的cell
        std::vector<bool> to_delete(cell_graph.size(), false);
        int invalid_count = 0;
        
        // 找出所有无效的cell
        for (size_t i = 0; i < cell_graph.size(); ++i)
        {
            bool is_invalid = false;
            if (cell_graph[i].ceiling.empty() || cell_graph[i].floor.empty())
            {
                ROS_ERROR("[cleanInvalidCells] Cell %zu has invalid geometry (empty ceiling/floor)!", i);
                is_invalid = true;
            }
            else if (cell_graph[i].ceiling.size() != cell_graph[i].floor.size())
            {
                ROS_ERROR("[cleanInvalidCells] Cell %zu ceiling size (%zu) != floor size (%zu)",
                          i, cell_graph[i].ceiling.size(), cell_graph[i].floor.size());
                is_invalid = true;
            }
            
            if (is_invalid)
            {
                to_delete[i] = true;
                invalid_count++;
                ROS_WARN("[cleanInvalidCells] Marking cell %zu for deletion", i);
            }
        }
        
        if (invalid_count == 0)
        {
            ROS_INFO("[cleanInvalidCells] No invalid cells found");
            return cell_graph.size();
        }
        
        ROS_WARN("[cleanInvalidCells] Found %d invalid cells out of %zu total cells", 
                 invalid_count, cell_graph.size());
        
        // 创建新旧索引的映射
        std::vector<int> old_to_new(cell_graph.size(), -1);
        std::vector<CellNode> cleaned_graph;
        
        // 操作1复制有效的cell并建立索引映射
        for (size_t i = 0; i < cell_graph.size(); ++i)
        {
            if (!to_delete[i])
            {
                old_to_new[i] = cleaned_graph.size();
                CellNode new_cell = cell_graph[i];
                new_cell.cellIndex = cleaned_graph.size();  // 更新索引
                new_cell.neighbor_indices.clear();  // 清空邻居后续重新构建
                cleaned_graph.emplace_back(new_cell);
            }
        }
        
        ROS_INFO("[cleanInvalidCells] Created cleaned graph with %zu cells", cleaned_graph.size());
        
        // 操作2重建邻居关系
        for (size_t old_idx = 0; old_idx < cell_graph.size(); ++old_idx)
        {
            if (to_delete[old_idx]) continue;
            
            int new_idx = old_to_new[old_idx];
            if (new_idx < 0 || new_idx >= (int)cleaned_graph.size())
            {
                ROS_ERROR("[cleanInvalidCells] Invalid mapping for old index %zu", old_idx);
                continue;
            }
            
            // 处理所有邻居
            for (int neighbor_old_idx : cell_graph[old_idx].neighbor_indices)
            {
                // 检查邻居索引有效性
                if (neighbor_old_idx < 0 || neighbor_old_idx >= (int)cell_graph.size())
                {
                    ROS_WARN("[cleanInvalidCells] Cell %zu has invalid neighbor index %d, skipping",
                             old_idx, neighbor_old_idx);
                    continue;
                }
                
                // 如果邻居有效，将其新索引添加到邻居列表
                if (!to_delete[neighbor_old_idx])
                {
                    int neighbor_new_idx = old_to_new[neighbor_old_idx];
                    if (neighbor_new_idx >= 0 && neighbor_new_idx < (int)cleaned_graph.size())
                    {
                        // 避免重复添加相同的邻居
                        auto& neighbors = cleaned_graph[new_idx].neighbor_indices;
                        if (std::find(neighbors.begin(), neighbors.end(), neighbor_new_idx) == neighbors.end())
                        {
                            cleaned_graph[new_idx].neighbor_indices.emplace_back(neighbor_new_idx);
                        }
                    }
                }
            }
        }
        
        // 验证清理后的graph中所有cell的邻居索引都有效
        for (size_t i = 0; i < cleaned_graph.size(); ++i)
        {
            for (int neighbor_idx : cleaned_graph[i].neighbor_indices)
            {
                if (neighbor_idx < 0 || neighbor_idx >= (int)cleaned_graph.size())
                {
                    ROS_ERROR("[cleanInvalidCells] After cleaning, cell %zu still has invalid neighbor %d!",
                              i, neighbor_idx);
                    // 移除无效邻居
                    auto& neighbors = cleaned_graph[i].neighbor_indices;
                    neighbors.erase(std::remove(neighbors.begin(), neighbors.end(), neighbor_idx), neighbors.end());
                }
            }
        }
        
        // 替换原graph
        cell_graph = std::move(cleaned_graph);
        
        ROS_INFO("[cleanInvalidCells] Cleanup completed. Original: %zu cells, Remaining: %zu cells",
                 cell_graph.size() + invalid_count, cell_graph.size());
        
        return cell_graph.size();
    }

    void CoveragePlanner::extractContours(const cv::Mat &original_map, std::vector<std::vector<cv::Point>> &wall_contours, std::vector<std::vector<cv::Point>> &obstacle_contours, int robot_radius)
    {
        cv::Mat erode_map = original_map.clone();
        cv::threshold(erode_map, erode_map, 128, 255, cv::THRESH_BINARY);
    
        if (robot_radius != 0)
        {
            cv::Mat erod_struct = getStructuringElement(cv::MORPH_ELLIPSE, 
                cv::Size((robot_radius * 2 + 1), (robot_radius * 2 + 1)));
            cv::erode(erode_map, erode_map, erod_struct);
        }
    
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(erode_map, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        
        // 空轮廓检查
        if (contours.empty()) {
            wall_contours.clear();
            obstacle_contours.clear();
            return;
        }
    
        std::vector<int> wall_cnt_indices(contours.size());
        std::iota(wall_cnt_indices.begin(), wall_cnt_indices.end(), 0);
        
        // 防止NaN
        std::sort(wall_cnt_indices.begin(), wall_cnt_indices.end(), 
            [&contours](int lhs, int rhs) {
                double area_lhs = cv::contourArea(contours[lhs]);
                double area_rhs = cv::contourArea(contours[rhs]);
                if (std::isnan(area_lhs) || area_lhs < 0) area_lhs = 0;
                if (std::isnan(area_rhs) || area_rhs < 0) area_rhs = 0;
                return area_lhs > area_rhs;
            });
    
        std::vector<cv::Point> raw_wall_contour = contours[wall_cnt_indices.front()];
        
        wall_contours = {raw_wall_contour};
    
        // 寻找障碍物轮廓
        cv::Mat mask = cv::Mat(erode_map.size(), erode_map.type(), 255);
        cv::fillPoly(mask, wall_contours, 0);
        cv::Mat base = erode_map.clone();
        base += mask;
        cv::threshold(base, base, 128, 255, cv::THRESH_BINARY_INV);
        cv::findContours(base, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        obstacle_contours = contours;
    
        // 多边形拟合
        std::vector<cv::Point> processed_wall_contour;
        
        if (raw_wall_contour.size() >= 3) {
            double contour_length = cv::arcLength(raw_wall_contour, true);
            double epsilon = std::max(contour_length * 0.005, 1.0);  // 轮廓长度的0.5%
            cv::approxPolyDP(cv::Mat(raw_wall_contour), processed_wall_contour, epsilon, true);
        } else {
            processed_wall_contour = raw_wall_contour;
        }
        wall_contours = {processed_wall_contour};
    
        std::vector<std::vector<cv::Point>> processed_obstacle_contours;
        processed_obstacle_contours.reserve(obstacle_contours.size());
        
        for (size_t i = 0; i < obstacle_contours.size(); i++)
        {
            std::vector<cv::Point> processed_contour;
            if (obstacle_contours[i].size() >= 3) {
                double obs_length = cv::arcLength(obstacle_contours[i], true);
                double obs_epsilon = std::max(obs_length * 0.01, 0.5);  // 轮廓长度的1%
                cv::approxPolyDP(cv::Mat(obstacle_contours[i]), processed_contour, obs_epsilon, true);
            } else {
                processed_contour = obstacle_contours[i];
            }
            processed_obstacle_contours.push_back(processed_contour);
        }
        obstacle_contours = processed_obstacle_contours;
    }

    // 将障碍物点集密集化
    PolygonList CoveragePlanner::constructObstacles(const cv::Mat &original_map, const std::vector<std::vector<cv::Point>> &obstacle_contours)
    {
        PolygonList obstacles;
        for (const auto &obstacle_contour : obstacle_contours)
        {
            Polygon obstacle;
            int obs_size = obstacle_contour.size();
            for (int j = 0; j < obs_size; j++)
            {
                cv::LineIterator line(original_map, obstacle_contour[j], obstacle_contour[(j + 1) % obs_size]);
                for (int k = 0; k < line.count - 1; k++)
                {
                    obstacle.emplace_back(Point2D(line.pos().x, line.pos().y));
                    line++;
                }
            }

            obstacles.emplace_back(obstacle);
        }
        return obstacles;
    }

    // 将外轮廓点集密集化
    Polygon CoveragePlanner::constructWall(const cv::Mat &original_map, std::vector<cv::Point> &wall_contour)
    {
        Polygon wall;
        if (!wall_contour.empty())
        {
            int wall_size = wall_contour.size();
            for (int i = 0; i < wall_size; i++)
            {
                cv::LineIterator line(original_map, wall_contour[i], wall_contour[(i + 1) % wall_size]);
                for (int j = 0; j < line.count - 1; j++)
                {
                    wall.emplace_back(Point2D(line.pos().x, line.pos().y));
                    line++;
                }
            }
            return wall;
        }
        else
        {
            // 外轮廓为空的情况下使用地图边界
            std::vector<cv::Point> default_wall_contour = {cv::Point(0, 0), cv::Point(0, original_map.rows - 1), cv::Point(original_map.cols - 1, original_map.rows - 1), cv::Point(original_map.cols - 1, 0)};
            std::vector<std::vector<cv::Point>> default_wall_contours = {default_wall_contour};
            wall = constructObstacles(original_map, default_wall_contours).front();
            for (const auto &point : wall)
            {
                wall_contour.emplace_back(cv::Point(point.x, point.y));
            }
            return wall;
        }
    }

    std::vector<CellNode> CoveragePlanner::constructCellGraph(const cv::Mat &original_map, const std::vector<std::vector<cv::Point>> &wall_contours, const std::vector<std::vector<cv::Point>> &obstacle_contours, const Polygon &wall, const PolygonList &obstacles)
    {
        cv::Mat3b map = cv::Mat3b(original_map.size());
        map.setTo(cv::Scalar(0, 0, 0));
        cv::fillPoly(map, wall_contours, cv::Scalar(255, 255, 255));
        cv::fillPoly(map, obstacle_contours, cv::Scalar(0, 0, 0));

        std::vector<Event> obstacle_event_list = generateObstacleEventList(map, obstacles);
        std::vector<Event> wall_event_list = generateWallEventList(map, wall);

        ROS_INFO("[CellGraph] Generating slice list...");
        std::deque<std::deque<Event>> slice_list = sliceListGenerator(wall_event_list, obstacle_event_list);
        ROS_INFO("[CellGraph] Generated %zu slices", slice_list.size());

        // 2025-12-11, HTW_FGX, new add 添加slice非空判断
        if (slice_list.empty())
        {
            ROS_WARN("[CellGraph] No slices generated, returning empty cell graph");
            return std::vector<CellNode>();
        }

        std::vector<CellNode> cell_graph;
        ROS_INFO("[CellGraph] Starting cell decomposition...");

        try {
            executeCellDecomposition(cell_graph, slice_list);
        } catch (const std::exception& e) {
            ROS_ERROR("[CellGraph] Cell decomposition failed: %s", e.what());
            return std::vector<CellNode>();
        }

        if (cell_graph.empty())
        {
            ROS_WARN("[CellGraph] Cell decomposition produced no cells");
        }

        ROS_INFO("[CellGraph] Cell decomposition completed. Total cells: %zu", cell_graph.size());
        return cell_graph;
    }

    std::deque<std::deque<Point2D>> CoveragePlanner::staticPathPlanning(std::vector<CellNode> &cell_graph, const Point2D &start_point, int clean_distance)
    {
        // 2026-05-06， HTW_CJY, old interface reserved  "保持ROS基础版原有staticPathPlanning调用方式"
        int total_boustrophedon_turns = 0;
        return staticPathPlanning(cell_graph, start_point, clean_distance, total_boustrophedon_turns);
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1统计单方向弓字换行次数"
    std::deque<std::deque<Point2D>> CoveragePlanner::staticPathPlanning(
        std::vector<CellNode> &cell_graph,
        const Point2D &start_point,
        int clean_distance,
        int &total_boustrophedon_turns)
    {
        total_boustrophedon_turns = 0;

        ROS_INFO("[PathPlanning] Enter staticPathPlanning. Cell graph size: %zu", cell_graph.size());
        for (size_t i = 0; i < cell_graph.size(); ++i)
        {
            ROS_INFO("[PathPlanning] Cell %zu: ceiling size=%zu, floor size=%zu, cleaned=%d",
                     i, cell_graph[i].ceiling.size(), cell_graph[i].floor.size(), cell_graph[i].isCleaned);
        }

        if (cell_graph.empty())
        {
            ROS_ERROR("[PathPlanning] Cell graph is empty! Returning empty path.");
            return std::deque<std::deque<Point2D>>();
        }

        // 寻找起始轮廓id
        std::vector<int> start_cell_indices = determineCellIndex(cell_graph, start_point);
        ROS_INFO("[PathPlanning] determineCellIndex returned %zu candidates", start_cell_indices.size());
        if (start_cell_indices.empty())
        {
            ROS_ERROR("[PathPlanning] No cell contains start point! Returning empty path.");
            return std::deque<std::deque<Point2D>>();
        }

        int start_cell_index = start_cell_indices.front();
        if (start_cell_index < 0 || start_cell_index >= (int)cell_graph.size())
        {
            ROS_ERROR("[PathPlanning] Invalid start cell index: %d", start_cell_index);
            return std::deque<std::deque<Point2D>>();
        }

        ROS_INFO("[PathPlanning] Start cell index: %d", start_cell_index);
        // 起点至起始轮廓第一个点 规划的路径
        std::deque<Point2D> init_path = walkInsideCell(
            cell_graph[start_cell_index],
            start_point,
            computeCellCornerPoints(cell_graph[start_cell_index])[TOP_LEFT]);

        std::deque<Point2D> local_path;
        local_path.assign(init_path.begin(), init_path.end());

        ROS_INFO("[PathPlanning] Start cell index: %d", start_cell_index);
        // 计算所有轮廓的访问顺序
        std::deque<CellNode> cell_path = getVisittingPath(cell_graph, start_cell_index);
        ROS_INFO("[PathPlanning] Total cells to cover: %zu", cell_path.size());

        std::deque<Point2D> inner_path;
        std::deque<std::deque<Point2D>> link_path;
        Point2D curr_exit;
        Point2D next_entrance;

        std::deque<int> return_cell_path;
        std::deque<Point2D> return_path;

        int corner_indicator = TOP_LEFT;
        std::deque<std::deque<Point2D>> global_path;

        for (int i = 0; i < (int)cell_path.size(); i++)
        {
            int curr_cell_index = cell_path[i].cellIndex;
            if (curr_cell_index < 0 || curr_cell_index >= (int)cell_graph.size())
            {
                ROS_WARN("[PathPlanning] Skip invalid cell index: %d", curr_cell_index);
                continue;
            }

            // 只统计第一次真正清扫该 cell 时的弓字换行次数
            // 如果这个 cell 已经被清扫过，后续只是经过它，不再重复统计
            if (!cell_graph[curr_cell_index].isCleaned)
            {
                total_boustrophedon_turns +=
                    countBoustrophedonTurnsInCell(cell_path[i], clean_distance);
            }

            inner_path = getBoustrophedonPath(cell_graph, cell_path[i], corner_indicator, clean_distance);
            ROS_INFO("[PathPlanning] Cell %d generated %zu waypoints",
                     cell_path[i].cellIndex, inner_path.size());

            if (inner_path.empty())
            {
                ROS_WARN("[PathPlanning] Cell %d generated empty inner path. Skip linking from this cell.",
                         cell_path[i].cellIndex);
                continue;
            }

            local_path.insert(local_path.end(), inner_path.begin(), inner_path.end());
            // 标记为清洁过
            cell_graph[curr_cell_index].isCleaned = true;

            if (i < ((int)cell_path.size() - 1))
            {
                ROS_INFO("[PathPlanning] Linking cell %d to cell %d",
                         cell_path[i].cellIndex, cell_path[i + 1].cellIndex);
                curr_exit = inner_path.back();
                // 寻找下一个弓字形入口（起点）
                next_entrance = findNextEntrance(curr_exit, cell_path[i + 1], corner_indicator);
                // 计算当前点（出口） 至 弓字形入口 的 连接路径
                link_path = findLinkingPath(curr_exit, next_entrance, corner_indicator, cell_path[i], cell_path[i + 1], clean_distance);

                if (!link_path.empty())
                {
                    local_path.insert(local_path.end(), link_path.front().begin(), link_path.front().end());
                    global_path.emplace_back(local_path);
                    local_path.clear();

                    if (link_path.size() > 1)
                    {
                        local_path.insert(local_path.end(), link_path.back().begin(), link_path.back().end());
                    }
                }
                else
                {
                    ROS_WARN("[PathPlanning] Empty link path between cell %d and cell %d",
                             cell_path[i].cellIndex, cell_path[i + 1].cellIndex);
                }
            }
        }
        global_path.emplace_back(local_path);

        ROS_INFO("[PathPlanning] total_boustrophedon_turns: %d", total_boustrophedon_turns);
        return global_path;
    }

    std::deque<Point2D> CoveragePlanner::filterTrajectory(const std::deque<std::deque<Point2D>> &raw_trajectory)
    {
        std::deque<Point2D> trajectory;

        for (const auto &sub_trajectory : raw_trajectory)
        {
            for (const auto &position : sub_trajectory)
            {
                if (!trajectory.empty())
                {
                    if (position != trajectory.back())
                    {
                        trajectory.emplace_back(position);
                    }
                }
                else
                {
                    trajectory.emplace_back(position);
                }
            }
        }

        int raw_size = 0;
        for (const auto &sub_trajectory : raw_trajectory)
        {
            raw_size += sub_trajectory.size();
        }
        ROS_INFO("[Filter] Trajectory filtered: raw=%d, filtered=%zu, reduced=%d points",
                 raw_size, trajectory.size(), raw_size - (int)trajectory.size());

        return trajectory;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1单cell弓字换行次数统计"
    int CoveragePlanner::countBoustrophedonTurnsInCell(const CellNode &cell, int clean_distance) const
    {
        if (cell.ceiling.empty())
        {
            return 0;
        }

        int step = clean_distance + 1;
        if (step <= 0)
        {
            return 0;
        }

        int sweep_line_count = 0;
        for (int i = 0; i < (int)cell.ceiling.size(); i += step)
        {
            sweep_line_count++;
        }

        if (sweep_line_count <= 1)
        {
            return 0;
        }

        return sweep_line_count - 1;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1完整路径方向变化次数统计"
    int CoveragePlanner::countDirectionTurns(const std::deque<Point2D> &path) const
    {
        if (path.size() < 3)
        {
            return 0;
        }

        int turn_count = 0;
        int prev_dx = 0;
        int prev_dy = 0;

        for (int i = 1; i < (int)path.size(); i++)
        {
            int dx = path[i].x - path[i - 1].x;
            int dy = path[i].y - path[i - 1].y;

            // 跳过重复点
            if (dx == 0 && dy == 0)
            {
                continue;
            }

            // 归一化方向，只保留方向，不保留步长
            if (dx != 0)
            {
                dx = dx / std::abs(dx);
            }

            if (dy != 0)
            {
                dy = dy / std::abs(dy);
            }

            // 第一个有效方向不算拐弯，只记录
            if (prev_dx == 0 && prev_dy == 0)
            {
                prev_dx = dx;
                prev_dy = dy;
                continue;
            }

            // 当前方向和上一个方向不同，说明发生一次方向变化
            if (dx != prev_dx || dy != prev_dy)
            {
                turn_count++;
                prev_dx = dx;
                prev_dy = dy;
            }
        }

        return turn_count;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1路径断点和重复点统计"
    CoveragePlanner::PathConsistencyStats CoveragePlanner::evaluatePathConsistency(const std::deque<Point2D> &path) const
    {
        PathConsistencyStats stats;

        if (path.size() < 2)
        {
            return stats;
        }

        for (int i = 1; i < (int)path.size(); i++)
        {
            const Point2D &prev = path[i - 1];
            const Point2D &curr = path[i];

            if (std::abs(prev.x - curr.x) > 1 || std::abs(prev.y - curr.y) > 1)
            {
                stats.breakpoints++;
                ROS_WARN("[PathConsistency] break point: (%d,%d) -> (%d,%d)",
                         prev.x, prev.y, curr.x, curr.y);
            }

            if (prev == curr)
            {
                stats.duplicates++;
            }
        }

        return stats;
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1保留原checkPathConsistency接口并输出统计结果"
    void CoveragePlanner::checkPathConsistency(const std::deque<Point2D> &path)
    {
        PathConsistencyStats stats = evaluatePathConsistency(path);
        ROS_INFO("breakpoints: %d", stats.breakpoints);
        ROS_INFO("duplicates: %d", stats.duplicates);
    }

    // 2026-05-06， HTW_CJY, new add  "ROS版Phase 1保留原wrappedIndex接口"
    int CoveragePlanner::wrappedIndex(int index, int list_length)
    {
        if (list_length <= 0)
        {
            return 0;
        }

        int wrapped_index = (index % list_length + list_length) % list_length;
        return wrapped_index;
    }

    std::vector<int> CoveragePlanner::determineCellIndex(std::vector<CellNode> &cell_graph, const Point2D &point)
    {
        std::vector<int> cell_index;

        for (int i = 0; i < cell_graph.size(); i++)
        {
            for (int j = 0; j < cell_graph[i].ceiling.size(); j++)
            {
                if (point.x == cell_graph[i].ceiling[j].x && point.y >= cell_graph[i].ceiling[j].y && point.y <= cell_graph[i].floor[j].y)
                {
                    cell_index.emplace_back(int(i));
                }
            }
        }
        return cell_index;
    }

    std::deque<Point2D> CoveragePlanner::walkInsideCell(CellNode cell, const Point2D &start, const Point2D &end)
    {
        std::deque<Point2D> inner_path = {start};
        int start_ceiling_index_offset = start.x - cell.ceiling.front().x;
        int first_ceiling_delta_y = cell.ceiling[start_ceiling_index_offset].y - start.y;
        int end_ceiling_index_offset = end.x - cell.ceiling.front().x;
        int second_ceiling_delta_y = end.y - cell.ceiling[end_ceiling_index_offset].y;

        int start_floor_index_offset = start.x - cell.floor.front().x;
        int first_floor_delta_y = cell.floor[start_floor_index_offset].y - start.y;
        int end_floor_index_offset = end.x - cell.floor.front().x;
        int second_floor_delta_y = end.y - cell.floor[end_floor_index_offset].y;

        // 选择是从天花板开始还是底部开始
        if ((abs(first_ceiling_delta_y) + abs(second_ceiling_delta_y)) < (abs(first_floor_delta_y) + abs(second_floor_delta_y))) // to ceiling
        {
            int first_increment_y = 0;
            if (first_ceiling_delta_y != 0)
            {
                first_increment_y = first_ceiling_delta_y / abs(first_ceiling_delta_y);

                for (int i = 1; i <= abs(first_ceiling_delta_y); i++)
                {
                    inner_path.emplace_back(Point2D(start.x, start.y + (first_increment_y * i)));
                }
            }

            int delta_x = cell.ceiling[end_ceiling_index_offset].x - cell.ceiling[start_ceiling_index_offset].x;
            int increment_x = 0;
            if (delta_x != 0)
            {
                increment_x = delta_x / abs(delta_x);
            }
            for (int i = 0; i < abs(delta_x); i++)
            {
                // 提前转
                if ((cell.ceiling[start_ceiling_index_offset + increment_x * (i + 1)].y - cell.ceiling[start_ceiling_index_offset + increment_x * (i)].y >= 2) && (i + 1 <= abs(delta_x)) && (i <= abs(delta_x)))
                {
                    int delta = cell.ceiling[start_ceiling_index_offset + increment_x * (i + 1)].y - cell.ceiling[start_ceiling_index_offset + increment_x * (i)].y;
                    int increment = delta / abs(delta);
                    for (int j = 0; j <= abs(delta); j++)
                    {
                        inner_path.emplace_back(Point2D(cell.ceiling[start_ceiling_index_offset + increment_x * i].x, cell.ceiling[start_ceiling_index_offset + increment_x * i].y + increment * (j)));
                    }
                }
                // 滞后转
                else if ((cell.ceiling[start_ceiling_index_offset + increment_x * (i)].y - cell.ceiling[start_ceiling_index_offset + increment_x * (i + 1)].y >= 2) && (i <= abs(delta_x)) && (i + 1 <= abs(delta_x)))
                {
                    inner_path.emplace_back(cell.ceiling[start_ceiling_index_offset + increment_x * (i)]);

                    int delta = cell.ceiling[start_ceiling_index_offset + increment_x * (i + 1)].y - cell.ceiling[start_ceiling_index_offset + increment_x * (i)].y;

                    int increment = delta / abs(delta);
                    for (int k = 0; k <= abs(delta); k++)
                    {
                        inner_path.emplace_back(Point2D(cell.ceiling[start_ceiling_index_offset + increment_x * (i + 1)].x, cell.ceiling[start_ceiling_index_offset + increment_x * (i + 1)].y + abs(delta) + increment * (k)));
                    }
                }
                else
                {
                    inner_path.emplace_back(cell.ceiling[start_ceiling_index_offset + (increment_x * i)]);
                }
            }

            int second_increment_y = 0;
            if (second_ceiling_delta_y != 0)
            {
                second_increment_y = second_ceiling_delta_y / abs(second_ceiling_delta_y);

                for (int i = 1; i <= abs(second_ceiling_delta_y); i++)
                {
                    inner_path.emplace_back(Point2D(cell.ceiling[end_ceiling_index_offset].x, cell.ceiling[end_ceiling_index_offset].y + (second_increment_y * i)));
                }
            }
        }
        else // to floor
        {
            int first_increment_y = 0;
            if (first_floor_delta_y != 0)
            {
                first_increment_y = first_floor_delta_y / abs(first_floor_delta_y);

                for (int i = 1; i <= abs(first_floor_delta_y); i++)
                {
                    inner_path.emplace_back(Point2D(start.x, start.y + (first_increment_y * i)));
                }
            }

            int delta_x = cell.floor[end_floor_index_offset].x - cell.floor[start_floor_index_offset].x;
            int increment_x = 0;
            if (delta_x != 0)
            {
                increment_x = delta_x / abs(delta_x);
            }
            for (int i = 0; i < abs(delta_x); i++)
            {
                // 提前转
                if ((cell.floor[start_floor_index_offset + increment_x * (i)].y - cell.floor[start_floor_index_offset + increment_x * (i + 1)].y >= 2) && (i <= abs(delta_x)) && (i + 1 <= abs(delta_x)))
                {
                    int delta = cell.floor[start_floor_index_offset + increment_x * (i + 1)].y - cell.floor[start_floor_index_offset + increment_x * (i)].y;
                    int increment = delta / abs(delta);
                    for (int j = 0; j <= abs(delta); j++)
                    {
                        inner_path.emplace_back(Point2D(cell.floor[start_floor_index_offset + increment_x * (i)].x, cell.floor[start_floor_index_offset + increment_x * (i)].y + increment * (j)));
                    }
                }
                // 滞后转
                else if ((cell.floor[start_floor_index_offset + increment_x * (i + 1)].y - cell.floor[start_floor_index_offset + increment_x * (i)].y >= 2) && (i + 1 <= abs(delta_x)) && (i <= abs(delta_x)))
                {
                    inner_path.emplace_back(Point2D(cell.floor[start_floor_index_offset + increment_x * (i)].x, cell.floor[start_floor_index_offset + increment_x * (i)].y));

                    int delta = cell.floor[start_floor_index_offset + increment_x * (i + 1)].y - cell.floor[start_floor_index_offset + increment_x * (i)].y;

                    int increment = delta / abs(delta);
                    for (int k = 0; k <= abs(delta); k++)
                    {
                        inner_path.emplace_back(Point2D(cell.floor[start_floor_index_offset + increment_x * (i + 1)].x, cell.floor[start_floor_index_offset + increment_x * (i + 1)].y - abs(delta) + increment * (k)));
                    }
                }
                else
                {
                    inner_path.emplace_back(cell.floor[start_floor_index_offset + (increment_x * i)]);
                }
            }

            int second_increment_y = 0;
            if (second_floor_delta_y != 0)
            {
                second_increment_y = second_floor_delta_y / abs(second_floor_delta_y);

                for (int i = 1; i <= abs(second_floor_delta_y); i++)
                {
                    inner_path.emplace_back(Point2D(cell.floor[end_floor_index_offset].x, cell.floor[end_floor_index_offset].y + (second_increment_y * i)));
                }
            }
        }
        return inner_path;
    }

    // 2026-01-01, HTW_FGX, new modify 添加遍历graph的防御性机制
    void CoveragePlanner::walkThroughGraph(std::vector<CellNode> &cell_graph, int cell_index, int &unvisited_counter, std::deque<CellNode> &path)
    {
        static int depth_warning = 0;
        if (++depth_warning > 5000)
        { // 如果递归超过5000层
            ROS_DEBUG("Deep recursion detected: %d levels", depth_warning);
        }

        if (cell_index < 0 || cell_index >= (int)cell_graph.size())
        {
            ROS_ERROR("Invalid cell_index: %d", cell_index);
            return;
        }

        // 1. 访问当前节点
        if (!cell_graph[cell_index].isVisited)
        {
            cell_graph[cell_index].isVisited = true;
            --unvisited_counter;
        }
        path.emplace_front(cell_graph[cell_index]);

        // 2. 找未访问的邻居
        int next_neighbor_index = INT_MAX;

        // 逐个看当前节点的邻居列表
        const auto &neighbor_indices = cell_graph[cell_index].neighbor_indices;
        for (size_t i = 0; i < neighbor_indices.size(); ++i)
        {
            int neighbor_index = neighbor_indices[i];

            if (neighbor_index < 0 || neighbor_index >= (int)cell_graph.size())
            {
                ROS_WARN("Invalid neighbor index %d for node %d", neighbor_index, cell_index);
                continue; // 跳过无效索引
            }

            // 发现第一个没访问的
            if (!cell_graph[neighbor_index].isVisited)
            {
                next_neighbor_index = neighbor_index;
                break;
            }
        }

        // 3. 根据有没有未访问邻居，决定向下还是回溯
        // 3.1 有未访问邻居继续搜索
        if (next_neighbor_index != INT_MAX)
        {
            cell_graph[next_neighbor_index].parentIndex = cell_index;
            // 递归
            walkThroughGraph(cell_graph, next_neighbor_index, unvisited_counter, path);
        }
        else
        // 3.2 所有邻居都访问过了就回溯
        {
            // 已经回到起点，或者所有节点都访问完了就返回
            if (cell_graph[cell_index].parentIndex == INT_MAX || unvisited_counter == 0)
            {
                depth_warning--;
                return;
            }

            // 否则往父节点回溯
            int parent_index = cell_graph[cell_index].parentIndex;
            if (parent_index >= 0 && parent_index < (int)cell_graph.size() && parent_index != cell_index)
            {
                walkThroughGraph(cell_graph, parent_index, unvisited_counter, path);
            }
            else
            {
                ROS_WARN("Invalid parent index %d for node %d", parent_index, cell_index);
                depth_warning--;
                return;
            }
        }
    }

    // 2026-01-01, HTW_FGX, new modify 添加得到访问路径的防御性机制
    std::deque<CellNode> CoveragePlanner::getVisittingPath(std::vector<CellNode> &cell_graph, int first_cell_index)
    {
        std::deque<CellNode> visitting_path;

        if (cell_graph.empty())
        {
            ROS_WARN("Graph is empty!");
            return visitting_path;
        }

        // 重置所有节点的访问状态
        for (auto &node : cell_graph)
        {
            node.isVisited = false;
            node.parentIndex = INT_MAX;
        }

        if (cell_graph.size() == 1)
        {
            cell_graph[0].isVisited = true; // 标记为已访问
            visitting_path.emplace_back(cell_graph.front());
        }
        else
        {
            // 检查起始索引是否有效
            if (first_cell_index < 0 || first_cell_index >= (int)cell_graph.size())
            {
                ROS_ERROR("Invalid first_cell_index: %d", first_cell_index);
                return visitting_path;
            }

            int unvisited_counter = cell_graph.size();
            cell_graph[first_cell_index].parentIndex = INT_MAX; // 起点没有父节点

            walkThroughGraph(cell_graph, first_cell_index, unvisited_counter, visitting_path);
            std::reverse(visitting_path.begin(), visitting_path.end());
        }

        return visitting_path;
    }

    std::vector<Point2D> CoveragePlanner::computeCellCornerPoints(const CellNode &cell)
    {
        // 顶左 顶右
        Point2D topleft = cell.ceiling.front();
        Point2D topright = cell.ceiling.back();
        // 底左 底右
        Point2D bottomleft = cell.floor.front();
        Point2D bottomright = cell.floor.back();
        // 按照TOPLEFT、BOTTOMLEFT、BOTTOMRIGHT、TOPRIGHT的顺序储存corner points（逆时针）
        std::vector<Point2D> corner_points = {topleft, bottomleft, bottomright, topright};
        return corner_points;
    }

    Point2D CoveragePlanner::findNextEntrance(const Point2D &curr_point, const CellNode &next_cell, int &corner_indicator)
    {
        Point2D next_entrance;

        int front_x = next_cell.ceiling.front().x;
        int back_x = next_cell.ceiling.back().x;

        std::vector<Point2D> corner_points = computeCellCornerPoints(next_cell);

        if (abs(curr_point.x - front_x) < abs(curr_point.x - back_x))
        {
            if (abs(curr_point.y - next_cell.ceiling.front().y) < abs(curr_point.y - next_cell.floor.front().y))
            {
                next_entrance = corner_points[TOP_LEFT];
                corner_indicator = TOP_LEFT;
            }
            else
            {
                next_entrance = corner_points[BOTTOM_LEFT];
                corner_indicator = BOTTOM_LEFT;
            }
        }
        else
        {
            if (abs(curr_point.y - next_cell.ceiling.back().y) < abs(curr_point.y - next_cell.floor.back().y))
            {
                next_entrance = corner_points[TOP_RIGHT];
                corner_indicator = TOP_RIGHT;
            }
            else
            {
                next_entrance = corner_points[BOTTOM_RIGHT];
                corner_indicator = BOTTOM_RIGHT;
            }
        }

        return next_entrance;
    }

    std::deque<std::deque<Point2D>> CoveragePlanner::findLinkingPath(const Point2D &curr_exit, Point2D &next_entrance, int &corner_indicator, CellNode curr_cell, const CellNode &next_cell, int clean_distance)
    {
        std::deque<std::deque<Point2D>> path;
        std::deque<Point2D> path_in_curr_cell;
        std::deque<Point2D> path_in_next_cell;

        int exit_corner_indicator = INT_MAX;
        Point2D exit = findNextEntrance(next_entrance, curr_cell, exit_corner_indicator);
        path_in_curr_cell = walkInsideCell(curr_cell, curr_exit, exit);

        next_entrance = findNextEntrance(exit, next_cell, corner_indicator);

        int delta_x = next_entrance.x - exit.x;
        int delta_y = next_entrance.y - exit.y;

        int increment_x = 0;
        int increment_y = 0;

        if (delta_x != 0)
        {
            increment_x = delta_x / std::abs(delta_x);
        }
        if (delta_y != 0)
        {
            increment_y = delta_y / std::abs(delta_y);
        }

        int upper_bound = INT_MIN;
        int lower_bound = INT_MAX;

        if (exit.x >= curr_cell.ceiling.back().x)
        {
            upper_bound = curr_cell.ceiling.back().y;
            lower_bound = curr_cell.floor.back().y;
        }
        if (exit.x <= curr_cell.ceiling.front().x)
        {
            upper_bound = curr_cell.ceiling.front().y;
            lower_bound = curr_cell.floor.front().y;
        }

        if ((next_entrance.y >= upper_bound) && (next_entrance.y <= lower_bound))
        {
            for (int y = exit.y; y != next_entrance.y; y += increment_y)
            {
                path_in_curr_cell.emplace_back(Point2D(exit.x, y));
            }
            for (int x = exit.x; x != next_entrance.x; x += increment_x)
            {
                path_in_curr_cell.emplace_back(Point2D(x, next_entrance.y));
            }
        }
        else
        {
            for (int x = exit.x; x != next_entrance.x; x += increment_x)
            {
                path_in_curr_cell.emplace_back(Point2D(x, exit.y));
            }
            for (int y = exit.y; y != next_entrance.y; y += increment_y)
            {
                path_in_next_cell.emplace_back(Point2D(next_entrance.x, y));
            }
        }

        path = {path_in_curr_cell, path_in_next_cell};

        return path;
    }

    void CoveragePlanner::initializeColorMap(std::deque<cv::Scalar> &color_deque, int repeat_times)
    {
        for (int i = 0; i <= 255; i++)
        {
            for (int j = 0; j < repeat_times; j++)
            {
                color_deque.emplace_back(cv::Scalar(0, i, 255));
            }
        }

        for (int i = 254; i >= 0; i--)
        {
            for (int j = 0; j < repeat_times; j++)
            {
                color_deque.emplace_back(cv::Scalar(0, 255, i));
            }
        }

        for (int i = 1; i <= 255; i++)
        {
            for (int j = 0; j < repeat_times; j++)
            {
                color_deque.emplace_back(cv::Scalar(i, 255, 0));
            }
        }

        for (int i = 254; i >= 0; i--)
        {
            for (int j = 0; j < repeat_times; j++)
            {
                color_deque.emplace_back(cv::Scalar(255, i, 0));
            }
        }

        for (int i = 1; i <= 255; i++)
        {
            for (int j = 0; j < repeat_times; j++)
            {
                color_deque.emplace_back(cv::Scalar(255, 0, i));
            }
        }

        for (int i = 254; i >= 1; i--)
        {
            for (int j = 0; j < repeat_times; j++)
            {
                color_deque.emplace_back(cv::Scalar(i, 0, 255));
            }
        }
    }

    std::deque<Point2D> CoveragePlanner::getBoustrophedonPath(std::vector<CellNode> &cell_graph, CellNode cell, int corner_indicator, int clean_distance)
    {
        int delta, increment;

        std::deque<Point2D> path;

        auto validIndex = [](const std::vector<Point2D> &points, int idx) -> bool
        {
            return idx >= 0 && idx < static_cast<int>(points.size());
        };

        auto validPair = [&validIndex](const std::vector<Point2D> &points, int idx0, int idx1) -> bool
        {
            return validIndex(points, idx0) && validIndex(points, idx1);
        };

        auto yDiffGE2 = [&validPair](const std::vector<Point2D> &points, int idx0, int idx1) -> bool
        {
            return validPair(points, idx0, idx1) && points[idx0].y - points[idx1].y >= 2;
        };

        if (clean_distance < 0)
        {
            ROS_WARN("[Boustrophedon] Invalid clean_distance=%d for cell %d", clean_distance, cell.cellIndex);
            return path;
        }

        if (cell.cellIndex < 0 || cell.cellIndex >= (int)cell_graph.size())
        {
            ROS_WARN("[Boustrophedon] Invalid cell index %d, graph size=%zu", cell.cellIndex, cell_graph.size());
            return path;
        }

        if (cell.ceiling.empty() || cell.floor.empty())
        {
            ROS_WARN("[Boustrophedon] Invalid cell %d geometry: ceiling size=%zu, floor size=%zu",
                     cell.cellIndex, cell.ceiling.size(), cell.floor.size());
            return path;
        }

        if (cell.ceiling.size() != cell.floor.size())
        {
            ROS_WARN("[Boustrophedon] Cell %d ceiling/floor size mismatch: ceiling=%zu, floor=%zu",
                     cell.cellIndex, cell.ceiling.size(), cell.floor.size());
            return path;
        }

        std::vector<Point2D> corner_points = computeCellCornerPoints(cell);

        std::vector<Point2D> ceiling, floor;
        ceiling.assign(cell.ceiling.begin(), cell.ceiling.end());
        floor.assign(cell.floor.begin(), cell.floor.end());

        if (cell_graph[cell.cellIndex].isCleaned)
        {
            if (corner_indicator == TOP_LEFT)
            {
                path.emplace_back(corner_points[TOP_LEFT]);
            }
            if (corner_indicator == TOP_RIGHT)
            {
                path.emplace_back(corner_points[TOP_RIGHT]);
            }
            if (corner_indicator == BOTTOM_LEFT)
            {
                path.emplace_back(corner_points[BOTTOM_LEFT]);
            }
            if (corner_indicator == BOTTOM_RIGHT)
            {
                path.emplace_back(corner_points[BOTTOM_RIGHT]);
            }
        }
        else
        {
            if (corner_indicator == TOP_LEFT)
            {
                int x, y, y_start, y_end;
                bool reverse = false;

                for (int i = 0; i < ceiling.size(); i = i + (clean_distance + 1))
                {
                    x = ceiling[i].x;

                    if (!reverse)
                    {
                        y_start = ceiling[i].y;
                        y_end = floor[i].y;

                        for (y = y_start; y <= y_end; y++)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int next_floor_idx = i + 1;
                        if (validPair(floor, i, next_floor_idx) && std::abs(floor[next_floor_idx].y - floor[i].y) >= 2)
                        {
                            delta = floor[next_floor_idx].y - floor[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(floor[i].x, floor[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着floor从左往右
                                if (x + j >= floor.back().x)
                                {
                                    i = i - (clean_distance - (j - 1));
                                    break;
                                }

                                // 提前转
                                const int idx0 = i + j;
                                const int idx1 = i + j + 1;
                                if (!validIndex(floor, idx0))
                                {
                                    break;
                                }

                                if (!validPair(floor, idx0, idx1))
                                {
                                    path.emplace_back(floor[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(floor, idx0, idx1))
                                {
                                    delta = floor[idx1].y - floor[idx0].y;
                                    increment = delta / abs(delta);

                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(floor, idx1, idx0))
                                {
                                    path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y));

                                    delta = floor[idx1].y - floor[idx0].y;

                                    increment = delta / abs(delta);

                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx1].x, cell.floor[idx1].y - abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(floor[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                    else
                    {
                        y_start = floor[i].y;
                        y_end = ceiling[i].y;

                        for (y = y_start; y >= y_end; y--)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int next_ceiling_idx = i + 1;
                        if (validPair(ceiling, i, next_ceiling_idx) && std::abs(ceiling[next_ceiling_idx].y - ceiling[i].y) >= 2)
                        {
                            delta = ceiling[next_ceiling_idx].y - ceiling[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(ceiling[i].x, ceiling[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着ceiling从左往右
                                if (x + j >= ceiling.back().x)
                                {
                                    i = i - (clean_distance - (j - 1));
                                    break;
                                }

                                // 提前转
                                const int idx0 = i + j;
                                const int idx1 = i + j + 1;
                                if (!validIndex(ceiling, idx0))
                                {
                                    break;
                                }

                                if (!validPair(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(ceiling, idx1, idx0))
                                {
                                    delta = ceiling[idx1].y - ceiling[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx0].x, ceiling[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);

                                    delta = ceiling[idx1].y - ceiling[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx1].x, ceiling[idx1].y + abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(ceiling[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                }
            }

            if (corner_indicator == TOP_RIGHT)
            {
                int x = 0, y = 0, y_start = 0, y_end = 0;
                bool reverse = false;

                for (int i = ceiling.size() - 1; i >= 0; i = i - (clean_distance + 1))
                {
                    x = ceiling[i].x;

                    if (!reverse)
                    {
                        y_start = ceiling[i].y;
                        y_end = floor[i].y;

                        for (y = y_start; y <= y_end; y++)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int prev_floor_idx = i - 1;
                        if (validPair(floor, i, prev_floor_idx) && std::abs(floor[prev_floor_idx].y - floor[i].y) >= 2)
                        {
                            delta = floor[prev_floor_idx].y - floor[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(floor[i].x, floor[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着floor从右往左
                                if (x - j <= floor.front().x)
                                {
                                    i = i + (clean_distance - (j - 1));
                                    break;
                                }
                                // 提前转
                                const int idx0 = i - j;
                                const int idx1 = i - j - 1;
                                if (!validIndex(floor, idx0))
                                {
                                    break;
                                }

                                if (!validPair(floor, idx0, idx1))
                                {
                                    path.emplace_back(floor[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(floor, idx0, idx1))
                                {
                                    delta = floor[idx1].y - floor[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(floor, idx1, idx0))
                                {
                                    path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y));

                                    delta = floor[idx1].y - floor[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx1].x, cell.floor[idx1].y - abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(floor[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                    else
                    {
                        y_start = floor[i].y;
                        y_end = ceiling[i].y;

                        for (y = y_start; y >= y_end; y--)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int prev_ceiling_idx = i - 1;
                        if (validPair(ceiling, i, prev_ceiling_idx) && std::abs(ceiling[prev_ceiling_idx].y - ceiling[i].y) >= 2)
                        {
                            delta = ceiling[prev_ceiling_idx].y - ceiling[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(ceiling[i].x, ceiling[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着ceiling从右往左
                                if (x - j <= ceiling.front().x)
                                {
                                    i = i + (clean_distance - (j - 1));
                                    break;
                                }
                                // 提前转
                                const int idx0 = i - j;
                                const int idx1 = i - j - 1;
                                if (!validIndex(ceiling, idx0))
                                {
                                    break;
                                }

                                if (!validPair(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(ceiling, idx1, idx0))
                                {
                                    delta = ceiling[idx1].y - ceiling[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx0].x, ceiling[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);

                                    delta = ceiling[idx1].y - ceiling[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx1].x, ceiling[idx1].y + abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(ceiling[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                }
            }

            if (corner_indicator == BOTTOM_LEFT)
            {
                int x = 0, y = 0, y_start = 0, y_end = 0;
                bool reverse = false;

                for (int i = 0; i < ceiling.size(); i = i + (clean_distance + 1))
                {
                    x = ceiling[i].x;

                    if (!reverse)
                    {
                        y_start = floor[i].y;
                        y_end = ceiling[i].y;

                        for (y = y_start; y >= y_end; y--)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int next_ceiling_idx = i + 1;
                        if (validPair(ceiling, i, next_ceiling_idx) && std::abs(ceiling[next_ceiling_idx].y - ceiling[i].y) >= 2)
                        {
                            delta = ceiling[next_ceiling_idx].y - ceiling[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(ceiling[i].x, ceiling[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着ceiling从左往右
                                if (x + j >= ceiling.back().x)
                                {
                                    i = i - (clean_distance - (j - 1));
                                    break;
                                }
                                // 提前转
                                const int idx0 = i + j;
                                const int idx1 = i + j + 1;
                                if (!validIndex(ceiling, idx0))
                                {
                                    break;
                                }

                                if (!validPair(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(ceiling, idx1, idx0))
                                {
                                    delta = ceiling[idx1].y - ceiling[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx0].x, ceiling[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);

                                    delta = ceiling[idx1].y - ceiling[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx1].x, ceiling[idx1].y + abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(ceiling[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                    else
                    {
                        y_start = ceiling[i].y;
                        y_end = floor[i].y;

                        for (y = y_start; y <= y_end; y++)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int next_floor_idx = i + 1;
                        if (validPair(floor, i, next_floor_idx) && std::abs(floor[next_floor_idx].y - floor[i].y) >= 2)
                        {
                            delta = floor[next_floor_idx].y - floor[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(floor[i].x, floor[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着floor从左往右
                                if (x + j >= floor.back().x)
                                {
                                    i = i - (clean_distance - (j - 1));
                                    break;
                                }

                                // 提前转
                                const int idx0 = i + j;
                                const int idx1 = i + j + 1;
                                if (!validIndex(floor, idx0))
                                {
                                    break;
                                }

                                if (!validPair(floor, idx0, idx1))
                                {
                                    path.emplace_back(floor[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(floor, idx0, idx1))
                                {
                                    delta = floor[idx1].y - floor[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(floor, idx1, idx0))
                                {
                                    path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y));

                                    delta = floor[idx1].y - floor[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx1].x, cell.floor[idx1].y - abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(floor[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                }
            }

            if (corner_indicator == BOTTOM_RIGHT)
            {
                int x = 0, y = 0, y_start = 0, y_end = 0;
                bool reverse = false;

                for (int i = ceiling.size() - 1; i >= 0; i = i - (clean_distance + 1))
                {
                    x = ceiling[i].x;

                    if (!reverse)
                    {
                        y_start = floor[i].y;
                        y_end = ceiling[i].y;

                        for (y = y_start; y >= y_end; y--)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int prev_ceiling_idx = i - 1;
                        if (validPair(ceiling, i, prev_ceiling_idx) && std::abs(ceiling[prev_ceiling_idx].y - ceiling[i].y) >= 2)
                        {
                            delta = ceiling[prev_ceiling_idx].y - ceiling[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(ceiling[i].x, ceiling[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着ceiling从右往左
                                if (x - j <= ceiling.front().x)
                                {
                                    i = i + (clean_distance - (j - 1));
                                    break;
                                }
                                // 提前转
                                const int idx0 = i - j;
                                const int idx1 = i - j - 1;
                                if (!validIndex(ceiling, idx0))
                                {
                                    break;
                                }

                                if (!validPair(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(ceiling, idx1, idx0))
                                {
                                    delta = ceiling[idx1].y - ceiling[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx0].x, ceiling[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(ceiling, idx0, idx1))
                                {
                                    path.emplace_back(ceiling[idx0]);

                                    delta = ceiling[idx1].y - ceiling[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(ceiling[idx1].x, ceiling[idx1].y + abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(ceiling[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                    else
                    {
                        y_start = ceiling[i].y;
                        y_end = floor[i].y;

                        for (y = y_start; y <= y_end; y++)
                        {
                            path.emplace_back(Point2D(x, y));
                        }

                        const int prev_floor_idx = i - 1;
                        if (validPair(floor, i, prev_floor_idx) && std::abs(floor[prev_floor_idx].y - floor[i].y) >= 2)
                        {
                            delta = floor[prev_floor_idx].y - floor[i].y;
                            increment = delta / abs(delta);
                            for (int k = 1; k <= abs(delta); k++)
                            {
                                path.emplace_back(Point2D(floor[i].x, floor[i].y + increment * (k)));
                            }
                        }

                        if (clean_distance != 0)
                        {
                            for (int j = 1; j <= clean_distance + 1; j++)
                            {
                                // 沿着floor从右往左
                                if (x - j <= floor.front().x)
                                {
                                    i = i + (clean_distance - (j - 1));
                                    break;
                                }
                                // 提前转
                                const int idx0 = i - j;
                                const int idx1 = i - j - 1;
                                if (!validIndex(floor, idx0))
                                {
                                    break;
                                }

                                if (!validPair(floor, idx0, idx1))
                                {
                                    path.emplace_back(floor[idx0]);
                                    continue;
                                }

                                if (yDiffGE2(floor, idx0, idx1))
                                {
                                    delta = floor[idx1].y - floor[idx0].y;
                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y + increment * (k)));
                                    }
                                }
                                // 滞后转
                                else if (yDiffGE2(floor, idx1, idx0))
                                {
                                    path.emplace_back(Point2D(floor[idx0].x, floor[idx0].y));

                                    delta = floor[idx1].y - floor[idx0].y;

                                    increment = delta / abs(delta);
                                    for (int k = 0; k <= abs(delta); k++)
                                    {
                                        path.emplace_back(Point2D(floor[idx1].x, cell.floor[idx1].y - abs(delta) + increment * (k)));
                                    }
                                }
                                else
                                {
                                    path.emplace_back(floor[idx0]);
                                }
                            }
                        }

                        reverse = !reverse;
                    }
                }
            }
        }
        if (path.empty())
        {
            ROS_WARN("[Boustrophedon] Generated empty path for cell %d, corner=%d, clean_distance=%d", cell.cellIndex, corner_indicator, clean_distance);
            ROS_WARN("[Boustrophedon] Cell ceiling size=%zu, floor size=%zu", cell.ceiling.size(), cell.floor.size());
        }

        return path;
    }

    // 初始化事件列表
    std::vector<Event> CoveragePlanner::initializeEventList(const Polygon &polygon, int polygon_index)
    {
        std::vector<Event> event_list;

        for (const auto &point : polygon)
        {
            event_list.emplace_back(Event(polygon_index, point.x, point.y));
        }

        return event_list;
    }

    bool CoveragePlanner::allocateWallEventType(const cv::Mat &map, std::vector<Event> &event_list)
    {
        ROS_INFO("[allocateWallEventType] Processing %zu events on %dx%d map",
                 event_list.size(), map.cols, map.rows);

        // 先修正所有事件点的坐标，确保在图像范围内
        for (auto &event : event_list)
        {
            if (event.x < 0 || event.x >= map.cols || event.y < 0 || event.y >= map.rows)
            {
                ROS_WARN("[allocateWallEventType] Event point (%d, %d) out of map bounds (%dx%d). Clamping.",
                         event.x, event.y, map.cols, map.rows);
                event.x = std::max(0, std::min(event.x, map.cols - 1));
                event.y = std::max(0, std::min(event.y, map.rows - 1));
            }
        }

        int index_offset;
        // 只存放各种in和out的index
        std::deque<int> in_out_index_list;

        int N = event_list.size();

        // 检查 in and out and middle
        for (int i = 0; i < N; i++)
        {
            // 计算前后索引，确保安全
            int prev_idx = ((i - 1) % N + N) % N;
            int next_idx = ((i + 1) % N + N) % N;

            // 安全检查，防止越界
            if (prev_idx < 0 || prev_idx >= N || next_idx < 0 || next_idx >= N)
            {
                ROS_WARN("[allocateWallEventType] Invalid index calculation: i=%d, N=%d, prev=%d, next=%d",
                         i, N, prev_idx, next_idx);
                continue;
            }

            if (event_list[i].x < event_list[prev_idx].x && event_list[i].x < event_list[next_idx].x)
            {
                event_list[i].event_type = IN_EX;
                in_out_index_list.emplace_back(i);
            }

            if (event_list[i].x < event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y < event_list[next_idx].y)
            {
                index_offset = 2;
                // 安全检查，防止无限循环
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_TOP_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x < event_list[next_idx].x && event_list[i].y < event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_TOP_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            //if (event_list[i].x < event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y > event_list[next_idx].y)
            if (event_list[i].x < event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_BOTTOM_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x < event_list[next_idx].x && event_list[i].y > event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_BOTTOM_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x)
            {
                event_list[i].event_type = MIDDLE;
            }

            if (event_list[i].x > event_list[prev_idx].x && event_list[i].x > event_list[next_idx].x)
            {
                event_list[i].event_type = OUT_EX;
                in_out_index_list.emplace_back(i);
            }

            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x > event_list[next_idx].x && event_list[i].y < event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_TOP_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            if (event_list[i].x > event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y < event_list[next_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_TOP_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x > event_list[next_idx].x && event_list[i].y > event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_BOTTOM_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            if (event_list[i].x > event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y > event_list[next_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_BOTTOM_EX;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }
        }

        // determine inner 内点
        Point2D neighbor_point;
        int temp_index;
        for (auto in_out_index : in_out_index_list)
        {
            // 安全检查索引
            if (in_out_index < 0 || in_out_index >= (int)event_list.size())
            {
                ROS_WARN("[allocateWallEventType] Invalid in_out_index: %d (size=%zu)",
                         in_out_index, event_list.size());
                continue;
            }

            Event &event = event_list[in_out_index];

            // 安全检查坐标
            if (event.x < 0 || event.x >= map.cols || event.y < 0 || event.y >= map.rows)
            {
                ROS_WARN("[allocateWallEventType] Event (%d, %d) out of bounds (%dx%d)",
                         event.x, event.y, map.cols, map.rows);
                continue;
            }

            if (event.event_type == OUT_EX)
            {
                int neighbor_x = event.x + 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(255, 255, 255))
                    {
                        event.event_type = INNER_OUT_EX;
                    }
                }
            }

            if (event.event_type == OUT_TOP_EX)
            {
                int neighbor_x = event.x + 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(255, 255, 255))
                    {
                        event.event_type = INNER_OUT_TOP_EX;
                    }
                }
            }

            if (event.event_type == OUT_BOTTOM_EX)
            {
                int neighbor_x = event.x + 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(255, 255, 255))
                    {
                        event.event_type = INNER_OUT_BOTTOM_EX;
                    }
                }
            }

            if (event.event_type == IN_EX)
            {
                int neighbor_x = event.x - 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(255, 255, 255))
                    {
                        event.event_type = INNER_IN_EX;
                    }
                }
            }

            if (event.event_type == IN_TOP_EX)
            {
                int neighbor_x = event.x - 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(255, 255, 255))
                    {
                        event.event_type = INNER_IN_TOP_EX;
                    }
                }
            }

            if (event.event_type == IN_BOTTOM_EX)
            {
                int neighbor_x = event.x - 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(255, 255, 255))
                    {
                        event.event_type = INNER_IN_BOTTOM_EX;
                    }
                }
            }
        }

        // determine floor and ceiling 检测顶部和底部
        std::deque<int> ceiling_floor_index_list;

        for (int i = 0; i < in_out_index_list.size(); i++)
        {
            // 确保有足够的索引
            if (in_out_index_list.size() < 2)
            {
                break;
            }

            int idx1 = in_out_index_list[0];
            int idx2 = in_out_index_list[1];

            // 安全检查索引
            if (idx1 < 0 || idx1 >= (int)event_list.size() || idx2 < 0 || idx2 >= (int)event_list.size())
            {
                ROS_WARN("[allocateWallEventType] Invalid indices: %d, %d (size=%zu)",
                         idx1, idx2, event_list.size());
                temp_index = in_out_index_list.front();
                in_out_index_list.pop_front();
                in_out_index_list.emplace_back(temp_index);
                continue;
            }

            if (
                (event_list[idx1].event_type == OUT_EX || event_list[idx1].event_type == OUT_TOP_EX || event_list[idx1].event_type == OUT_BOTTOM_EX || event_list[idx1].event_type == INNER_OUT_EX || event_list[idx1].event_type == INNER_OUT_TOP_EX || event_list[idx1].event_type == INNER_OUT_BOTTOM_EX) &&
                (event_list[idx2].event_type == IN_EX || event_list[idx2].event_type == IN_TOP_EX || event_list[idx2].event_type == IN_BOTTOM_EX || event_list[idx2].event_type == INNER_IN_EX || event_list[idx2].event_type == INNER_IN_TOP_EX || event_list[idx2].event_type == INNER_IN_BOTTOM_EX))
            {
                if (idx1 < idx2)
                {
                    for (int j = idx1 + 1; j < idx2; j++)
                    {
                        if (j < (int)event_list.size() && event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = CEILING;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                }
                else
                {
                    for (int j = idx1 + 1; j < (int)event_list.size(); j++)
                    {
                        if (event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = CEILING;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                    for (int k = 0; k < idx2; k++)
                    {
                        if (k < (int)event_list.size() && event_list[k].event_type != MIDDLE)
                        {
                            event_list[k].event_type = CEILING;
                            ceiling_floor_index_list.emplace_back(k);
                        }
                    }
                }
            }

            if (
                (event_list[idx1].event_type == IN_EX || event_list[idx1].event_type == IN_TOP_EX || event_list[idx1].event_type == IN_BOTTOM_EX || event_list[idx1].event_type == INNER_IN_EX || event_list[idx1].event_type == INNER_IN_TOP_EX || event_list[idx1].event_type == INNER_IN_BOTTOM_EX) &&
                (event_list[idx2].event_type == OUT_EX || event_list[idx2].event_type == OUT_TOP_EX || event_list[idx2].event_type == OUT_BOTTOM_EX || event_list[idx2].event_type == INNER_OUT_EX || event_list[idx2].event_type == INNER_OUT_TOP_EX || event_list[idx2].event_type == INNER_OUT_BOTTOM_EX))
            {
                if (idx1 < idx2)
                {
                    for (int j = idx1 + 1; j < idx2; j++)
                    {
                        if (j < (int)event_list.size() && event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = FLOOR;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                }
                else
                {
                    for (int j = idx1 + 1; j < (int)event_list.size(); j++)
                    {
                        if (event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = FLOOR;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                    for (int k = 0; k < idx2; k++)
                    {
                        if (k < (int)event_list.size() && event_list[k].event_type != MIDDLE)
                        {
                            event_list[k].event_type = FLOOR;
                            ceiling_floor_index_list.emplace_back(k);
                        }
                    }
                }
            }

            temp_index = in_out_index_list.front();
            in_out_index_list.pop_front();
            in_out_index_list.emplace_back(temp_index);
        }

        if (!ceiling_floor_index_list.empty())
        {
            // filter ceiling and floor  过滤顶部和底部
            for (int i = 0; i < (int)ceiling_floor_index_list.size() - 1; i++)
            {
                int idx1 = ceiling_floor_index_list[i];
                int idx2 = ceiling_floor_index_list[i + 1];

                if (idx1 < 0 || idx1 >= (int)event_list.size() || idx2 < 0 || idx2 >= (int)event_list.size())
                {
                    continue;
                }

                if (event_list[idx1].event_type == CEILING && event_list[idx2].event_type == CEILING && event_list[idx1].x == event_list[idx2].x)
                {
                    if (event_list[idx1].y > event_list[idx2].y)
                    {
                        event_list[idx2].event_type = MIDDLE;
                    }
                    else
                    {
                        event_list[idx1].event_type = MIDDLE;
                    }
                }
                if (event_list[idx1].event_type == FLOOR && event_list[idx2].event_type == FLOOR && event_list[idx1].x == event_list[idx2].x)
                {
                    if (event_list[idx1].y < event_list[idx2].y)
                    {
                        event_list[idx2].event_type = MIDDLE;
                    }
                    else
                    {
                        event_list[idx1].event_type = MIDDLE;
                    }
                }
            }

            // 处理首尾相连的情况
            if (!ceiling_floor_index_list.empty())
            {
                int back_idx = ceiling_floor_index_list.back();
                int front_idx = ceiling_floor_index_list.front();

                if (back_idx >= 0 && back_idx < (int)event_list.size() &&
                    front_idx >= 0 && front_idx < (int)event_list.size())
                {

                    if (event_list[back_idx].event_type == CEILING && event_list[front_idx].event_type == CEILING &&
                        event_list[back_idx].x == event_list[front_idx].x)
                    {
                        if (event_list[back_idx].y > event_list[front_idx].y)
                        {
                            event_list[front_idx].event_type = MIDDLE;
                        }
                        else
                        {
                            event_list[back_idx].event_type = MIDDLE;
                        }
                    }
                    if (event_list[back_idx].event_type == FLOOR && event_list[front_idx].event_type == FLOOR &&
                        event_list[back_idx].x == event_list[front_idx].x)
                    {
                        if (event_list[back_idx].y < event_list[front_idx].y)
                        {
                            event_list[front_idx].event_type = MIDDLE;
                        }
                        else
                        {
                            event_list[back_idx].event_type = MIDDLE;
                        }
                    }
                }
            }
            return true;
        }
        else return false;
    }

    // 对每个轮廓点做属性分类（特征点）点集默认是逆时针
    bool CoveragePlanner::allocateObstacleEventType(const cv::Mat &map, std::vector<Event> &event_list)
    {
        ROS_INFO("[allocateObstacleEventType] Processing %zu events on %dx%d map", event_list.size(), map.cols, map.rows);

        // 先修正所有事件点的坐标，确保在图像范围内
        for (auto &event : event_list)
        {
            if (event.x < 0 || event.x >= map.cols || event.y < 0 || event.y >= map.rows)
            {
                ROS_WARN("[allocateObstacleEventType] Event point (%d, %d) out of map bounds (%dx%d). Clamping.",
                         event.x, event.y, map.cols, map.rows);
                event.x = std::max(0, std::min(event.x, map.cols - 1));
                event.y = std::max(0, std::min(event.y, map.rows - 1));
            }
        }

        int index_offset;
        // 存放各种in和out的index
        std::deque<int> in_out_index_list;

        int N = event_list.size();
        for (int i = 0; i < N; i++)
        {
            // 计算前后索引，确保安全
            int prev_idx = ((i - 1) % N + N) % N;
            int next_idx = ((i + 1) % N + N) % N;

            // 安全检查，防止越界
            if (prev_idx < 0 || prev_idx >= N || next_idx < 0 || next_idx >= N)
            {
                ROS_WARN("[allocateObstacleEventType] Invalid index calculation: i=%d, N=%d, prev=%d, next=%d",
                         i, N, prev_idx, next_idx);
                continue;
            }

            /** // 当前点的x 比 左右两个点的x 都要小
             *    ----- (逆时针)
             *  -          IN
             *    -----
             */
            if (event_list[i].x < event_list[prev_idx].x && event_list[i].x < event_list[next_idx].x)
            {
                event_list[i].event_type = IN;
                in_out_index_list.emplace_back(i);
            }

            /** // 当前的 x 比 前面的x要小 且 等于后面的x 且 小于后面的y值，  向后寻找 直到找到x值更大 且 y值更大
             *    --------  （逆时针）
             *   -           IN_TOP
             *   -
             *    --------
             */
            if (event_list[i].x < event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y < event_list[next_idx].y)
            {
                index_offset = 2;
                // 安全检查，防止无限循环
                int max_offset = std::min(N, 100); // 限制最大搜索偏移
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_TOP;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            /** // 当前的 x 等于的前面x 且小于后面的x 且 小于前面的y值， 向前寻找 直到找到x值更大 且 y值更大
             *    -------  （顺时针）
             *   -          IN_TOP
             *   -
             *    -------
             */
            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x < event_list[next_idx].x && event_list[i].y < event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_TOP;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            /**
             *    -------  （顺时针）
             *   -
             *   -          IN_BOTTOM
             *    -------
             */
            if (event_list[i].x < event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y > event_list[next_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_BOTTOM;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            /**
             *    -------  （逆时针）
             *   -
             *   -          IN_BOTTOM
             *    -------
             */
            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x < event_list[next_idx].x && event_list[i].y > event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x < event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = IN_BOTTOM;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            /**
             *    -
             *    -    MIDDLE
             *    -
             */
            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x)
            {
                event_list[i].event_type = MIDDLE;
            }

            /**
             *    --------
             *            -  OUT
             *    --------
             */
            if (event_list[i].x > event_list[prev_idx].x && event_list[i].x > event_list[next_idx].x)
            {
                event_list[i].event_type = OUT;
                in_out_index_list.emplace_back(i);
            }

            /**
             *   ----------     (逆时针)
             *             -    OUT_TOP
             *             -
             *   ----------
             */
            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x > event_list[next_idx].x && event_list[i].y < event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_TOP;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            /**
             *   ----------     (顺时针)
             *             -    OUT_TOP
             *             -
             *   ----------
             */
            if (event_list[i].x > event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y < event_list[next_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y < event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_TOP;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }

            /**
             *   ----------     (顺时针)
             *             -
             *             -    OUT_BOTTOM
             *   ----------
             */
            if (event_list[i].x == event_list[prev_idx].x && event_list[i].x > event_list[next_idx].x && event_list[i].y > event_list[prev_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i - index_offset + N) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i - index_offset + N) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_BOTTOM;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }
            /**
             *   ----------     (逆时针)
             *             -
             *             -    OUT_BOTTOM
             *   ----------
             */
            if (event_list[i].x > event_list[prev_idx].x && event_list[i].x == event_list[next_idx].x && event_list[i].y > event_list[next_idx].y)
            {
                index_offset = 2;
                int max_offset = std::min(N, 100);
                while (index_offset < max_offset && event_list[i].x == event_list[(i + index_offset) % N].x)
                {
                    index_offset++;
                }
                if (index_offset < max_offset)
                {
                    int target_idx = (i + index_offset) % N;
                    if (event_list[i].x > event_list[target_idx].x && event_list[i].y > event_list[target_idx].y)
                    {
                        event_list[i].event_type = OUT_BOTTOM;
                        in_out_index_list.emplace_back(i);
                    }
                }
            }
        }

        // determine inner 判断内部点或者是外部点
        Point2D neighbor_point;
        int temp_index;
        for (auto in_out_index : in_out_index_list)
        {
            // 安全检查索引
            if (in_out_index < 0 || in_out_index >= (int)event_list.size())
            {
                ROS_WARN("[allocateObstacleEventType] Invalid in_out_index: %d (size=%zu)",
                         in_out_index, event_list.size());
                continue;
            }

            Event &event = event_list[in_out_index];

            // 安全检查坐标
            if (event.x < 0 || event.x >= map.cols || event.y < 0 || event.y >= map.rows)
            {
                ROS_WARN("[allocateObstacleEventType] Event (%d, %d) out of bounds (%dx%d)",
                         event.x, event.y, map.cols, map.rows);
                continue;
            }

            if (event.event_type == OUT)
            {
                // 检查邻居点是否在图像范围内
                int neighbor_x = event.x + 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(0, 0, 0))
                    {
                        event.event_type = INNER_OUT;
                    }
                }
            }

            if (event.event_type == OUT_TOP)
            {
                int neighbor_x = event.x + 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(0, 0, 0))
                    {
                        event.event_type = INNER_OUT_TOP;
                    }
                }
            }

            if (event.event_type == OUT_BOTTOM)
            {
                int neighbor_x = event.x + 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(0, 0, 0))
                    {
                        event.event_type = INNER_OUT_BOTTOM;
                    }
                }
            }

            if (event.event_type == IN)
            {
                int neighbor_x = event.x - 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(0, 0, 0))
                    {
                        event.event_type = INNER_IN;
                    }
                }
            }

            if (event.event_type == IN_TOP)
            {
                int neighbor_x = event.x - 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(0, 0, 0))
                    {
                        event.event_type = INNER_IN_TOP;
                    }
                }
            }

            if (event.event_type == IN_BOTTOM)
            {
                int neighbor_x = event.x - 1;
                int neighbor_y = event.y;

                if (neighbor_x >= 0 && neighbor_x < map.cols && neighbor_y >= 0 && neighbor_y < map.rows)
                {
                    cv::Vec3b pixel_value = map.at<cv::Vec3b>(neighbor_y, neighbor_x);
                    if (pixel_value == cv::Vec3b(0, 0, 0))
                    {
                        event.event_type = INNER_IN_BOTTOM;
                    }
                }
            }
        }

        // determine floor and ceiling 判断下面点、上面点
        std::deque<int> ceiling_floor_index_list;
        for (int i = 0; i < in_out_index_list.size(); i++)
        {
            // 确保有足够的索引
            if (in_out_index_list.size() < 2)
            {
                break;
            }

            int idx1 = in_out_index_list[0];
            int idx2 = in_out_index_list[1];

            // 安全检查索引
            if (idx1 < 0 || idx1 >= (int)event_list.size() || idx2 < 0 || idx2 >= (int)event_list.size())
            {
                ROS_WARN("[allocateObstacleEventType] Invalid indices: %d, %d (size=%zu)",
                         idx1, idx2, event_list.size());
                temp_index = in_out_index_list.front();
                in_out_index_list.pop_front();
                in_out_index_list.emplace_back(temp_index);
                continue;
            }

            if (
                (event_list[idx1].event_type == OUT || event_list[idx1].event_type == OUT_TOP || event_list[idx1].event_type == OUT_BOTTOM || event_list[idx1].event_type == INNER_OUT || event_list[idx1].event_type == INNER_OUT_TOP || event_list[idx1].event_type == INNER_OUT_BOTTOM) &&
                (event_list[idx2].event_type == IN || event_list[idx2].event_type == IN_TOP || event_list[idx2].event_type == IN_BOTTOM || event_list[idx2].event_type == INNER_IN || event_list[idx2].event_type == INNER_IN_TOP || event_list[idx2].event_type == INNER_IN_BOTTOM))
            {
                if (idx1 < idx2)
                {
                    for (int j = idx1 + 1; j < idx2; j++)
                    {
                        if (j < (int)event_list.size() && event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = FLOOR;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                }
                else
                {
                    for (int j = idx1 + 1; j < (int)event_list.size(); j++)
                    {
                        if (event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = FLOOR;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                    for (int k = 0; k < idx2; k++)
                    {
                        if (k < (int)event_list.size() && event_list[k].event_type != MIDDLE)
                        {
                            event_list[k].event_type = FLOOR;
                            ceiling_floor_index_list.emplace_back(k);
                        }
                    }
                }
            }

            if (
                (event_list[idx1].event_type == IN || event_list[idx1].event_type == IN_TOP || event_list[idx1].event_type == IN_BOTTOM || event_list[idx1].event_type == INNER_IN || event_list[idx1].event_type == INNER_IN_TOP || event_list[idx1].event_type == INNER_IN_BOTTOM) &&
                (event_list[idx2].event_type == OUT || event_list[idx2].event_type == OUT_TOP || event_list[idx2].event_type == OUT_BOTTOM || event_list[idx2].event_type == INNER_OUT || event_list[idx2].event_type == INNER_OUT_TOP || event_list[idx2].event_type == INNER_OUT_BOTTOM))
            {
                if (idx1 < idx2)
                {
                    for (int j = idx1 + 1; j < idx2; j++)
                    {
                        if (j < (int)event_list.size() && event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = CEILING;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                }
                else
                {
                    for (int j = idx1 + 1; j < (int)event_list.size(); j++)
                    {
                        if (event_list[j].event_type != MIDDLE)
                        {
                            event_list[j].event_type = CEILING;
                            ceiling_floor_index_list.emplace_back(j);
                        }
                    }
                    for (int k = 0; k < idx2; k++)
                    {
                        if (k < (int)event_list.size() && event_list[k].event_type != MIDDLE)
                        {
                            event_list[k].event_type = CEILING;
                            ceiling_floor_index_list.emplace_back(k);
                        }
                    }
                }
            }

            temp_index = in_out_index_list.front();
            in_out_index_list.pop_front();
            in_out_index_list.emplace_back(temp_index);
        }

        // filter ceiling and floor  进一步区分上面点和下面点 滤出中间点
        if (!ceiling_floor_index_list.empty())
        {
            for (int i = 0; i < (int)ceiling_floor_index_list.size() - 1; i++)
            {
                int idx1 = ceiling_floor_index_list[i];
                int idx2 = ceiling_floor_index_list[i + 1];

                if (idx1 < 0 || idx1 >= (int)event_list.size() || idx2 < 0 || idx2 >= (int)event_list.size())
                {
                    continue;
                }

                if (event_list[idx1].event_type == CEILING && event_list[idx2].event_type == CEILING && event_list[idx1].x == event_list[idx2].x)
                {
                    if (event_list[idx1].y > event_list[idx2].y)
                    {
                        event_list[idx2].event_type = MIDDLE;
                    }
                    else
                    {
                        event_list[idx1].event_type = MIDDLE;
                    }
                }
                if (event_list[idx1].event_type == FLOOR && event_list[idx2].event_type == FLOOR && event_list[idx1].x == event_list[idx2].x)
                {
                    if (event_list[idx1].y < event_list[idx2].y)
                    {
                        event_list[idx2].event_type = MIDDLE;
                    }
                    else
                    {
                        event_list[idx1].event_type = MIDDLE;
                    }
                }
            }

            // 处理首尾相连的情况
            if (!ceiling_floor_index_list.empty())
            {
                int back_idx = ceiling_floor_index_list.back();
                int front_idx = ceiling_floor_index_list.front();

                if (back_idx >= 0 && back_idx < (int)event_list.size() &&
                    front_idx >= 0 && front_idx < (int)event_list.size())
                {

                    if (event_list[back_idx].event_type == CEILING && event_list[front_idx].event_type == CEILING &&
                        event_list[back_idx].x == event_list[front_idx].x)
                    {
                        if (event_list[back_idx].y > event_list[front_idx].y)
                        {
                            event_list[front_idx].event_type = MIDDLE;
                        }
                        else
                        {
                            event_list[back_idx].event_type = MIDDLE;
                        }
                    }
                    if (event_list[back_idx].event_type == FLOOR && event_list[front_idx].event_type == FLOOR &&
                        event_list[back_idx].x == event_list[front_idx].x)
                    {
                        if (event_list[back_idx].y < event_list[front_idx].y)
                        {
                            event_list[front_idx].event_type = MIDDLE;
                        }
                        else
                        {
                            event_list[back_idx].event_type = MIDDLE;
                        }
                    }
                }
            }
            return true;
        }
        else return false;
    }

    // 对障碍物的点集属性进行标记
    std::vector<Event> CoveragePlanner::generateObstacleEventList(const cv::Mat &map, const PolygonList &polygons)
    {
        std::vector<Event> event_list;
        std::vector<Event> event_sublist;
        for (int i = 0; i < polygons.size(); i++)
        {
            event_sublist = initializeEventList(polygons[i], i);
            allocateObstacleEventType(map, event_sublist);
            event_list.insert(event_list.end(), event_sublist.begin(), event_sublist.end());
            event_sublist.clear();
        }
        std::sort(event_list.begin(), event_list.end());
        return event_list;
    }

    // 对墙体的点集属性进行标记
    std::vector<Event> CoveragePlanner::generateWallEventList(const cv::Mat &map, const Polygon &external_contour)
    {
        std::vector<Event> event_list;
        event_list = initializeEventList(external_contour, INT_MAX);
        allocateWallEventType(map, event_list);
        std::sort(event_list.begin(), event_list.end());
        return event_list;
    }

    // 简单根据x 的值进行分组
    std::deque<std::deque<Event>> CoveragePlanner::sliceListGenerator(const std::vector<Event> &wall_event_list, const std::vector<Event> &obstacle_event_list)
    {
        std::vector<Event> event_list;
        event_list.insert(event_list.end(), obstacle_event_list.begin(), obstacle_event_list.end());
        event_list.insert(event_list.end(), wall_event_list.begin(), wall_event_list.end());
        std::sort(event_list.begin(), event_list.end());
        std::cout << "event_list.size():" << event_list.size() << std::endl;

        std::deque<std::deque<Event>> slice_list;
        std::deque<Event> slice;
        // 最小的x
        int x = event_list.front().x;
        // 找出相同的x,进行粗暴的分组
        for (auto event : event_list)
        {
            if (event.x != x)
            {
                slice_list.emplace_back(slice);
                x = event.x;
                slice.clear();
                slice.emplace_back(event);
            }
            else
            {
                slice.emplace_back(event);
            }
        }
        slice_list.emplace_back(slice);
        return slice_list;
    }

    void CoveragePlanner::executeOpenOperation(std::vector<CellNode> &cell_graph, int curr_cell_idx, Point2D in, Point2D c, Point2D f, bool rewrite)
    {

        CellNode top_cell, bottom_cell;

        top_cell.ceiling.emplace_back(c);
        top_cell.floor.emplace_back(in);

        bottom_cell.ceiling.emplace_back(in);
        bottom_cell.floor.emplace_back(f);

        if (!rewrite)
        {
            int top_cell_index = cell_graph.size();
            int bottom_cell_index = cell_graph.size() + 1;

            top_cell.cellIndex = top_cell_index;
            bottom_cell.cellIndex = bottom_cell_index;
            cell_graph.emplace_back(top_cell);
            cell_graph.emplace_back(bottom_cell);

            cell_graph[top_cell_index].neighbor_indices.emplace_back(curr_cell_idx);
            cell_graph[bottom_cell_index].neighbor_indices.emplace_front(curr_cell_idx);

            cell_graph[curr_cell_idx].neighbor_indices.emplace_front(top_cell_index);
            cell_graph[curr_cell_idx].neighbor_indices.emplace_front(bottom_cell_index);
        }
        else
        {
            cell_graph[curr_cell_idx].ceiling.assign(top_cell.ceiling.begin(), top_cell.ceiling.end());
            cell_graph[curr_cell_idx].floor.assign(top_cell.floor.begin(), top_cell.floor.end());

            int bottom_cell_index = cell_graph.size();
            bottom_cell.cellIndex = bottom_cell_index;
            cell_graph.emplace_back(bottom_cell);

            cell_graph[cell_graph[curr_cell_idx].neighbor_indices.back()].neighbor_indices.emplace_back(bottom_cell_index);
            cell_graph[bottom_cell_index].neighbor_indices.emplace_back(cell_graph[curr_cell_idx].neighbor_indices.back());
        }
    }

    void CoveragePlanner::executeOpenOperation(std::vector<CellNode> &cell_graph, int curr_cell_idx, Point2D in_top, Point2D in_bottom, Point2D c, Point2D f, bool rewrite)
    {

        CellNode top_cell, bottom_cell;

        top_cell.ceiling.emplace_back(c);
        top_cell.floor.emplace_back(in_top);

        bottom_cell.ceiling.emplace_back(in_bottom);
        bottom_cell.floor.emplace_back(f);

        if (!rewrite)
        {
            int top_cell_index = cell_graph.size();
            int bottom_cell_index = cell_graph.size() + 1;

            top_cell.cellIndex = top_cell_index;
            bottom_cell.cellIndex = bottom_cell_index;
            cell_graph.emplace_back(top_cell);
            cell_graph.emplace_back(bottom_cell);

            cell_graph[top_cell_index].neighbor_indices.emplace_back(curr_cell_idx);
            cell_graph[bottom_cell_index].neighbor_indices.emplace_front(curr_cell_idx);

            cell_graph[curr_cell_idx].neighbor_indices.emplace_front(top_cell_index);
            cell_graph[curr_cell_idx].neighbor_indices.emplace_front(bottom_cell_index);
        }
        else
        {
            cell_graph[curr_cell_idx].ceiling.assign(top_cell.ceiling.begin(), top_cell.ceiling.end());
            cell_graph[curr_cell_idx].floor.assign(top_cell.floor.begin(), top_cell.floor.end());

            int bottom_cell_index = cell_graph.size();
            bottom_cell.cellIndex = bottom_cell_index;
            cell_graph.emplace_back(bottom_cell);

            cell_graph[cell_graph[curr_cell_idx].neighbor_indices.back()].neighbor_indices.emplace_back(bottom_cell_index);
            cell_graph[bottom_cell_index].neighbor_indices.emplace_back(cell_graph[curr_cell_idx].neighbor_indices.back());
        }
    }

    void CoveragePlanner::executeFloorOperation(std::vector<CellNode> &cell_graph, int curr_cell_idx, const Point2D &floor_point)
    {
        ROS_WARN("[executeFloorOperation] START: curr_cell_idx=%d, floor_point=(%d,%d), cell_graph.size=%zu",
                 curr_cell_idx, floor_point.x, floor_point.y, cell_graph.size());
        
        // 检查 curr_cell_idx 有效性
        if (curr_cell_idx < 0) {
            ROS_ERROR("[executeFloorOperation] curr_cell_idx=%d is NEGATIVE! Abort.", curr_cell_idx);
            return;
        }
        if (curr_cell_idx >= (int)cell_graph.size()) {
            ROS_ERROR("[executeFloorOperation] curr_cell_idx=%d >= cell_graph.size=%zu! Abort.", 
                      curr_cell_idx, cell_graph.size());
            return;
        }
        
        // 检查 cell_graph[curr_cell_idx] 的有效性
        CellNode &cell = cell_graph[curr_cell_idx];
        ROS_WARN("[executeFloorOperation] Accessing cell_graph[%d]: cellIndex=%d, ceiling.size=%zu, floor.size=%zu",
                 curr_cell_idx, cell.cellIndex, cell.ceiling.size(), cell.floor.size());
        
        // 执行操作
        cell.floor.emplace_back(floor_point);
        
        ROS_WARN("[executeFloorOperation] END: floor.size now=%zu", cell.floor.size());
    }
    
    void CoveragePlanner::executeCeilOperation(std::vector<CellNode> &cell_graph, int curr_cell_idx, const Point2D &ceil_point)
    {
        ROS_WARN("[executeCeilOperation] START: curr_cell_idx=%d, ceil_point=(%d,%d), cell_graph.size=%zu",
                 curr_cell_idx, ceil_point.x, ceil_point.y, cell_graph.size());
        
        // 检查 curr_cell_idx 有效性
        if (curr_cell_idx < 0) {
            ROS_ERROR("[executeCeilOperation] curr_cell_idx=%d is NEGATIVE! Abort.", curr_cell_idx);
            return;
        }
        if (curr_cell_idx >= (int)cell_graph.size()) {
            ROS_ERROR("[executeCeilOperation] curr_cell_idx=%d >= cell_graph.size=%zu! Abort.", 
                      curr_cell_idx, cell_graph.size());
            return;
        }
        
        // 检查 cell_graph[curr_cell_idx] 的有效性
        CellNode &cell = cell_graph[curr_cell_idx];
        ROS_WARN("[executeCeilOperation] Accessing cell_graph[%d]: cellIndex=%d, ceiling.size=%zu, floor.size=%zu",
                 curr_cell_idx, cell.cellIndex, cell.ceiling.size(), cell.floor.size());
        
        // 执行操作
        cell.ceiling.emplace_back(ceil_point);
        
        ROS_WARN("[executeCeilOperation] END: ceiling.size now=%zu", cell.ceiling.size());
    }
    
    int CoveragePlanner::countCells(const std::deque<Event> &slice, int curr_idx)
    {
        ROS_WARN("[countCells] START: slice.size=%zu, curr_idx=%d", slice.size(), curr_idx);
        
        // 检查参数
        if (curr_idx < 0) {
            ROS_ERROR("[countCells] curr_idx=%d is NEGATIVE! Return 0.", curr_idx);
            return 0;
        }
        if (curr_idx > (int)slice.size()) {
            ROS_ERROR("[countCells] curr_idx=%d > slice.size=%zu! Return 0.", curr_idx, slice.size());
            return 0;
        }
        
        int cell_num = 0;
        std::string counted_types;  // 记录统计了哪些类型
        
        for (int i = 0; i < curr_idx; i++)
        {
            int et = slice[i].event_type;
            bool counted = false;
            
            if ((et == IN) || (et == IN_TOP) || (et == INNER_IN) || 
                (et == INNER_IN_BOTTOM) || (et == FLOOR) || 
                (et == IN_BOTTOM_EX) || (et == INNER_IN_EX) || 
                (et == INNER_IN_TOP_EX))
            {
                cell_num++;
                counted = true;
            }
            
            // 记录每个事件的详细信息
            ROS_WARN("[countCells] i=%d: type=%d, pos=(%d,%d), counted=%s, cell_num_now=%d",
                     i, et, slice[i].x, slice[i].y, 
                     counted ? "YES" : "NO", cell_num);
        }
        
        ROS_WARN("[countCells] END: returning cell_num=%d", cell_num);
        return cell_num;
    }

    void CoveragePlanner::executeInnerCloseOperation(std::vector<CellNode> &cell_graph, int curr_cell_idx, Point2D inner_out)
    {
        cell_graph[curr_cell_idx].ceiling.emplace_back(inner_out);
        cell_graph[curr_cell_idx].floor.emplace_back(inner_out);
    }

    void CoveragePlanner::executeInnerCloseOperation(std::vector<CellNode> &cell_graph, int curr_cell_idx, Point2D inner_out_top, Point2D inner_out_bottom)
    {
        cell_graph[curr_cell_idx].ceiling.emplace_back(inner_out_top);
        cell_graph[curr_cell_idx].floor.emplace_back(inner_out_bottom);
    }

    void CoveragePlanner::executeInnerOpenOperation(std::vector<CellNode> &cell_graph, Point2D inner_in)
    {
        CellNode new_cell;
        new_cell.ceiling.emplace_back(inner_in);
        new_cell.floor.emplace_back(inner_in);
        new_cell.cellIndex = cell_graph.size();
        cell_graph.emplace_back(new_cell);
    }

    void CoveragePlanner::executeInnerOpenOperation(std::vector<CellNode> &cell_graph, Point2D inner_in_top, Point2D inner_in_bottom)
    {
        CellNode new_cell;

        new_cell.ceiling.emplace_back(inner_in_top);
        new_cell.floor.emplace_back(inner_in_bottom);

        int new_cell_index = cell_graph.size();

        new_cell.cellIndex = new_cell_index;
        cell_graph.emplace_back(new_cell);
    }

    void CoveragePlanner::executeCloseOperation(std::vector<CellNode> &cell_graph, int top_cell_idx, int bottom_cell_idx, Point2D c, Point2D f, bool rewrite)
    {
        CellNode new_cell;

        new_cell.ceiling.emplace_back(c);
        new_cell.floor.emplace_back(f);

        if (!rewrite)
        {
            int new_cell_idx = cell_graph.size();
            new_cell.cellIndex = new_cell_idx;

            cell_graph.emplace_back(new_cell);

            cell_graph[new_cell_idx].neighbor_indices.emplace_back(top_cell_idx);
            cell_graph[new_cell_idx].neighbor_indices.emplace_back(bottom_cell_idx);

            cell_graph[top_cell_idx].neighbor_indices.emplace_front(new_cell_idx);
            cell_graph[bottom_cell_idx].neighbor_indices.emplace_back(new_cell_idx);
        }
        else
        {
            cell_graph[top_cell_idx].ceiling.assign(new_cell.ceiling.begin(), new_cell.ceiling.end());
            cell_graph[top_cell_idx].floor.assign(new_cell.floor.begin(), new_cell.floor.end());

            cell_graph[top_cell_idx].neighbor_indices.emplace_back(bottom_cell_idx);
            cell_graph[bottom_cell_idx].neighbor_indices.emplace_back(top_cell_idx);
        }
    }

    std::deque<Event> CoveragePlanner::filterSlice(const std::deque<Event> &slice)
    {
        std::deque<Event> filtered_slice;

        if (slice.empty())
        {
            ROS_WARN("[filterSlice] Input slice is empty");
            return filtered_slice;
        }

        int kept_count = 0;
        int filtered_count = 0;

        for (const auto &event : slice)
        {
            // 滤除中间和处于初始状态的
            if (event.event_type != MIDDLE && event.event_type != UNALLOCATED)
            {
                filtered_slice.emplace_back(event);
                kept_count++;
            }
            else
            {
                filtered_count++;
            }
        }

        ROS_INFO("[filterSlice] Kept %d events, filtered %d events", kept_count, filtered_count);
        ROS_INFO("[filterSlice] Size of filterSlice is %d", filtered_slice.size());

        return filtered_slice;
    }

    // 区域分解
    void CoveragePlanner::executeCellDecomposition(std::vector<CellNode> &cell_graph, const std::deque<std::deque<Event>> &slice_list)
    {
        std::vector<int> cell_index_slice;
        std::vector<int> original_cell_index_slice;
        int curr_cell_idx = INT_MAX;
        int top_cell_idx = INT_MAX;
        int bottom_cell_idx = INT_MAX;

        Point2D c, f;
        int c_index = INT_MAX;
        int f_index = INT_MAX;
        int min_dist = INT_MAX;

        int event_y = INT_MAX;

        bool rewrite = false;

        std::vector<int> sub_cell_index_slices;
        std::deque<Event> curr_slice;

        int cell_counter = 0;

        for (const auto &raw_slice : slice_list)
        {
            curr_slice = filterSlice(raw_slice);

            original_cell_index_slice.assign(cell_index_slice.begin(), cell_index_slice.end());

            for (int j = 0; j < curr_slice.size(); j++)
            {
                if (curr_slice[j].event_type == INNER_IN_EX)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k]) == original_cell_index_slice.end(); // 若为true，则覆盖

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            curr_cell_idx = cell_index_slice[k];
                            executeOpenOperation(cell_graph, curr_cell_idx,
                                                 Point2D(curr_slice[j].x, curr_slice[j].y),
                                                 c,
                                                 f,
                                                 rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                                sub_cell_index_slices.clear();
                                sub_cell_index_slices = {int(cell_graph.size() - 2), int(cell_graph.size() - 1)};
                                cell_index_slice.insert(cell_index_slice.begin() + k, sub_cell_index_slices.begin(), sub_cell_index_slices.end());
                            }
                            else
                            {
                                cell_index_slice.insert(cell_index_slice.begin() + k + 1, int(cell_graph.size() - 1));
                            }

                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }
                if (curr_slice[j].event_type == INNER_OUT_EX)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 1; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k - 1]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k - 1]) == original_cell_index_slice.end();

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            top_cell_idx = cell_index_slice[k - 1];
                            bottom_cell_idx = cell_index_slice[k];

                            executeCloseOperation(cell_graph, top_cell_idx, bottom_cell_idx,
                                                  c,
                                                  f,
                                                  rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.insert(cell_index_slice.begin() + k - 1, int(cell_graph.size() - 1));
                            }
                            else
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                            }

                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == INNER_IN_BOTTOM_EX)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k]) == original_cell_index_slice.end();

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            curr_cell_idx = cell_index_slice[k];
                            executeOpenOperation(cell_graph, curr_cell_idx,
                                                 Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // in top
                                                 Point2D(curr_slice[j].x, curr_slice[j].y),         // in bottom
                                                 c,
                                                 f,
                                                 rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                                sub_cell_index_slices.clear();
                                sub_cell_index_slices = {int(cell_graph.size() - 2), int(cell_graph.size() - 1)};
                                cell_index_slice.insert(cell_index_slice.begin() + k, sub_cell_index_slices.begin(),
                                                        sub_cell_index_slices.end());
                            }
                            else
                            {
                                cell_index_slice.insert(cell_index_slice.begin() + k + 1, int(cell_graph.size() - 1));
                            }

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == INNER_OUT_BOTTOM_EX)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 1; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k - 1]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k - 1]) == original_cell_index_slice.end();

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            top_cell_idx = cell_index_slice[k - 1];
                            bottom_cell_idx = cell_index_slice[k];
                            executeCloseOperation(cell_graph, top_cell_idx, bottom_cell_idx,
                                                  c,
                                                  f,
                                                  rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.insert(cell_index_slice.begin() + k - 1, int(cell_graph.size() - 1));
                            }
                            else
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                            }

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == IN_EX)
                {
                    event_y = curr_slice[j].y;

                    if (!cell_index_slice.empty())
                    {
                        for (int k = 1; k < cell_index_slice.size(); k++)
                        {
                            if (event_y >= cell_graph[cell_index_slice[k - 1]].floor.back().y && event_y <= cell_graph[cell_index_slice[k]].ceiling.back().y)
                            {
                                executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_in
                                cell_index_slice.insert(cell_index_slice.begin() + k, int(cell_graph.size() - 1));
                                curr_slice[j].isUsed = true;
                                break;
                            }
                        }
                        if (event_y <= cell_graph[cell_index_slice.front()].ceiling.back().y)
                        {
                            executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_in
                            cell_index_slice.insert(cell_index_slice.begin(), int(cell_graph.size() - 1));
                            curr_slice[j].isUsed = true;
                        }
                        if (event_y >= cell_graph[cell_index_slice.back()].floor.back().y)
                        {
                            executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_in
                            cell_index_slice.insert(cell_index_slice.end(), int(cell_graph.size() - 1));
                            curr_slice[j].isUsed = true;
                        }
                    }
                    else
                    {
                        executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_in
                        cell_index_slice.emplace_back(int(cell_graph.size() - 1));
                        curr_slice[j].isUsed = true;
                    }
                }

                if (curr_slice[j].event_type == IN_BOTTOM_EX)
                {
                    event_y = curr_slice[j].y;

                    if (!cell_index_slice.empty())
                    {
                        for (int k = 1; k < cell_index_slice.size(); k++)
                        {
                            if (event_y >= cell_graph[cell_index_slice[k - 1]].floor.back().y && event_y <= cell_graph[cell_index_slice[k]].ceiling.back().y)
                            {

                                executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // inner_in_top,
                                                          Point2D(curr_slice[j].x, curr_slice[j].y));                    // inner_in_bottom

                                cell_index_slice.insert(cell_index_slice.begin() + k, int(cell_graph.size() - 1));

                                curr_slice[j - 1].isUsed = true;
                                curr_slice[j].isUsed = true;

                                break;
                            }
                        }
                        if (event_y <= cell_graph[cell_index_slice.front()].ceiling.back().y)
                        {

                            executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // inner_in_top,
                                                      Point2D(curr_slice[j].x, curr_slice[j].y));                    // inner_in_bottom

                            cell_index_slice.insert(cell_index_slice.begin(), int(cell_graph.size() - 1));

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;
                        }
                        if (event_y >= cell_graph[cell_index_slice.back()].floor.back().y)
                        {

                            executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // inner_in_top,
                                                      Point2D(curr_slice[j].x, curr_slice[j].y));                    // inner_in_bottom

                            cell_index_slice.insert(cell_index_slice.end(), int(cell_graph.size() - 1));

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;
                        }
                    }
                    else
                    {
                        executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // inner_in_top,
                                                  Point2D(curr_slice[j].x, curr_slice[j].y));                    // inner_in_bottom

                        cell_index_slice.emplace_back(int(cell_graph.size() - 1));

                        curr_slice[j - 1].isUsed = true;
                        curr_slice[j].isUsed = true;
                    }
                }

                if (curr_slice[j].event_type == OUT_EX)
                {
                    event_y = curr_slice[j].y;

                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y >= cell_graph[cell_index_slice[k]].ceiling.back().y && event_y <= cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            curr_cell_idx = cell_index_slice[k];
                            executeInnerCloseOperation(cell_graph, curr_cell_idx, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_out
                            cell_index_slice.erase(cell_index_slice.begin() + k);
                            curr_slice[j].isUsed = true;
                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == OUT_BOTTOM_EX)
                {
                    event_y = curr_slice[j].y;

                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y >= cell_graph[cell_index_slice[k]].ceiling.back().y && event_y <= cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            curr_cell_idx = cell_index_slice[k];
                            executeInnerCloseOperation(cell_graph, curr_cell_idx, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_out_top, inner_out_bottom
                            cell_index_slice.erase(cell_index_slice.begin() + k);
                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;
                            break;
                        }
                    }
                }
            }

            for (int j = 0; j < curr_slice.size(); j++)
            {
                if (curr_slice[j].event_type == IN)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k]) == original_cell_index_slice.end(); // 若为true，则覆盖

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            curr_cell_idx = cell_index_slice[k];
                            executeOpenOperation(cell_graph, curr_cell_idx,
                                                 Point2D(curr_slice[j].x, curr_slice[j].y),
                                                 c,
                                                 f,
                                                 rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                                sub_cell_index_slices.clear();
                                sub_cell_index_slices = {int(cell_graph.size() - 2), int(cell_graph.size() - 1)};
                                cell_index_slice.insert(cell_index_slice.begin() + k, sub_cell_index_slices.begin(), sub_cell_index_slices.end());
                            }
                            else
                            {
                                cell_index_slice.insert(cell_index_slice.begin() + k + 1, int(cell_graph.size() - 1));
                            }

                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }
                if (curr_slice[j].event_type == OUT)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 1; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k - 1]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k - 1]) == original_cell_index_slice.end();

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            top_cell_idx = cell_index_slice[k - 1];
                            bottom_cell_idx = cell_index_slice[k];

                            executeCloseOperation(cell_graph, top_cell_idx, bottom_cell_idx,
                                                  c,
                                                  f,
                                                  rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.insert(cell_index_slice.begin() + k - 1, int(cell_graph.size() - 1));
                            }
                            else
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                            }

                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == IN_BOTTOM)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k]) == original_cell_index_slice.end();

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            curr_cell_idx = cell_index_slice[k];
                            executeOpenOperation(cell_graph, curr_cell_idx,
                                                 Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // in top
                                                 Point2D(curr_slice[j].x, curr_slice[j].y),         // in bottom
                                                 c,
                                                 f,
                                                 rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                                sub_cell_index_slices.clear();
                                sub_cell_index_slices = {int(cell_graph.size() - 2), int(cell_graph.size() - 1)};
                                cell_index_slice.insert(cell_index_slice.begin() + k, sub_cell_index_slices.begin(),
                                                        sub_cell_index_slices.end());
                            }
                            else
                            {
                                cell_index_slice.insert(cell_index_slice.begin() + k + 1, int(cell_graph.size() - 1));
                            }

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == OUT_BOTTOM)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 1; k < cell_index_slice.size(); k++)
                    {
                        if (event_y > cell_graph[cell_index_slice[k - 1]].ceiling.back().y && event_y < cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(), cell_index_slice[k - 1]) == original_cell_index_slice.end();

                            min_dist = INT_MAX;
                            for (int m = 0; m < curr_slice.size(); m++)
                            {
                                if (abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[m].y - cell_graph[cell_index_slice[k - 1]].ceiling.back().y);
                                    c_index = m;
                                    c = Point2D(curr_slice[m].x, curr_slice[m].y);
                                }
                            }
                            curr_slice[c_index].isUsed = true;

                            min_dist = INT_MAX;
                            for (int n = 0; n < curr_slice.size(); n++)
                            {
                                if (abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y) < min_dist)
                                {
                                    min_dist = abs(curr_slice[n].y - cell_graph[cell_index_slice[k]].floor.back().y);
                                    f_index = n;
                                    f = Point2D(curr_slice[n].x, curr_slice[n].y);
                                }
                            }
                            curr_slice[f_index].isUsed = true;

                            top_cell_idx = cell_index_slice[k - 1];
                            bottom_cell_idx = cell_index_slice[k];
                            executeCloseOperation(cell_graph, top_cell_idx, bottom_cell_idx,
                                                  c,
                                                  f,
                                                  rewrite);

                            if (!rewrite)
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.erase(cell_index_slice.begin() + k - 1);
                                cell_index_slice.insert(cell_index_slice.begin() + k - 1, int(cell_graph.size() - 1));
                            }
                            else
                            {
                                cell_index_slice.erase(cell_index_slice.begin() + k);
                            }

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == INNER_IN)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 1; k < cell_index_slice.size(); k++)
                    {
                        if (event_y >= cell_graph[cell_index_slice[k - 1]].floor.back().y && event_y <= cell_graph[cell_index_slice[k]].ceiling.back().y)
                        {
                            executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_in
                            cell_index_slice.insert(cell_index_slice.begin() + k, int(cell_graph.size() - 1));
                            curr_slice[j].isUsed = true;
                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == INNER_IN_BOTTOM)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 1; k < cell_index_slice.size(); k++)
                    {
                        if (event_y >= cell_graph[cell_index_slice[k - 1]].floor.back().y && event_y <= cell_graph[cell_index_slice[k]].ceiling.back().y)
                        {

                            executeInnerOpenOperation(cell_graph, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), // inner_in_top,
                                                      Point2D(curr_slice[j].x, curr_slice[j].y));                    // inner_in_bottom

                            cell_index_slice.insert(cell_index_slice.begin() + k, int(cell_graph.size() - 1));

                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;

                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == INNER_OUT)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y >= cell_graph[cell_index_slice[k]].ceiling.back().y && event_y <= cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            curr_cell_idx = cell_index_slice[k];
                            executeInnerCloseOperation(cell_graph, curr_cell_idx, Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_out
                            cell_index_slice.erase(cell_index_slice.begin() + k);
                            curr_slice[j].isUsed = true;
                            break;
                        }
                    }
                }

                if (curr_slice[j].event_type == INNER_OUT_BOTTOM)
                {
                    event_y = curr_slice[j].y;
                    for (int k = 0; k < cell_index_slice.size(); k++)
                    {
                        if (event_y >= cell_graph[cell_index_slice[k]].ceiling.back().y && event_y <= cell_graph[cell_index_slice[k]].floor.back().y)
                        {
                            curr_cell_idx = cell_index_slice[k];
                            executeInnerCloseOperation(cell_graph, curr_cell_idx, Point2D(curr_slice[j - 1].x, curr_slice[j - 1].y), Point2D(curr_slice[j].x, curr_slice[j].y)); // inner_out_top, inner_out_bottom
                            cell_index_slice.erase(cell_index_slice.begin() + k);
                            curr_slice[j - 1].isUsed = true;
                            curr_slice[j].isUsed = true;
                            break;
                        }
                    }
                }
            }

            for (int j = 0; j < curr_slice.size(); j++)
            {
                if (curr_slice[j].event_type == CEILING)
                {
                    ROS_WARN("[CellDecomp] Processing CEILING at j=%d, pos=(%d,%d), isUsed=%d",
                             j, curr_slice[j].x, curr_slice[j].y, curr_slice[j].isUsed);
                    ROS_WARN("[CellDecomp] BEFORE countCells: cell_index_slice.size=%zu", cell_index_slice.size());
                    
                    cell_counter = countCells(curr_slice, j);
                    
                    ROS_WARN("[CellDecomp] AFTER countCells: cell_counter=%d", cell_counter);
                    
                    // 打印 cell_index_slice 内容
                    std::string cis_str;
                    for (size_t k = 0; k < cell_index_slice.size(); k++) 
                        cis_str += "[" + std::to_string(k) + "]=" + std::to_string(cell_index_slice[k]) + " ";
                    ROS_WARN("[CellDecomp] cell_index_slice: %s", cis_str.c_str());
                    
                    // 边界检查
                    if (cell_counter < 0 || cell_counter >= (int)cell_index_slice.size()) {
                        ROS_ERROR("[CellDecomp] cell_counter=%d OUT OF RANGE [0, %zu)! Skip CEILING.",
                                  cell_counter, cell_index_slice.size());
                        return;
                    }
                    
                    curr_cell_idx = cell_index_slice[cell_counter];
                    ROS_WARN("[CellDecomp] curr_cell_idx = cell_index_slice[%d] = %d", cell_counter, curr_cell_idx);
                    
                    if (!curr_slice[j].isUsed)
                    {
                        executeCeilOperation(cell_graph, curr_cell_idx, Point2D(curr_slice[j].x, curr_slice[j].y));
                        curr_slice[j].isUsed = true;
                    }
                }
                
                if (curr_slice[j].event_type == FLOOR)
                {
                    ROS_WARN("[CellDecomp] Processing FLOOR at j=%d, pos=(%d,%d), isUsed=%d",
                             j, curr_slice[j].x, curr_slice[j].y, curr_slice[j].isUsed);
                    ROS_WARN("[CellDecomp] BEFORE countCells: cell_index_slice.size=%zu", cell_index_slice.size());
                    
                    cell_counter = countCells(curr_slice, j);
                    
                    ROS_WARN("[CellDecomp] AFTER countCells: cell_counter=%d", cell_counter);
                    
                    // 打印 cell_index_slice 内容
                    std::string cis_str;
                    for (size_t k = 0; k < cell_index_slice.size(); k++) 
                        cis_str += "[" + std::to_string(k) + "]=" + std::to_string(cell_index_slice[k]) + " ";
                    ROS_WARN("[CellDecomp] cell_index_slice: %s", cis_str.c_str());
                    
                    // 边界检查
                    if (cell_counter < 0 || cell_counter >= (int)cell_index_slice.size()) {
                        ROS_ERROR("[CellDecomp] cell_counter=%d OUT OF RANGE [0, %zu)! Skip FLOOR.",
                                  cell_counter, cell_index_slice.size());
                        return;
                    }
                    
                    curr_cell_idx = cell_index_slice[cell_counter];
                    ROS_WARN("[CellDecomp] curr_cell_idx = cell_index_slice[%d] = %d", cell_counter, curr_cell_idx);
                    
                    if (!curr_slice[j].isUsed)
                    {
                        executeFloorOperation(cell_graph, curr_cell_idx, Point2D(curr_slice[j].x, curr_slice[j].y));
                        curr_slice[j].isUsed = true;
                    }
                }
            }
        }
    }
}
