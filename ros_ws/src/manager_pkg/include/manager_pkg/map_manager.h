#ifndef MAP_MANAGER_H
#define MAP_MANAGER_H

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <string>
#include <manager_msgs/SaveMap.h>
#include <manager_msgs/LoadMap.h>
#include <manager_msgs/DeleteMap.h>
#include <manager_msgs/ListMaps.h>
#include <manager_msgs/StartMapping.h>
#include <manager_msgs/StopMapping.h>
#include <std_msgs/Bool.h>

class MapManager
{
public:
    MapManager(ros::NodeHandle &nh, std::string &map_directory);
    ~MapManager();

private:
    ros::NodeHandle nh_;
    std::string map_directory_;

    // 服务对象
    ros::ServiceServer list_maps_srv_;
    ros::ServiceServer load_map_srv_;
    ros::ServiceServer delete_map_srv_;
    ros::ServiceServer save_map_srv_;
    ros::ServiceServer start_mapping_srv_;
    ros::ServiceServer stop_mapping_srv_;

    // 状态标记
    int mapping_pid_ = -1;         // SLAM 映射进程的 PID，-1 表示未启动，否则表示建图中
    int nav_pid_ = -1;             // 导航进程的 PID，-1 表示未启动，否则表示加载了地图导航中
    std::string current_map_name_; // 当前加载的地图名称
    ros::Publisher switching_pub_;
    ros::Publisher emergency_pub_;
    bool stopCores();
    bool coreNodesGone();
    void switching(bool active);

    // 工具函数
    bool killProcessByPid(pid_t pid, int timeout_ms = 10000);
    // 服务回调
    bool listMapsCallback(manager_msgs::ListMaps::Request &req, manager_msgs::ListMaps::Response &res);
    bool loadMapCallback(manager_msgs::LoadMap::Request &req, manager_msgs::LoadMap::Response &res);
    bool deleteMapsCallback(manager_msgs::DeleteMap::Request &req, manager_msgs::DeleteMap::Response &res);
    bool saveMapCallback(manager_msgs::SaveMap::Request &req, manager_msgs::SaveMap::Response &res);
    bool startMappingCallback(manager_msgs::StartMapping::Request &req, manager_msgs::StartMapping::Response &res);
    bool stopMappingCallback(manager_msgs::StopMapping::Request &req, manager_msgs::StopMapping::Response &res);
};

#endif // MAP_MANAGER_H
