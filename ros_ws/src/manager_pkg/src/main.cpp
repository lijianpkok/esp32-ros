#include <ros/ros.h>
#include "manager_pkg/map_manager.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "manager_node");
    ros::NodeHandle nh("~");
    std::string directory;
    nh.param<std::string>("map_directory", directory, "/userdata/ROSWork/maps");
    try {
        MapManager manager(nh, directory);
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL("Map manager: %s", error.what());
        return 1;
    }
    return 0;
}
