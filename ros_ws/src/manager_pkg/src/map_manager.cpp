#include "manager_pkg/map_manager.h"
#include "manager_pkg/map_name.h"
#include <ros/master.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace {
bool regularFile(const std::string &path)
{
    struct stat info;
    return lstat(path.c_str(), &info) == 0 && S_ISREG(info.st_mode);
}

// No shell expansion: map_directory and service arguments stay single argv items.
pid_t startProcess(const std::vector<std::string> &args)
{
    std::vector<char *> argv;
    for (const auto &arg : args) argv.push_back(const_cast<char *>(arg.c_str()));
    argv.push_back(nullptr);
    int errors[2];
    if (pipe(errors) != 0) return -1;
    if (fcntl(errors[1], F_SETFD, FD_CLOEXEC) < 0) {
        close(errors[0]); close(errors[1]); return -1;
    }
    const pid_t pid = fork();
    if (pid == 0) {
        close(errors[0]);
        if (setsid() >= 0) execvp(argv[0], argv.data());
        const int error = errno;
        const ssize_t written = write(errors[1], &error, sizeof(error));
        (void)written;
        _exit(127);
    }
    close(errors[1]);
    int error = 0;
    ssize_t count;
    do { count = read(errors[0], &error, sizeof(error)); } while (count < 0 && errno == EINTR);
    close(errors[0]);
    if (pid < 0) return -1;
    if (count != 0) {
        if (count < 0) kill(-pid, SIGKILL);
        while (waitpid(pid, nullptr, 0) < 0 && errno == EINTR) {}
        ROS_ERROR("exec failed: %s: %s", args[0].c_str(), strerror(error));
        return -1;
    }
    return pid;  // Exec succeeded; ROS node readiness is checked separately onsite.
}
}

MapManager::MapManager(ros::NodeHandle &nh, std::string &directory)
    : nh_(nh), map_directory_(directory)
{
    if (mkdir(directory.c_str(), 0755) != 0 && errno != EEXIST)
        throw std::runtime_error("cannot create map directory: " + directory);
    char *resolved = realpath(directory.c_str(), nullptr);
    if (!resolved) throw std::runtime_error("cannot resolve map directory");
    map_directory_ = resolved;
    free(resolved);
    struct stat info;
    if (stat(map_directory_.c_str(), &info) != 0 || !S_ISDIR(info.st_mode) ||
        access(map_directory_.c_str(), R_OK | W_OK | X_OK) != 0)
        throw std::runtime_error("map directory must be a writable directory owned/accessible by robot");
    switching_pub_ = nh_.advertise<std_msgs::Bool>("/navigation/mode_switching", 1, true);
    emergency_pub_ = nh_.advertise<std_msgs::Bool>("/navigation/emergency_stop", 1, true);
    switching(false);
    list_maps_srv_ = nh_.advertiseService("/manager/list_maps", &MapManager::listMapsCallback, this);
    load_map_srv_ = nh_.advertiseService("/manager/load_map", &MapManager::loadMapCallback, this);
    delete_map_srv_ = nh_.advertiseService("/manager/delete_map", &MapManager::deleteMapsCallback, this);
    save_map_srv_ = nh_.advertiseService("/manager/save_map", &MapManager::saveMapCallback, this);
    start_mapping_srv_ = nh_.advertiseService("/manager/start_mapping", &MapManager::startMappingCallback, this);
    stop_mapping_srv_ = nh_.advertiseService("/manager/stop_mapping", &MapManager::stopMappingCallback, this);
}

MapManager::~MapManager()
{
    switching(true);
    if (mapping_pid_ > 0) killProcessByPid(mapping_pid_, 20000);
    if (nav_pid_ > 0) killProcessByPid(nav_pid_, 20000);
}

void MapManager::switching(bool active)
{
    std_msgs::Bool message;
    message.data = active;
    switching_pub_.publish(message);
    if (active) {
        message.data = true;
        emergency_pub_.publish(message);
    }
}

bool MapManager::killProcessByPid(pid_t pid, int timeout_ms)
{
    if (pid <= 0) return true;
    if (kill(-pid, SIGINT) != 0 && errno != ESRCH) return false;
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(timeout_ms / 1000.0);
    while (ros::WallTime::now() < deadline) {
        waitpid(pid, nullptr, WNOHANG);
        if (kill(-pid, 0) != 0 && errno == ESRCH) return true;
        ros::WallDuration(0.05).sleep();
    }
    ROS_WARN("Core process group %d did not exit after SIGINT; escalating to SIGKILL", pid);
    if (kill(-pid, SIGKILL) != 0 && errno != ESRCH) return false;
    const ros::WallTime kill_deadline = ros::WallTime::now() + ros::WallDuration(1.0);
    while (ros::WallTime::now() < kill_deadline) {
        waitpid(pid, nullptr, WNOHANG);
        if (kill(-pid, 0) != 0 && errno == ESRCH) return true;
        ros::WallDuration(0.05).sleep();
    }
    return false;
}

bool MapManager::coreNodesGone()
{
    std::vector<std::string> nodes;
    if (!ros::master::getNodes(nodes)) return false;
    for (const std::string &name : nodes) {
        if (name == "/slam_gmapping" || name == "/map_server" || name == "/amcl" ||
            name == "/move_base" || name == "/navigation_supervisor") {
            ROS_ERROR("Refusing mode switch: core node still registered: %s", name.c_str());
            return false;
        }
    }
    return true;
}

bool MapManager::stopCores()
{
    switching(true);
    // Let the permanent safety gate publish zero before starting process cleanup.
    ros::WallDuration(0.10).sleep();
    bool stopped = true;
    if (mapping_pid_ > 0) {
        if (killProcessByPid(mapping_pid_, 20000)) mapping_pid_ = -1;
        else stopped = false;
    }
    if (nav_pid_ > 0) {
        if (killProcessByPid(nav_pid_, 20000)) nav_pid_ = -1;
        else stopped = false;
    }
    if (!stopped || !coreNodesGone()) return false; // Keep switching=true; fail closed.
    current_map_name_.clear();
    return true;
}

bool MapManager::listMapsCallback(manager_msgs::ListMaps::Request &, manager_msgs::ListMaps::Response &res)
{
    DIR *dir = opendir(map_directory_.c_str());
    if (!dir) return false;
    std::vector<std::string> names;
    while (struct dirent *entry = readdir(dir)) {
        const std::string filename(entry->d_name);
        if (filename.size() <= 5 || filename.substr(filename.size()-5) != ".yaml") continue;
        const std::string name = filename.substr(0, filename.size()-5);
        if (validMapName(name) && regularFile(map_directory_+"/"+name+".yaml") &&
            regularFile(map_directory_+"/"+name+".pgm")) names.push_back(name);
    }
    closedir(dir);
    std::sort(names.begin(), names.end());
    res.map_names.clear();
    for (const auto &name : names) {
        if (!res.map_names.empty()) res.map_names += ",";
        res.map_names += name;
    }
    return true;
}

bool MapManager::loadMapCallback(manager_msgs::LoadMap::Request &req, manager_msgs::LoadMap::Response &res)
{
    res.success = false;
    if (!validMapName(req.map_name)) { res.message = "invalid map name"; return true; }
    const std::string path = map_directory_+"/"+req.map_name;
    if (!regularFile(path+".yaml") || !regularFile(path+".pgm")) {
        res.message = "map yaml/pgm pair not found or not regular files"; return true;
    }
    if (!stopCores()) { res.message = "old core not fully stopped; mode remains blocked"; return true; }
    nav_pid_ = startProcess({"roslaunch", "robot_navigation", "nav_core.launch", "map_file:="+path+".yaml"});
    if (nav_pid_ <= 0) { res.message = "failed to execute navigation launch"; return true; }
    current_map_name_ = req.map_name;
    switching(false);
    res.success = true;
    res.message = "navigation launch started, disabled until /navigation/enable; verify nodes ready";
    return true;
}

bool MapManager::deleteMapsCallback(manager_msgs::DeleteMap::Request &req, manager_msgs::DeleteMap::Response &res)
{
    res.success = false;
    if (!validMapName(req.map_name)) { res.message = "invalid map name"; return true; }
    if (req.map_name == current_map_name_) { res.message = "cannot delete the currently loaded map"; return true; }
    const std::string path = map_directory_+"/"+req.map_name;
    if (!regularFile(path+".yaml") || !regularFile(path+".pgm")) {
        res.message = "map yaml/pgm pair not found or not regular files"; return true;
    }
    if (unlink((path+".yaml").c_str()) != 0 || unlink((path+".pgm").c_str()) != 0) {
        res.message = "delete failed; check directory permissions and remaining files"; return true;
    }
    res.success = true; res.message = "map deleted"; return true;
}

bool MapManager::saveMapCallback(manager_msgs::SaveMap::Request &req, manager_msgs::SaveMap::Response &res)
{
    res.success = false;
    if (!validMapName(req.map_name)) { res.message = "invalid map name"; return true; }
    const std::string path = map_directory_+"/"+req.map_name;
    // Never overwrite a loaded/existing file or follow a symlink, even when its target is absent.
    struct stat info;
    if (lstat((path+".yaml").c_str(), &info) == 0 || lstat((path+".pgm").c_str(), &info) == 0) {
        res.message = "map name already exists"; return true;
    }
    const pid_t pid = startProcess({"rosrun", "map_server", "map_saver", "-f", path});
    if (pid <= 0) { res.message = "failed to execute map_saver"; return true; }
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(10.0);
    int status = 0;
    bool exited = false;
    while (ros::WallTime::now() < deadline) {
        const pid_t result = waitpid(pid, &status, WNOHANG);
        if (result == pid) { exited = true; break; }
        if (result < 0 && errno != EINTR) break;
        ros::WallDuration(0.05).sleep();
    }
    if (!exited) {
        killProcessByPid(pid, 1000);
        res.message = "map_saver timeout/error; check for partial files"; return true;
    }
    res.success = WIFEXITED(status) && WEXITSTATUS(status) == 0 &&
        regularFile(path+".yaml") && regularFile(path+".pgm");
    res.message = res.success ? "map saved" : "map_saver failed or missing yaml/pgm pair";
    return true;
}

bool MapManager::startMappingCallback(manager_msgs::StartMapping::Request &, manager_msgs::StartMapping::Response &res)
{
    res.success = false;
    if (!stopCores()) { res.message = "old core not fully stopped; mode remains blocked"; return true; }
    mapping_pid_ = startProcess({"roslaunch", "robot_navigation", "mapping_core.launch"});
    if (mapping_pid_ <= 0) { res.message = "failed to execute mapping launch"; return true; }
    switching(false);
    res.success = true; res.message = "mapping launch started; verify /map is publishing"; return true;
}

bool MapManager::stopMappingCallback(manager_msgs::StopMapping::Request &, manager_msgs::StopMapping::Response &res)
{
    // A StopMapping request must not terminate an active navigation core.
    res.success = false;
    if (nav_pid_ > 0) { res.message = "navigation is active, not mapping"; return true; }
    if (!stopCores()) { res.message = "mapping nodes not fully stopped; mode remains blocked"; return true; }
    switching(false);
    res.success = true; res.message = "mapping stopped"; return true;
}
