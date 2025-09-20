// multi_map_navigator.cpp
#include <ros/ros.h>
#include <string>
#include <cstdlib>
#include <ros/package.h>

#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <anscer_navigator/NavigateToMapAction.h>
#include <move_base_msgs/MoveBaseAction.h>

#include <sqlite3.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovariance.h>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

struct Wormhole {
    double from_x, from_y, from_w;
    double to_x, to_y, to_w;
};

// Navigate to (x, y, yaw as quaternion.w)
bool navigateTo(double x, double y, double w) {
    MoveBaseClient ac("move_base", true);

    while (!ac.waitForServer(ros::Duration(5.0))) {
        ROS_INFO("Waiting for the move_base action server...");
        // If node handle is shutting down, abort
        if (!ros::ok()) return false;
    }

    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = 0.0;
    goal.target_pose.pose.orientation.w = w;

    ROS_INFO("Sending goal to move_base: (%.2f, %.2f)", x, y);
    ac.sendGoal(goal);
    ac.waitForResult();

    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO("Reached target successfully!");
        return true;
    } else {
        ROS_ERROR("Failed to reach target.");
        return false;
    }
}

// Fetch wormhole data from SQLite
bool getWormhole(const std::string& db_path, const std::string& from_map, const std::string& to_map, Wormhole& result) {
    sqlite3* db;
    sqlite3_stmt* stmt;

    if (sqlite3_open(db_path.c_str(), &db)) {
        ROS_ERROR("Can't open database: %s", sqlite3_errmsg(db));
        return false;
    }

    std::string sql =
        "SELECT from_x, from_y, from_w, to_x, to_y, to_w "
        "FROM wormholes WHERE from_map = ? AND to_map = ? LIMIT 1;";

    if (sqlite3_prepare_v2(db, sql.c_str(), -1, &stmt, NULL) != SQLITE_OK) {
        ROS_ERROR("Failed to prepare SQL statement: %s", sqlite3_errmsg(db));
        sqlite3_close(db);
        return false;
    }

    sqlite3_bind_text(stmt, 1, from_map.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 2, to_map.c_str(), -1, SQLITE_TRANSIENT);

    bool ok = false;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        result.from_x = sqlite3_column_double(stmt, 0);
        result.from_y = sqlite3_column_double(stmt, 1);
        result.from_w = sqlite3_column_double(stmt, 2);
        result.to_x = sqlite3_column_double(stmt, 3);
        result.to_y = sqlite3_column_double(stmt, 4);
        result.to_w = sqlite3_column_double(stmt, 5);
        ok = true;
    } else {
        ROS_WARN("No wormhole row found for %s -> %s", from_map.c_str(), to_map.c_str());
    }

    sqlite3_finalize(stmt);
    sqlite3_close(db);
    return ok;
}


class MultiMapNavigator {
public:
    MultiMapNavigator(std::string name) :
        as_(nh_, name, boost::bind(&MultiMapNavigator::executeCB, this, _1), false),
        action_name_(name)
    {
        // advertise initialpose publisher
        initial_pose_pub_ = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose", 1, true);

        // DB path; keep same relative logic but use package path
        db_path_ = ros::package::getPath("anscer_navigator") + "/wormholes.db";

        // Read current map from param if set, otherwise default to "room1"
        if (!ros::param::get("/current_map", current_map_)) {
            current_map_ = "room1";
            ros::param::set("/current_map", current_map_);
        }

        as_.start();
        ROS_INFO("Multi-map navigation server started. Current map = %s", current_map_.c_str());
    }

    void executeCB(const anscer_navigator::NavigateToMapGoalConstPtr &goal) {
        bool success = false;

        ROS_INFO("Received navigation request to map: %s", goal->target_map.c_str());

        // Normalize: trim or use exact strings as you stored in DB
        std::string target_map = goal->target_map;

        if (target_map == current_map_) {
            ROS_INFO("Already in %s, navigating locally...", current_map_.c_str());
            success = navigateTo(
                goal->target_pose.pose.position.x,
                goal->target_pose.pose.position.y,
                goal->target_pose.pose.orientation.w
            );
        } else {
            Wormhole wormhole_data;
            if (getWormhole(db_path_, current_map_, target_map, wormhole_data)) {
                ROS_INFO("Navigating to wormhole on %s: (%.2f, %.2f)", current_map_.c_str(), wormhole_data.from_x, wormhole_data.from_y);

                if (navigateTo(wormhole_data.from_x, wormhole_data.from_y, wormhole_data.from_w)) {
                    ROS_INFO("Reached wormhole. Switching maps...");

                    // Kill map-related nodes gracefully (if needed)
                    std::system("rosnode kill /map_server /amcl /move_base 2>/dev/null || true");
                    ros::Duration(1.0).sleep();

                    // Launch the map for target_map; use full path from package or param
                    std::string map_launch_param = "/maps/" + target_map + "/yaml";
                    std::string map_yaml;
                    if (!nh_.getParam(map_launch_param, map_yaml)) {
                        // If param not set, try conventional path
                        map_yaml = ros::package::getPath("anscer_navigator") + "/maps/" + target_map + ".yaml";
                        ROS_WARN("Map YAML param %s not found; using %s", map_launch_param.c_str(), map_yaml.c_str());
                    }

                    // Launch new map launch file which should start map_server, amcl, move_base for target_map
                    char command[512];
                    snprintf(command, sizeof(command),
                        "roslaunch anscer_navigator switch_to_%s_no_rviz.launch "
                        "initial_pose_x:=%f initial_pose_y:=%f initial_pose_a:=%f &",
                        target_map.c_str(),
                        wormhole_data.to_x, wormhole_data.to_y, wormhole_data.to_w
                    );

                    ROS_INFO("Launching new map with command: %s", command);
                    std::system(command);

                    // Wait a bit for nodes to come up
                    ros::Duration(8.0).sleep();

                    // Publish initial pose (in "map" frame) to initialize AMCL
                    publishInitialPose(wormhole_data.to_x, wormhole_data.to_y, wormhole_data.to_w);

                    // Wait for AMCL to stabilize a bit
                    bool stable = waitForAMCLStable(6.0);
                    if (!stable) {
                        ROS_WARN("AMCL not stable within timeout; continuing anyway.");
                    }

                    // Update current_map_ and the ROS parameter so other nodes can read it
                    current_map_ = target_map;
                    ros::param::set("/current_map", current_map_);
                    ROS_INFO("Now in %s, navigating to final destination...", current_map_.c_str());

                    // Finally send the target goal (in map frame)
                    success = navigateTo(
                        goal->target_pose.pose.position.x,
                        goal->target_pose.pose.position.y,
                        goal->target_pose.pose.orientation.w
                    );
                } else {
                    ROS_ERROR("Failed to reach wormhole.");
                }
            } else {
                ROS_ERROR("No wormhole data found for %s -> %s.", current_map_.c_str(), target_map.c_str());
            }
        }

        anscer_navigator::NavigateToMapResult result;
        result.success = success;
        if (success) {
            as_.setSucceeded(result);
        } else {
            as_.setAborted(result);
        }
    }

protected:
    ros::NodeHandle nh_;
    actionlib::SimpleActionServer<anscer_navigator::NavigateToMapAction> as_;
    std::string action_name_;
    std::string current_map_;   // Tracks current map
    std::string db_path_;
    ros::Publisher initial_pose_pub_;

    void publishInitialPose(double x, double y, double w) {
        geometry_msgs::PoseWithCovarianceStamped p;
        p.header.stamp = ros::Time::now();
        p.header.frame_id = "map";
        p.pose.pose.position.x = x;
        p.pose.pose.position.y = y;
        p.pose.pose.orientation.z = 0.0;
        p.pose.pose.orientation.w = w;

        // Reasonable covariance values (small)
        for (int i = 0; i < 36; ++i) p.pose.covariance[i] = 0.0;
        p.pose.covariance[0] = 0.25;
        p.pose.covariance[7] = 0.25;
        p.pose.covariance[35] = 0.0685;

        // Publish a few times so AMCL gets it
        for (int i = 0; i < 6; ++i) {
            initial_pose_pub_.publish(p);
            ros::Duration(0.2).sleep();
        }
        ROS_INFO("Published /initialpose at (%.2f, %.2f)", x, y);
    }

    bool waitForAMCLStable(double timeout_sec) {
        ros::Time start = ros::Time::now();
        ros::Duration sleep_d(0.5);

        while (ros::ok() && (ros::Time::now() - start).toSec() < timeout_sec) {
            // use waitForMessage with short timeout
            boost::shared_ptr<geometry_msgs::PoseWithCovarianceStamped const> msg =
                ros::topic::waitForMessage<geometry_msgs::PoseWithCovarianceStamped>("/amcl_pose", nh_, ros::Duration(0.5));
            if (msg) {
                double cov_x = msg->pose.covariance[0];
                double cov_yaw = msg->pose.covariance[35];
                ROS_DEBUG("AMCL cov: x=%.4f yaw=%.4f", cov_x, cov_yaw);
                // threshold values; tune if necessary
                if (cov_x < 0.6 && cov_yaw < 0.8) return true;
            }
            sleep_d.sleep();
        }
        return false;
    }
};


int main(int argc, char** argv) {
    ros::init(argc, argv, "multi_map_navigator");
    MultiMapNavigator navigator("multi_map_navigator");
    ros::spin();
    return 0;
}

