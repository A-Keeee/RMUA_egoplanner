#ifndef _LIDAR_SOLVER_HPP_
#define _LIDAR_SOLVER_HPP_

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include "airsim_ros/VelCmd.h"
#include "airsim_ros/PoseCmd.h"
#include "airsim_ros/Takeoff.h"
#include "airsim_ros/Reset.h"
#include "airsim_ros/Land.h"
#include "airsim_ros/GPSYaw.h"
#include "nav_msgs/Odometry.h"
#include "geometry_msgs/PoseStamped.h"
#include "sensor_msgs/PointCloud2.h"
#include  "sensor_msgs/Imu.h"
#include "visualization_msgs/Marker.h"
#include "visualization_msgs/MarkerArray.h"
#include <time.h>
#include <stdlib.h>
#include "Eigen/Dense"
#include "cv_bridge/cv_bridge.h"
#include "opencv2/opencv.hpp"
#include <ros/callback_queue.h>
#include <boost/thread/thread.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <geometry_msgs/TransformStamped.h>
#endif

// 点云聚类后的物体结构体
struct detected_object
{
    visualization_msgs::Marker bounding_box; // 物体的边界框信息

    cv::Point3f center; // 物体在三维空间中的中心点坐标
    double length; // 物体的长度
    double width; // 物体的宽度
    double height; // 物体的高度
};

// 各区间聚类参数
struct ClusterParams {
    double tolerance;      // 聚类半径
    int min_cluster_size;  // 最小点数
    int max_cluster_size;  // 最大点数（可选，过滤过大的地面/墙面）
};

class LidarSolver
{
private:
    //无人机信息通过如下命令订阅，当收到消息时自动回调对应的函数
    ros::Subscriber lidar_suber;//lidar数据
    ros::Publisher lidar_pub_;//雷达数据
    ros::Publisher bbox_pub_;// bounding box

    void lidar_cb(const sensor_msgs::PointCloud2::ConstPtr& msg);
    void voxel_grid_filter(const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                      const pcl::PointCloud<pcl::PointXYZ>::Ptr& out,
                                      double leaf_size);
    void point_cloud_segmentation(const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                      std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& segmented_clouds,
                                      const std::vector<double>& seg_distances);
    void point_cloud_clustering(std_msgs::Header header, int idx,
                                    const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                      std::vector<detected_object>& detected_objects,
                                      double cluster_tolerance, int min_cluster_size, int max_cluster_size);

    // 距离阈值（米）
    std::vector<double> seg_distances_ = {2.0, 8.0, 20.0, 30.0};  // 4个阈值 → 5个区间
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> segmented_clouds_;  // 存储分割后的点云
    std::vector<std::vector<detected_object>> detected_objects_; // 存储各区间聚类后的物体信息
    std::vector<ClusterParams> cluster_params_; // 存储各区间聚类参数

    std::string target_frame_ = "map";
    std::string source_frame_override_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

public:
    LidarSolver(ros::NodeHandle *nh);
    ~LidarSolver();

};





