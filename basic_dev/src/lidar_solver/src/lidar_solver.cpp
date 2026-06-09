#ifndef _LIDAR_SOLVER_CPP_
#define _LIDAR_SOLVER_CPP_

#include "lidar_solver.hpp"

int main(int argc, char** argv)
{

    ros::init(argc, argv, "lidar_solver"); // 初始化ros 节点，命名为 lidar_solver
    ros::NodeHandle n; // 创建node控制句柄
    LidarSolver go(&n);
    return 0;
}

LidarSolver::LidarSolver(ros::NodeHandle *nh)
{  
    // 初始化各区间聚类参数
    cluster_params_.push_back({0.1, 5, 250});  // 0-2m // cluster_tolerance为聚类的距离阈值，单位为米， min_cluster_size和max_cluster_size分别为最小和最大簇的点数
    cluster_params_.push_back({0.50, 10, 500});  // 2-8m
    cluster_params_.push_back({1.00, 6, 1000});  // 8-20m
    cluster_params_.push_back({1.50, 3, 2000});  // 20-30m

    //无人机信息通过如下命令订阅，当收到消息时自动回调对应的函数
    lidar_suber = nh->subscribe<sensor_msgs::PointCloud2>("airsim_node/drone_1/lidar", 1, std::bind(&LidarSolver::lidar_cb, this, std::placeholders::_1));//雷达数据
    nh->param<std::string>("target_frame", target_frame_, "map");
    nh->param<std::string>("source_frame_override", source_frame_override_, "lidar_link");
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>();
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    lidar_pub_ = nh->advertise<sensor_msgs::PointCloud2>("visualized_point_cloud", 1);
    bbox_pub_ = nh->advertise<visualization_msgs::MarkerArray>("detected_bounding_boxes", 1);

    ros::spin();
}

LidarSolver::~LidarSolver()
{
}

void LidarSolver::lidar_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    sensor_msgs::PointCloud2 cloud_for_tf = *msg;
    if (!source_frame_override_.empty())
    {
        cloud_for_tf.header.frame_id = source_frame_override_;
    }

    sensor_msgs::PointCloud2 cloud_in_target;
    try
    {
        geometry_msgs::TransformStamped tf_stamped = tf_buffer_->lookupTransform(
            target_frame_, cloud_for_tf.header.frame_id, cloud_for_tf.header.stamp, ros::Duration(0.05));
        tf2::doTransform(cloud_for_tf, cloud_in_target, tf_stamped);
    }
    catch (const tf2::TransformException& ex)
    {
        ROS_WARN_THROTTLE(1.0, "Transform point cloud %s -> %s failed: %s",
                          cloud_for_tf.header.frame_id.c_str(), target_frame_.c_str(), ex.what());
        return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr pts(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(cloud_in_target, *pts);
    ROS_INFO("Get lidar data. time: %f, size: %ld", msg->header.stamp.sec + msg->header.stamp.nsec*1e-9, pts->size());

    // 体素滤波
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_pts(new pcl::PointCloud<pcl::PointXYZ>);
    voxel_grid_filter(pts, filtered_pts, 0.1);  // 体素大小
    ROS_INFO("After voxel grid filter, size: %ld", filtered_pts->size());
    // 点云分割
    point_cloud_segmentation(filtered_pts, segmented_clouds_, seg_distances_);
    for (size_t i = 0; i < segmented_clouds_.size(); i++)
    {
        ROS_INFO("Segmented cloud %ld, size: %ld", i, segmented_clouds_[i]->size());
    }
    // 点云聚类
    for (size_t i = 0; i < segmented_clouds_.size(); i++)
    {
        std::vector<detected_object> detected_objects;
        point_cloud_clustering(cloud_in_target.header, i, segmented_clouds_[i], detected_objects, cluster_params_[i].tolerance, cluster_params_[i].min_cluster_size, cluster_params_[i].max_cluster_size);
        detected_objects_.push_back(detected_objects);
        ROS_INFO("Clustered cloud %ld, detected objects: %ld", i, detected_objects.size());
    }
    
    // 处理聚类结果，例如发布检测到的物体信息，或可视化等
    // 发布降采样后的点云
    sensor_msgs::PointCloud2 output_msg;
    pcl::toROSMsg(*filtered_pts, output_msg);
    output_msg.header = cloud_in_target.header;
    lidar_pub_.publish(output_msg);

    // 汇总并发布聚类得到的边界框
    visualization_msgs::MarkerArray bbox_array;
    // 添加一个删除所有标记的指令，防止残留旧物体
    visualization_msgs::Marker delete_all_marker;
    delete_all_marker.action = 3; // DELETEALL (ROS Kinetic+)
    bbox_array.markers.push_back(delete_all_marker);

    int current_id = 0;
    for (size_t i = 0; i < detected_objects_.size(); i++)
    {
        for (size_t j = 0; j < detected_objects_[i].size(); ++j)
        {
            visualization_msgs::Marker marker = detected_objects_[i][j].bounding_box;
            marker.header = cloud_in_target.header;
            marker.id = current_id++;
            bbox_array.markers.push_back(marker);
        }
    }
    bbox_pub_.publish(bbox_array);

    // 处理完成，清除分割和聚类结果，准备下一帧数据
    segmented_clouds_.clear();
    detected_objects_.clear();
}

// 体素滤波, 将点云根据栅格大小划分在一个体素内， leaf_size为体素的边长，单位为米，需自行调整
void LidarSolver::voxel_grid_filter(const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                      const pcl::PointCloud<pcl::PointXYZ>::Ptr& out,
                                      double leaf_size)
{
    pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
    voxel_grid.setInputCloud(in);
    voxel_grid.setLeafSize(leaf_size, leaf_size, leaf_size);
    voxel_grid.filter(*out);
}

// 点云分割, 将点云根据距离划分成不同的区域， seg_distances为距离阈值，单位为米，需自行调整
void LidarSolver::point_cloud_segmentation(const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                      std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& segmented_clouds,
                                      const std::vector<double>& seg_distances)
{   
    segmented_clouds.clear();
    for (size_t i = 0; i < seg_distances.size() + 1; i++)
    {
        segmented_clouds.push_back(pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>));
    }

    for (const auto& point : in->points)
    {
        // 使用平方阈值来判断，减少开方运算
        double distance_squared = point.x * point.x + point.y * point.y + point.z * point.z;

        if(distance_squared > seg_distances.back() * seg_distances.back())
        {
            continue;  // 超出最大距离阈值，忽略该点
        }
        
        if(distance_squared < seg_distances[0] * seg_distances[0])
        {
            segmented_clouds[0]->points.push_back(point);
        }
        else if (distance_squared < seg_distances[1] * seg_distances[1])
        {
            segmented_clouds[1]->points.push_back(point);
        }
        else if (distance_squared < seg_distances[2] * seg_distances[2])
        {
            segmented_clouds[2]->points.push_back(point);
        }
        else if (distance_squared < seg_distances[3] * seg_distances[3])
        {
            segmented_clouds[3]->points.push_back(point);
        }
        else
        {
            segmented_clouds[4]->points.push_back(point);
        }
    }
}

// 点云聚类, 将点云根据距离划分成不同的簇， cluster_tolerance为聚类的距离阈值，单位为米， min_cluster_size和max_cluster_size分别为最小和最大簇的点数，需自行调整
void LidarSolver::point_cloud_clustering(std_msgs::Header header, int idx,
                                      const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                      std::vector<detected_object>& detected_objects,
                                      double cluster_tolerance, int min_cluster_size, int max_cluster_size)
{
    detected_objects.clear();
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(in);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(cluster_tolerance);
    ec.setMinClusterSize(min_cluster_size);
    ec.setMaxClusterSize(max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(in);
    ec.extract(cluster_indices);

    for (const auto& indices : cluster_indices)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZ>);
        for (const auto& index : indices.indices)
        {
            cluster->points.push_back(in->points[index]);
        }

        // 计算聚类的中心点和尺寸
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cluster, centroid);
        Eigen::Vector4f min_pt, max_pt;
        pcl::getMinMax3D(*cluster, min_pt, max_pt);

        visualization_msgs::Marker bbox;
        bbox.header = header;
        bbox.ns = "cluster_bboxes";
        bbox.type = visualization_msgs::Marker::CUBE;
        bbox.action = visualization_msgs::Marker::ADD;
        bbox.pose.position.x = centroid[0];
        bbox.pose.position.y = centroid[1];
        bbox.pose.position.z = centroid[2];
        bbox.pose.orientation.x = 0.0;
        bbox.pose.orientation.y = 0.0;
        bbox.pose.orientation.z = 0.0;
        bbox.pose.orientation.w = 1.0;
        bbox.scale.x = max_pt[0] - min_pt[0];
        bbox.scale.y = max_pt[1] - min_pt[1];
        bbox.scale.z = max_pt[2] - min_pt[2];

        // 设置颜色，根据不同的距离范围使用不同的颜色，增强可视化效果，0-2m红色，2-8m绿色，8-20m蓝色，20-30m黄色
        if (idx == 0) { // 0-2m
            bbox.color.r = 1.0f;
            bbox.color.g = 0.0f;
            bbox.color.b = 0.0f;
            bbox.color.a = 0.5f;
        }
        else if (idx == 1) { // 2-8m
            bbox.color.r = 0.0f;
            bbox.color.g = 1.0f;
            bbox.color.b = 0.0f;
            bbox.color.a = 0.5f;
        }
        else if (idx == 2) { // 8-20m
            bbox.color.r = 0.0f;
            bbox.color.g = 0.0f;
            bbox.color.b = 1.0f;
            bbox.color.a = 0.5f;
        }
        else if (idx == 3) { // 20-30m
            bbox.color.r = 1.0f;
            bbox.color.g = 1.0f;
            bbox.color.b = 0.0f;
            bbox.color.a = 0.5f;
        }

        detected_object obj;
        obj.bounding_box = bbox;
        obj.center = cv::Point3f(centroid[0], centroid[1], centroid[2]);
        obj.length = max_pt[0] - min_pt[0];
        obj.width = max_pt[1] - min_pt[1];
        obj.height = max_pt[2] - min_pt[2];
        detected_objects.push_back(obj);
    }
}

#endif