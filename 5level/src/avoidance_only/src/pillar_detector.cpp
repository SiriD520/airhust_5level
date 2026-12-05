#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h> // 必须包含这个头文件
#include <geometry_msgs/PoseStamped.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>
#include <cmath>

class PillarDetector {
public:
    PillarDetector() {
        sub_ = nh_.subscribe("/filtered_cloud", 1, &PillarDetector::cloudCallback, this);
        pose_sub_ = nh_.subscribe("/mavros/local_position/pose", 1, &PillarDetector::poseCallback, this);
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/pillars_marker", 1);
        coord_pub_ = nh_.advertise<geometry_msgs::Point>("/nearest_pillar", 10); // 发布最近柱子的坐标
        ROS_INFO("Pillar Detector Started.");
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Subscriber pose_sub_;
    ros::Publisher marker_pub_;
    ros::Publisher coord_pub_;
    float drone_x = 0.0;
    float drone_y = 0.0;
    bool has_pose = false; // 标记是否成功获取了飞机位置
    
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        drone_x = msg->pose.position.x;
        drone_y = msg->pose.position.y;
        has_pose = true;
    }

    void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    	if (!has_pose) {
            ROS_WARN_THROTTLE(1.0, "Waiting for drone pose...");
            return;
        }
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return;

        // 1. 高度过滤 (根据你的雷达实际情况微调 Z 轴范围)
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_z(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PassThrough<pcl::PointXYZ> pass_z;
        pass_z.setInputCloud(cloud);
        pass_z.setFilterFieldName("z");
        pass_z.setFilterLimits(-1.0, 2.0); // 这里放宽一点，防止切掉柱子
        pass_z.filter(*cloud_z);

        if (cloud_z->empty()) return;

        // 2. 欧式聚类
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud_z);
        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(0.3); // 30cm 以内算同一个物体
        ec.setMinClusterSize(6);
        ec.setMaxClusterSize(2500);
        ec.setSearchMethod(tree);
        ec.setInputCloud(cloud_z);
        ec.extract(cluster_indices);
        
        // 3. 记录最近柱子的变量
        float min_dist = 999.0;
        float nearest_x = 0.0;
        float nearest_y = 0.0;
        bool found_pillar = false;

        visualization_msgs::MarkerArray marker_array;
        int id = 0;

        // 4. 遍历所有聚类
        for (const auto& indices : cluster_indices) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZ>);
            for (const auto& idx : indices.indices) {
                cluster->push_back((*cloud_z)[idx]);
            }

            Eigen::Vector4f centroid;
            pcl::compute3DCentroid(*cluster, centroid);
            float world_cx = centroid[0];
            float world_cy = centroid[1];
            float world_cz = centroid[2];
            
            // 【关键修改】计算相对坐标
            // 注意：这里没有做偏航角(Heading)的旋转，假设飞机机头一直朝 +X 方向。
            // 如果飞机在空中转弯了，严格来说需要用 tf2 做坐标旋转。
            float rel_x = world_cx - drone_x; 
            float rel_y = world_cy - drone_y;
            //世界坐标边界过滤
            // 柱子只存在于 x = 1 到 x = 7
            if (world_cx < 1.0 || world_cx > 7.0) {
                continue; 
            }
            // 忽略离飞机太近的点（可能是扫到机臂了）
            if (std::sqrt(rel_x*rel_x + rel_y*rel_y) < 0.2) continue;

            // 画柱子 (给 RViz 看)
            visualization_msgs::Marker marker;
            marker.header.frame_id = msg->header.frame_id;
            marker.header.stamp = ros::Time::now();
            marker.ns = "pillars";
            marker.id = id++;
            marker.type = visualization_msgs::Marker::CYLINDER;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position.x = world_cx;
            marker.pose.position.y = world_cy;
            marker.pose.position.z = world_cz;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = 0.2;
            marker.scale.y = 0.2;
            marker.scale.z = 1.5;
            marker.color.r = 1.0f;
            marker.color.a = 0.7f;
            marker_array.markers.push_back(marker);

            // 【关键修改】用相对坐标来寻找正前方的柱子
            float dist = std::sqrt(rel_x*rel_x + rel_y*rel_y);
            if (rel_x > 0.5 && rel_x < 5.0 && std::abs(rel_y) < 2.0) { 
                if (dist < min_dist) {
                    min_dist = dist;
                    // 这里我们直接把世界坐标发出去，让控制节点直接飞到世界坐标附近
                    nearest_x = world_cx;
                    nearest_y = world_cy;
                    found_pillar = true;
                }
            }
        }

        marker_pub_.publish(marker_array);

        // 5. 发布最近的柱子给飞控
        if (found_pillar) {
            geometry_msgs::Point pt;
            pt.x = nearest_x;
            pt.y = nearest_y;
            pt.z = 0.0;
            coord_pub_.publish(pt);
            ROS_INFO_THROTTLE(1.0, "Nearest Pillar -> X: %.2f, Y: %.2f", pt.x, pt.y);
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pillar_detector");
    PillarDetector detector;
    ros::spin();
    return 0;
}
