#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/segmentation/extract_clusters.h>
#include <cmath>

class GateDetector {
public:
    GateDetector() {
        sub_ = nh_.subscribe("/filtered_cloud", 1, &GateDetector::cloudCallback, this);
        pose_sub_ = nh_.subscribe("/mavros/local_position/pose", 1, &GateDetector::poseCallback, this);
        
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/gate_markers", 1);
        target_pub_ = nh_.advertise<geometry_msgs::Point>("/gate_target", 10);
        ROS_INFO("Gate Detector Started (Edge Pairing Mode).");
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Subscriber pose_sub_;
    ros::Publisher marker_pub_;
    ros::Publisher target_pub_;

    float drone_x = 0.0;
    float drone_y = 0.0;
    bool has_pose = false;

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        drone_x = msg->pose.position.x;
        drone_y = msg->pose.position.y;
        has_pose = true;
    }

    void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
        if (!has_pose) return;

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return;

        // 1. 边界过滤：只看门区 (x=7.5~12.5, y=-3.5~0.5, z=0.5~1.8)
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cropped(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::CropBox<pcl::PointXYZ> crop;
        crop.setInputCloud(cloud);
        crop.setMin(Eigen::Vector4f(7.5, -3.5, 0.5, 1.0));
        crop.setMax(Eigen::Vector4f(12.5, 0.5, 1.8, 1.0));
        crop.filter(*cloud_cropped);
        if (cloud_cropped->empty()) return;

        // 2. 欧式聚类
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud_cropped);
        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(0.3);
        ec.setMinClusterSize(10);
        ec.setMaxClusterSize(2000);
        ec.setSearchMethod(tree);
        ec.setInputCloud(cloud_cropped);
        ec.extract(cluster_indices);
                // 3. 记录聚类信息
        struct ClusterInfo {
            float world_x;
            float world_min_y;
            float world_max_y;
            float rel_x;
        };
        std::vector<ClusterInfo> clusters_info;

        for (const auto& indices : cluster_indices) {
            float sum_x = 0.0;
            float min_y = 999.0, max_y = -999.0;
            
            for (const auto& idx : indices.indices) {
                float px = cloud_cropped->points[idx].x;
                float py = cloud_cropped->points[idx].y;
                sum_x += px;
                if (py < min_y) min_y = py;
                if (py > max_y) max_y = py;
            }
            float world_avg_x = sum_x / indices.indices.size();
            float rel_x = world_avg_x - drone_x;

            if (rel_x > 0.05 && rel_x < 8.0) {
                clusters_info.push_back({world_avg_x, min_y, max_y, rel_x});
            }
        }

        // 4. 两两配对，寻找真门
        bool found_gate = false;
        float gate_world_x = 0, gate_world_y = 0;

        for (size_t i = 0; i < clusters_info.size(); ++i) {
            for (size_t j = i + 1; j < clusters_info.size(); ++j) {
                // 深度必须相近（相差 < 1m）
                if (std::abs(clusters_info[i].world_x - clusters_info[j].world_x) > 1.0) continue;

                // 找全局边缘
                float global_max_y = std::max(clusters_info[i].world_max_y, clusters_info[j].world_max_y);
                float global_min_y = std::min(clusters_info[i].world_min_y, clusters_info[j].world_min_y);
                
                // 找中间的内边缘
                float left_edge = std::max(clusters_info[i].world_min_y, clusters_info[j].world_min_y); 
                float right_edge = std::min(clusters_info[i].world_max_y, clusters_info[j].world_max_y);

                // 通道宽度校验（内边缘之间的空隙）
                float gap_width = right_edge - left_edge;
                if (gap_width > 0.6 && gap_width < 1.5) {
                    // 通过 mid_x 和左右边缘，直接算出门的中心点
                    gate_world_x = (clusters_info[i].world_x + clusters_info[j].world_x) / 2.0;
                    gate_world_y = (left_edge + right_edge) / 2.0; // 内边缘中点是绝对安全的穿越点
                    
                    found_gate = true;
                    break;
                }
            }
            if (found_gate) break;
        }
                // 5. 发布可视化与目标点
        if (found_gate) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = msg->header.frame_id;
            marker.header.stamp = ros::Time::now();
            marker.ns = "gate";
            marker.id = 0;
            marker.type = visualization_msgs::Marker::CUBE;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position.x = gate_world_x;
            marker.pose.position.y = gate_world_y;
            marker.pose.position.z = 1.0;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = 0.1;
            marker.scale.y = 1.0; 
            marker.scale.z = 1.5;
            marker.color.r = 0.0f; 
            marker.color.g = 1.0f; // 绿色
            marker.color.a = 0.5f;
            
            visualization_msgs::MarkerArray ma;
            ma.markers.push_back(marker);
            marker_pub_.publish(ma);

            geometry_msgs::Point pt;
            pt.x = gate_world_x; pt.y = gate_world_y; pt.z = 1.0;
            target_pub_.publish(pt);
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "gate_detector");
    GateDetector detector;
    ros::spin();
    return 0;
}
