#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gazebo_msgs/ModelStates.h>
#include <geometry_msgs/Pose.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros/ros.h>
#include <ros/master.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <livox_ros_driver2/CustomMsg.h>

class CloudRegisterMapper {
 public:
  CloudRegisterMapper() : nh_(), pnh_("~"), has_pose_(false) {
    pnh_.param<std::string>("lidar_topic", lidar_topic_, "/livox/lidar");
    pnh_.param<std::string>("model_states_topic", model_states_topic_, "/gazebo/model_states");
    pnh_.param<std::string>("model_name", model_name_, "");
    pnh_.param<std::string>("map_frame", map_frame_, "world");
    pnh_.param<std::string>("tf_parent_frame", tf_parent_frame_, "map");
    pnh_.param<std::string>("lidar_msg_type", lidar_msg_type_, "auto");
    pnh_.param<bool>("publish_map_to_world_tf", publish_map_to_world_tf_, true);
    pnh_.param<double>("voxel_leaf_size", voxel_leaf_size_, 0.2);
    pnh_.param<double>("min_range", min_range_, 0.8);

    pub_map_ = nh_.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 1, false);
    sub_model_states_ = nh_.subscribe(model_states_topic_, 50,
                                      &CloudRegisterMapper::modelStatesCallback, this);

    if (!setupLidarSubscriber()) {
      retry_timer_ = nh_.createTimer(ros::Duration(1.0), &CloudRegisterMapper::retrySetupCallback, this);
      if (lidar_msg_type_ == "auto" || lidar_msg_type_ == "livox_custom" ||
          lidar_msg_type_ == "livox_ros_driver2/CustomMsg") {
        ROS_WARN("cloud_register_mapper: lidar subscriber not ready, will retry every 1s");
      } else {
        retry_timer_.stop();
        ROS_ERROR("cloud_register_mapper: lidar subscriber init failed and retry is disabled for lidar_msg_type=%s",
                  lidar_msg_type_.c_str());
      }
    }

    if (publish_map_to_world_tf_) {
      ROS_INFO("cloud_register_mapper: publishing TF %s -> %s", tf_parent_frame_.c_str(), map_frame_.c_str());
    }
  }

 private:
  void retrySetupCallback(const ros::TimerEvent&) {
    if (setupLidarSubscriber()) {
      retry_timer_.stop();
    }
  }

  std::string detectLidarTypeFromMaster() const {
    ros::master::V_TopicInfo topics;
    if (!ros::master::getTopics(topics)) {
      return "";
    }

    for (const auto& info : topics) {
      if (info.name == lidar_topic_) {
        return info.datatype;
      }
    }
    return "";
  }

  bool setupLidarSubscriber() {
    std::string selected = lidar_msg_type_;
    if (selected == "auto") {
      selected = detectLidarTypeFromMaster();
      if (selected.empty()) {
        ROS_WARN_THROTTLE(2.0,
                          "cloud_register_mapper: cannot detect topic type for %s yet, waiting publisher",
                          lidar_topic_.c_str());
        return false;
      }
    }

    if (selected == "sensor_msgs/PointCloud" || selected == "pointcloud") {
      sub_pointcloud_ = nh_.subscribe(lidar_topic_, 100,
                                      &CloudRegisterMapper::pointCloudCallback, this);
      ROS_INFO("cloud_register_mapper: subscribed %s as sensor_msgs/PointCloud", lidar_topic_.c_str());
      return true;
    }

    if (selected == "sensor_msgs/PointCloud2" || selected == "pointcloud2") {
      sub_pointcloud2_ = nh_.subscribe(lidar_topic_, 100,
                                       &CloudRegisterMapper::pointCloud2Callback, this);
      ROS_INFO("cloud_register_mapper: subscribed %s as sensor_msgs/PointCloud2", lidar_topic_.c_str());
      return true;
    }

    if (selected == "livox_ros_driver2/CustomMsg" || selected == "livox_custom") {
      sub_livox_ = nh_.subscribe(lidar_topic_, 100,
                                 &CloudRegisterMapper::livoxCallback, this);
      ROS_INFO("cloud_register_mapper: subscribed %s as livox_ros_driver2/CustomMsg", lidar_topic_.c_str());
      return true;
    }

    ROS_ERROR("cloud_register_mapper: unsupported lidar_msg_type '%s'", selected.c_str());
    return false;
  }

  void modelStatesCallback(const gazebo_msgs::ModelStates::ConstPtr& msg) {
    if (msg->name.empty() || msg->pose.empty()) {
      return;
    }

    int idx = -1;
    if (!model_name_.empty()) {
      auto it = std::find(msg->name.begin(), msg->name.end(), model_name_);
      if (it != msg->name.end()) {
        idx = static_cast<int>(std::distance(msg->name.begin(), it));
      }
    }

    if (idx < 0) {
      idx = msg->name.size() > 1 ? 1 : 0;
      if (!model_name_.empty()) {
        ROS_WARN_THROTTLE(2.0,
                          "cloud_register_mapper: model_name '%s' not found in /gazebo/model_states, fallback to index %d (%s)",
                          model_name_.c_str(), idx, msg->name[idx].c_str());
      }
    }

    current_pose_ = msg->pose[idx];
    has_pose_ = true;

    // 👇 新增：在这里一次性算好矩阵和向量，存起来
    Eigen::Quaternionf q(
        current_pose_.orientation.w,
        current_pose_.orientation.x,
        current_pose_.orientation.y,
        current_pose_.orientation.z
    );
    rot_matrix_ = q.toRotationMatrix();
    trans_vec_ = Eigen::Vector3f(
        current_pose_.position.x,
        current_pose_.position.y,
        current_pose_.position.z
    );
  }

  bool isFinitePoint(float x, float y, float z) const {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
  }

  bool passRangeFilter(float x, float y, float z) const {
    if (min_range_ <= 0.0) {
      return true;
    }

    const double dist2 = static_cast<double>(x) * static_cast<double>(x) +
                         static_cast<double>(y) * static_cast<double>(y) +
                         static_cast<double>(z) * static_cast<double>(z);
    return dist2 >= min_range_ * min_range_;
  }

  bool transformPoint(float x, float y, float z, pcl::PointXYZ& out) const {
    if (!isFinitePoint(x, y, z)) {
      return false;
    }

    // 直接使用预先算好的矩阵和向量进行运算
    Eigen::Vector3f p_raw(x, y, z);
    Eigen::Vector3f p_transformed = rot_matrix_ * p_raw + trans_vec_;

    out.x = p_transformed.x();
    out.y = p_transformed.y();
    out.z = p_transformed.z();

    return isFinitePoint(out.x, out.y, out.z);
  }

  void publishMap(const pcl::PointCloud<pcl::PointXYZ>::Ptr& frame_cloud,
                  const ros::Time& stamp) {
    if (!frame_cloud || frame_cloud->points.empty()) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr out_cloud = frame_cloud;

    if (voxel_leaf_size_ > 0.0) {
      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setLeafSize(static_cast<float>(voxel_leaf_size_),
                        static_cast<float>(voxel_leaf_size_),
                        static_cast<float>(voxel_leaf_size_));
      voxel.setInputCloud(frame_cloud);
      voxel.filter(*filtered);
      out_cloud = filtered;
    }

    sensor_msgs::PointCloud2 out;
    pcl::toROSMsg(*out_cloud, out);
    out.header.stamp = stamp;
    out.header.frame_id = map_frame_;
    pub_map_.publish(out);

    publishMapToWorldTf(stamp);
  }

  void publishMapToWorldTf(const ros::Time& stamp) {
    if (!publish_map_to_world_tf_) {
      return;
    }
    if (tf_parent_frame_ == map_frame_) {
      return;
    }

    geometry_msgs::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp.isZero() ? ros::Time::now() : stamp;
    tf_msg.header.frame_id = tf_parent_frame_;
    tf_msg.child_frame_id = map_frame_;
    tf_msg.transform.translation.x = 0.0;
    tf_msg.transform.translation.y = 0.0;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation.x = 0.0;
    tf_msg.transform.rotation.y = 0.0;
    tf_msg.transform.rotation.z = 0.0;
    tf_msg.transform.rotation.w = 1.0;

    tf_broadcaster_.sendTransform(tf_msg);
  }

  void pointCloudCallback(const sensor_msgs::PointCloud::ConstPtr& msg) {
    if (!has_pose_) {
      ROS_WARN_THROTTLE(2.0, "cloud_register_mapper: waiting for /gazebo/model_states pose");
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr frame_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    frame_cloud->points.reserve(msg->points.size());

    for (const auto& pt : msg->points) {
      if (!passRangeFilter(pt.x, pt.y, pt.z)) {
        continue;
      }
      pcl::PointXYZ p;
      if (transformPoint(pt.x, pt.y, pt.z, p)) {
        frame_cloud->points.push_back(p);
      }
    }

    publishMap(frame_cloud, msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp);
  }

  void pointCloud2Callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (!has_pose_) {
      ROS_WARN_THROTTLE(2.0, "cloud_register_mapper: waiting for /gazebo/model_states pose");
      return;
    }

    pcl::PointCloud<pcl::PointXYZ> raw_cloud;
    pcl::fromROSMsg(*msg, raw_cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr frame_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    frame_cloud->points.reserve(raw_cloud.points.size());

    for (const auto& pt : raw_cloud.points) {
      if (!passRangeFilter(pt.x, pt.y, pt.z)) {
        continue;
      }
      pcl::PointXYZ p;
      if (transformPoint(pt.x, pt.y, pt.z, p)) {
        frame_cloud->points.push_back(p);
      }
    }

    publishMap(frame_cloud, msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp);
  }

  void livoxCallback(const livox_ros_driver2::CustomMsg::ConstPtr& msg) {
    if (!has_pose_) {
      ROS_WARN_THROTTLE(2.0, "cloud_register_mapper: waiting for /gazebo/model_states pose");
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr frame_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    frame_cloud->points.reserve(msg->points.size());

    for (const auto& pt : msg->points) {
      if (!passRangeFilter(pt.x, pt.y, pt.z)) {
        continue;
      }
      pcl::PointXYZ p;
      if (transformPoint(pt.x, pt.y, pt.z, p)) {
        frame_cloud->points.push_back(p);
      }
    }

    publishMap(frame_cloud, msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber sub_model_states_;
  ros::Subscriber sub_pointcloud_;
  ros::Subscriber sub_pointcloud2_;
  ros::Subscriber sub_livox_;

  ros::Publisher pub_map_;
  ros::Timer retry_timer_;

  std::string lidar_topic_;
  std::string model_states_topic_;
  std::string model_name_;
  std::string lidar_msg_type_;
  std::string map_frame_;
  std::string tf_parent_frame_;
  double voxel_leaf_size_;
  double min_range_;
  bool publish_map_to_world_tf_;

  bool has_pose_;
  geometry_msgs::Pose current_pose_;
  // 新增：用来保存预先算好的旋转矩阵和平移向量
  Eigen::Matrix3f rot_matrix_;
  Eigen::Vector3f trans_vec_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cloud_register_mapper");
  CloudRegisterMapper node;
  ros::spin();
  return 0;
}
