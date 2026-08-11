/**
 * cloud_map_to_2d — Point-LIO 3D 地图 → Nav2 2D 栅格地图桥接
 *
 * 输入:
 *   /cloud_registered  (sensor_msgs/PointCloud2, frame=map)  Point-LIO 实时3D地图
 *   /aft_mapped_to_init (nav_msgs/Odometry, frame=map)       Point-LIO 全局定位 (world→base_footprint)
 *   /odometry/filtered  (nav_msgs/Odometry, frame=odom)      EKF 里程计 (odom→base_footprint)
 *
 * 输出:
 *   /map               (nav_msgs/OccupancyGrid, frame=map)   z 切片投影的2D栅格地图
 *   map → odom TF                                            (Point-LIO 全局位姿 ∘ EKF 局部位姿 的差值)
 *
 * 这样 Nav2 的 TF 树完整: map → odom → base_footprint → base_link
 * Point-LIO 承担全局定位 (替代 AMCL), EKF 承担高频里程计 (供 DWB 局部规划)。
 */
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <math.h>

class CloudMapTo2D : public rclcpp::Node {
public:
    CloudMapTo2D() : Node("cloud_map_to_2d") {
        // ── 参数 ──
        resolution_ = this->declare_parameter("resolution", 0.05);       // 栅格分辨率 (m)
        map_width_  = this->declare_parameter("map_width", 2000);        // 栅格数
        map_height_ = this->declare_parameter("map_height", 2000);
        min_z_ = this->declare_parameter("min_z", 0.0);                  // z 切片范围
        max_z_ = this->declare_parameter("max_z", 0.4);
        occupy_threshold_ = this->declare_parameter("occupy_threshold", 2);  // 该格内点数≥N 视为占用
        free_threshold_   = this->declare_parameter("free_threshold", 1);    // 点数为0 → 未知; 少点 → 空闲
        world_frame_ = this->declare_parameter("world_frame", "map");
        base_frame_  = this->declare_parameter("base_frame", "base_footprint");
        cloud_topic_ = this->declare_parameter("cloud_topic", "/cloud_registered");
        odom_plio_   = this->declare_parameter("odom_plio", "/aft_mapped_to_init");
        odom_ekf_    = this->declare_parameter("odom_ekf", "/odometry/filtered");

        // ── 订阅 ──
        cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            cloud_topic_, rclcpp::SensorDataQoS(),
            std::bind(&CloudMapTo2D::cloud_cb, this, std::placeholders::_1));
        plio_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_plio_, 10,
            std::bind(&CloudMapTo2D::plio_cb, this, std::placeholders::_1));
        ekf_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_ekf_, 10,
            std::bind(&CloudMapTo2D::ekf_cb, this, std::placeholders::_1));

        // ── 发布 ──
        map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/map", rclcpp::QoS(1).transient_local());
        tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        RCLCPP_INFO_STREAM(this->get_logger(),
            "cloud_map_to_2d: " << cloud_topic_ << " → /map ("
            << resolution_ << "m res, slice [" << min_z_ << "," << max_z_ << "]m)");
    }

private:
    void cloud_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return;

        // 栅格计数
        const int W = map_width_, H = map_height_;
        std::vector<int> counts(W * H, 0);
        double min_x = -W / 2.0 * resolution_;
        double min_y = -H / 2.0 * resolution_;

        for (const auto &p : cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (p.z < min_z_ || p.z > max_z_) continue;
            int ix = static_cast<int>((p.x - min_x) / resolution_);
            int iy = static_cast<int>((p.y - min_y) / resolution_);
            if (ix >= 0 && ix < W && iy >= 0 && iy < H) {
                counts[iy * W + ix]++;
            }
        }

        // 生成地图
        auto map_msg = std::make_shared<nav_msgs::msg::OccupancyGrid>();
        map_msg->header.stamp = msg->header.stamp;
        map_msg->header.frame_id = world_frame_;
        map_msg->info.resolution = resolution_;
        map_msg->info.width = W;
        map_msg->info.height = H;
        map_msg->info.origin.position.x = min_x;
        map_msg->info.origin.position.y = min_y;
        map_msg->info.origin.position.z = 0.0;
        map_msg->info.origin.orientation.w = 1.0;
        map_msg->data.resize(W * H);

        for (int i = 0; i < W * H; i++) {
            int c = counts[i];
            if (c >= occupy_threshold_) {
                map_msg->data[i] = 100;                 // 占用
            } else if (c >= free_threshold_) {
                map_msg->data[i] = 0;                   // 空闲 (曾有射线经过)
            } else {
                map_msg->data[i] = -1;                  // 未知
            }
        }
        map_pub_->publish(*map_msg);
    }

    // Point-LIO 全局位姿 (world_frame → base_frame)
    void plio_cb(const nav_msgs::msg::Odometry::SharedPtr msg) {
        plio_pose_ = msg->pose.pose;
        has_plio_ = true;
        publish_map_to_odom(msg->header.stamp);
    }

    // EKF 里程计 (odom → base_frame)
    void ekf_cb(const nav_msgs::msg::Odometry::SharedPtr msg) {
        ekf_pose_ = msg->pose.pose;
        has_ekf_ = true;
        publish_map_to_odom(msg->header.stamp);
    }

    // map→odom = (map→base) ∘ (odom→base)⁻¹
    // 即 T_map_odom = T_map_base * T_odom_base⁻¹ = T_map_base * T_base_odom
    void publish_map_to_odom(const rclcpp::Time &stamp) {
        if (!has_plio_ || !has_ekf_) return;
        // 取最近一次有效的时间戳
        rclcpp::Time t = stamp;

        tf2::Transform T_map_base, T_odom_base;
        tf2::fromMsg(plio_pose_, T_map_base);
        tf2::fromMsg(ekf_pose_, T_odom_base);

        tf2::Transform T_base_odom = T_odom_base.inverse();
        tf2::Transform T_map_odom = T_map_base * T_base_odom;

        geometry_msgs::msg::TransformStamped ts;
        ts.header.stamp = t;
        ts.header.frame_id = world_frame_;
        ts.child_frame_id = "odom";
        ts.transform.translation.x = T_map_odom.getOrigin().x();
        ts.transform.translation.y = T_map_odom.getOrigin().y();
        ts.transform.translation.z = T_map_odom.getOrigin().z();
        ts.transform.rotation = tf2::toMsg(T_map_odom.getRotation());
        tf_br_->sendTransform(ts);
    }

    double resolution_;
    int map_width_, map_height_;
    double min_z_, max_z_;
    int occupy_threshold_, free_threshold_;
    std::string world_frame_, base_frame_;
    std::string cloud_topic_, odom_plio_, odom_ekf_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr plio_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_br_;

    geometry_msgs::msg::Pose plio_pose_, ekf_pose_;
    bool has_plio_ = false, has_ekf_ = false;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CloudMapTo2D>());
    rclcpp::shutdown();
    return 0;
}
