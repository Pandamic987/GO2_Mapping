/**
 * Go2 Obstacle Range Monitor
 *
 * 从 /lf/sportmodestate 提取 range_obstacle[4]（前/左/右/后 距离）
 * 发布为 sensor_msgs/Range，用于监控 Go2 内置避障算法的输出。
 *
 * 注意: range_obstacle 数据来源于 L1 激光雷达的 Go2 内部处理，
 * 与 /scan (pointcloud_to_laserscan) 同源，不可作为独立传感器使用。
 * Nav2 代价地图应直接使用 /scan，本节点仅用于调试/监控。
 */

#include "rclcpp/rclcpp.hpp"
#include "unitree_go/msg/sport_mode_state.hpp"
#include "sensor_msgs/msg/range.hpp"

using namespace std::placeholders;

class ObstacleRangeMonitor : public rclcpp::Node
{
public:
    ObstacleRangeMonitor() : Node("obstacle_range_monitor")
    {
        RCLCPP_INFO(this->get_logger(),
            "ObstacleRangeMonitor: range_obstacle[4] (Go2内置避障输出) → /range/{front,left,right,back}");

        state_sub_ = this->create_subscription<unitree_go::msg::SportModeState>(
            "/lf/sportmodestate", 10,
            std::bind(&ObstacleRangeMonitor::state_cb, this, _1));

        range_pub_front_ = this->create_publisher<sensor_msgs::msg::Range>("/range/front", 10);
        range_pub_left_  = this->create_publisher<sensor_msgs::msg::Range>("/range/left", 10);
        range_pub_right_ = this->create_publisher<sensor_msgs::msg::Range>("/range/right", 10);
        range_pub_back_  = this->create_publisher<sensor_msgs::msg::Range>("/range/back", 10);
    }

private:
    rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr state_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_front_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_left_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_right_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_back_;

    void publish_range(
        rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr &pub,
        const rclcpp::Time &now,
        const std::string &frame_id,
        float distance)
    {
        auto msg = sensor_msgs::msg::Range();
        msg.header.stamp = now;
        msg.header.frame_id = frame_id;
        msg.radiation_type = sensor_msgs::msg::Range::INFRARED; // 来自 LiDAR 内部处理，非超声
        msg.field_of_view = 0.03;    // LiDAR 角分辨率量级
        msg.min_range = 0.1;
        msg.max_range = 10.0;        // L1 最大量程
        msg.range = (distance > 0.0 && distance < msg.max_range)
                    ? distance
                    : std::numeric_limits<float>::infinity();

        pub->publish(msg);
    }

    void state_cb(const unitree_go::msg::SportModeState::SharedPtr state)
    {
        auto now = this->now();
        // range_obstacle[4] = [front, left, right, back], 单位米
        publish_range(range_pub_front_, now, "base_link", state->range_obstacle[0]);
        publish_range(range_pub_left_,  now, "base_link", state->range_obstacle[1]);
        publish_range(range_pub_right_, now, "base_link", state->range_obstacle[2]);
        publish_range(range_pub_back_,  now, "base_link", state->range_obstacle[3]);
    }
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleRangeMonitor>());
    rclcpp::shutdown();
    return 0;
}
