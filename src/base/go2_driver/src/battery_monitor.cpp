/**
 * Go2 电池监控节点
 * 订阅 /lf/lowstate → 提取 power_v/power_a → 发布 /battery_status
 * Go2 X 无 BmsState.soc → 从电压估算百分比 (33.6V=100%, 22V=0%)
 */
#include "rclcpp/rclcpp.hpp"
#include "unitree_go/msg/low_state.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/string.hpp"

class BatteryMonitor : public rclcpp::Node
{
public:
    BatteryMonitor() : Node("battery_monitor")
    {
        this->declare_parameter<float>("publish_rate", 1.0);    // Hz
        this->declare_parameter<float>("full_voltage", 33.6);   // 满电电压
        this->declare_parameter<float>("empty_voltage", 22.0);  // 耗尽电压
        this->declare_parameter<float>("low_battery_v", 26.0);  // 低电告警阈值

        float rate = this->get_parameter("publish_rate").as_double();
        full_v_ = this->get_parameter("full_voltage").as_double();
        empty_v_ = this->get_parameter("empty_voltage").as_double();
        low_v_ = this->get_parameter("low_battery_v").as_double();

        sub_ = this->create_subscription<unitree_go::msg::LowState>(
            "/lf/lowstate", rclcpp::SensorDataQoS(),
            std::bind(&BatteryMonitor::cb, this, std::placeholders::_1));

        pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery_status", 10);
        warn_pub_ = this->create_publisher<std_msgs::msg::String>("/battery/warning", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / rate)),
            std::bind(&BatteryMonitor::publish, this));

        RCLCPP_INFO(this->get_logger(),
            "Battery monitor: %.1fHz, full=%.1fV, empty=%.1fV, warn=%.1fV",
            rate, full_v_, empty_v_, low_v_);
    }

private:
    rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr warn_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    float power_v_ = 0.0;
    float power_a_ = 0.0;
    float full_v_, empty_v_, low_v_;
    bool warned_ = false;

    void cb(const unitree_go::msg::LowState::SharedPtr msg)
    {
        power_v_ = msg->power_v;
        power_a_ = msg->power_a;
    }

    void publish()
    {
        auto batt = sensor_msgs::msg::BatteryState();
        batt.header.stamp = this->now();
        batt.voltage = power_v_;
        batt.current = power_a_;
        batt.percentage = voltage_to_pct(power_v_);
        batt.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
        batt.present = (power_v_ > 1.0);

        // 判断充放电
        if (power_a_ < -0.5)
            batt.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
        else if (power_a_ > 0.5)
            batt.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
        else
            batt.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;

        pub_->publish(batt);

        // 低电告警（只发一次）
        if (power_v_ > 1.0 && power_v_ < low_v_ && !warned_) {
            auto warn = std_msgs::msg::String();
            warn.data = "LOW_BATTERY: " + std::to_string(power_v_) + "V (" +
                        std::to_string(static_cast<int>(batt.percentage * 100)) + "%)";
            warn_pub_->publish(warn);
            RCLCPP_WARN(this->get_logger(), "⚠️  %s", warn.data.c_str());
            warned_ = true;
        }
        if (power_v_ > low_v_ + 1.0) {
            warned_ = false;  // 恢复
        }
    }

    float voltage_to_pct(float voltage)
    {
        if (voltage >= full_v_) return 1.0;
        if (voltage <= empty_v_) return 0.0;
        return (voltage - empty_v_) / (full_v_ - empty_v_);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BatteryMonitor>());
    rclcpp::shutdown();
    return 0;
}
