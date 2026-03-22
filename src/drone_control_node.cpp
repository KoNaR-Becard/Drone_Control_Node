#include <rclcpp/rclcpp.hpp>                    
#include <geometry_msgs/msg/twist_stamped.hpp>       
#include <px4_msgs/msg/trajectory_setpoint.hpp>     
#include <px4_msgs/msg/offboard_control_mode.hpp>   

#include <chrono>   
#include <cmath>    

using namespace std::chrono_literals;               

class DroneController : public rclcpp::Node
{
public:
    DroneController() : Node("drone_controller"){
        msg_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>("/cmd_vel_stamped", 1, std::bind(&DroneController::cmdCallback, this, std::placeholders::_1));

        trajectory_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 1);

        offboard_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode", 1);

        timer_ = this->create_wall_timer(50ms, std::bind(&DroneController::controlLoop, this));
        
        last_msg_time_ = this->now();

        RCLCPP_INFO(this->get_logger(), "Drone controller started");
    }

private:

    void cmdCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg){
        current_twist_ = msg->twist;      
        last_msg_time_ = this->now();   
    }

    void controlLoop(){
        publishOffboardControlMode();

        double dt = (this->now() - last_msg_time_).seconds();
        if (dt < 0.5) 
        {
            publishVelocitySetpoint(current_twist_);
        }
        else
        {
            publishHover(); 
        }
    }

    void publishOffboardControlMode()
    {
        px4_msgs::msg::OffboardControlMode msg{};       
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        msg.position = false;
        msg.velocity = true;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;

        offboard_pub_->publish(msg);
    }

    void publishVelocitySetpoint(const geometry_msgs::msg::Twist & twist)
    {
        px4_msgs::msg::TrajectorySetpoint msg{};

        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        msg.position = {NAN, NAN, NAN};

        msg.velocity[0] = twist.linear.x;
        msg.velocity[1] = twist.linear.y;
        msg.velocity[2] = twist.linear.z;

        msg.acceleration = {0.0f, 0.0f, 0.0f};
        msg.yaw = NAN;
        msg.yawspeed = twist.angular.z;

        trajectory_pub_->publish(msg);
    }

    void publishHover()
    {
        px4_msgs::msg::TrajectorySetpoint msg{};

        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        
        msg.position = {NAN, NAN, NAN};
        msg.velocity = {0.0f, 0.0f, 0.0f};
        msg.acceleration = {0.0f, 0.0f, 0.0f};
        msg.yaw = NAN;
        msg.yawspeed = 0.0f;

        trajectory_pub_->publish(msg);
    }

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr msg_sub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    geometry_msgs::msg::Twist current_twist_;   
    rclcpp::Time last_msg_time_;                
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);                          
    rclcpp::spin(std::make_shared<DroneController>()); 
    rclcpp::shutdown();                                
    return 0;
}
