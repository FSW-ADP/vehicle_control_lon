#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "car_msgs/msg/brake_cmd_stamped.hpp"
#include "car_msgs/msg/enable_disable_cmd_stamped.hpp"
#include "car_msgs/msg/throttle_cmd_stamped.hpp"
#include "car_msgs/msg/vehicle_state_stamped.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "speed_controller.hpp"
#include "std_msgs/msg/float64.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#define ubyte unsigned char
#define uword unsigned short int
#define PI 3.14159265358979323846

// Higher Value means de/acceleration on/off CIPV recommended [0.1 to 0.5] must be < 0.9
#define DefVelocityFactor 0.4

// Higher Value means bigger Distance for a cipv velocity of 120 km/h would be 60m (min distance) + 120 * DistanceFactor
#define DefDistanceFactor 0.2

// The minimal velocity where minDistance and desiredDistance getting const values
#define DefLowSpeedVelocityCap 30.0

// A desired distance for low speeds like in heavy traffic
#define DefLowSpeedDesiredDistanceConst 40.0

// A absolute minimum distance for low speeds like in heavy traffic
#define DefLowSpeedMinDistanceConst 20.0

using std::placeholders::_1;

using namespace std::chrono;

class VehicleControlLong : public rclcpp::Node
{
  public:
    VehicleControlLong() : Node("VehicleControlLong")
    {
        ccControler.initialize();

        collectData = this->declare_parameter("collectData", false);

        subAckermann = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>("ackermann", 1, std::bind(&VehicleControlLong::ackermannCallback, this, _1));
        subVelocity = this->create_subscription<std_msgs::msg::Float64>("gps/velocity", 1, std::bind(&VehicleControlLong::velocityCallback, this, _1));
        subVehicle_state = this->create_subscription<car_msgs::msg::VehicleStateStamped>("vehicle_state", 1, std::bind(&VehicleControlLong::vehicle_stateCallback, this, _1));
        sub_rpm = this->create_subscription<std_msgs::msg::Float64>("rpm", 1, std::bind(&VehicleControlLong::rpmCallback, this, _1));
        sub_imu = this->create_subscription<sensor_msgs::msg::Imu>("imu", 1, std::bind(&VehicleControlLong::imu_callback, this, _1));

        step_timer = this->create_wall_timer(20ms, std::bind(&VehicleControlLong::make_step, this));

        pub_throttle = this->create_publisher<car_msgs::msg::ThrottleCMDStamped>("throttle", 1);
        pub_brake = this->create_publisher<car_msgs::msg::BrakeCMDStamped>("brake", 1);
        enable_disable_publisher = this->create_publisher<car_msgs::msg::EnableDisableCMDStamped>("enable_disable", 1);

        enable_disable_subscriber_ = this->create_subscription<car_msgs::msg::EnableDisableCMDStamped>("enable_disable", 1, std::bind(&VehicleControlLong::enable_disable_callback, this, _1));
        ccControler.in.external_reset = false;
        ccControler.in.rps = 0;
        ccControler.in.pitch = 0;
        ccControler.in.upper_rate = 0;

        if (collectData)
        { // start new measurement
            out.open("vehicleControlOutput.txt", std::ios::out);
            out << std::fixed << std::setprecision(3) << std::endl;
        }
    }

  private:
    rclcpp::Publisher<car_msgs::msg::ThrottleCMDStamped>::SharedPtr pub_throttle;
    rclcpp::Publisher<car_msgs::msg::BrakeCMDStamped>::SharedPtr pub_brake;
    rclcpp::Publisher<car_msgs::msg::EnableDisableCMDStamped>::SharedPtr enable_disable_publisher;

    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr subAckermann;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subVelocity;
    rclcpp::Subscription<car_msgs::msg::VehicleStateStamped>::SharedPtr subVehicle_state;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_rpm;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
    rclcpp::Subscription<car_msgs::msg::EnableDisableCMDStamped>::SharedPtr enable_disable_subscriber_;

    rclcpp::TimerBase::SharedPtr step_timer;

    vehicle_control_long::SpeedController ccControler;

    bool collectData = false;
    std::ofstream out;
    double egoTargetVelocity = 0;
    double egoTargetAcceleration = 0;
    void ackermannCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
    {
        egoTargetVelocity = msg->drive.speed;
        egoTargetAcceleration = msg->drive.acceleration;
        // Set Rate Limiter to the given acceleration from ackermannmsg but
        ccControler.in.upper_rate = egoTargetAcceleration;
        ccControler.in.lower_rate = -egoTargetAcceleration;
    }

    void velocityCallback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        egoVelocity = (msg->data);
        ccControler.in.act_velocity = egoVelocity;
    }

    void rpmCallback(const std_msgs::msg::Float64::SharedPtr msg) { ccControler.in.rps = msg->data / 60.0; }

    void enable_disable_callback(const car_msgs::msg::EnableDisableCMDStamped::SharedPtr msg)
    {
        if (msg->enable_disable.enable_brake.data || msg->enable_disable.enable_throttle.data)
        {
            ccControler.in.external_reset = true;
            std::cout << "reset" << std::endl;
        }
    }

    double egoVelocity = 0;
    void vehicle_stateCallback(const car_msgs::msg::VehicleStateStamped::SharedPtr msg)
    {
        /*egoVelocity = (msg->vehicle_state.wheels.lf_speed.data +
                                   msg->vehicle_state.wheels.rf_speed.data +
                                   msg->vehicle_state.wheels.lr_speed.data +
                                   msg->vehicle_state.wheels.rr_speed.data) / 4.0;
        ccControler.in.act_velocity = egoVelocity;*/

        // If true ACC able
        if (idCIPV == idA1Obj && idCIPV != 0 && cipvVelocity < egoTargetVelocity)
        {
            double minDistance = cipvVelocity / 2;
            double desiredDistance = minDistance + get_parameter("DistanceFactor").as_double() * cipvVelocity;
            std::cout << "Min Distance: " << minDistance << std::endl;
            // We don't want the car to stop within 0m distance.
            if (cipvVelocity <= get_parameter("LowSpeedVelocityCap").as_double())
            {
                minDistance = get_parameter("LowSpeedMinDistanceConst").as_double();
                desiredDistance = get_parameter("LowSpeedDesiredDistanceConst").as_double();
            }
            // To near must decelerate
            if (cipvDistance < minDistance)
            {
                ccControler.in.target_velocity = cipvVelocity * (1 - get_parameter("VelocityFactor").as_double());
                std::cout << "Near State" << std::endl;
            }
            // Perfect hold CIPV Velocity
            else if (cipvDistance > minDistance && cipvDistance < desiredDistance)
            {
                ccControler.in.target_velocity = cipvVelocity;
                std::cout << "Hold State" << std::endl;
            }
            // To far need to accelerate
            else if (cipvDistance > desiredDistance && (cipvVelocity * (1 + get_parameter("VelocityFactor").as_double())) <= egoTargetVelocity)
            {
                // May be a an average of cipvVelocity and egoVelocity ist best for this case
                // And make to different cases one for cipvVelocity is < than egoVelocity one for cipvVelocity > than egoVelocity
                ccControler.in.target_velocity = cipvVelocity * (1 + get_parameter("VelocityFactor").as_double());
                std::cout << "Far State> " << egoVelocity << std::endl;
            }
        }
        else
        {
            ccControler.in.target_velocity = egoTargetVelocity;
        }

        // std::cout << "Velocity Target: " << ccControler.in.target_speed << std::endl;
        // std::cout << "CIPV Distance: " << cipvDistance << std::endl;
        // std::cout << "Param: " << get_parameter("Test").as_double() << std::endl;

        // std::cout << "Throttle Target: " << ccControler.controler_Y.tar_throttle << std::endl;
        // std::cout << "Throttle Brake: " << ccControler.controler_Y.tar_brake << std::endl;

        // Stop to zero when the desired speed is 0 and the speed of the vehicle is 9 or lower, the car has to brake so it does not drive in idle speed
        //  if(egoVelocity <= 9 && ccControler.controler_U.target_vel < 1)
        //  {
        //          brake_command.brake.brake_percentage.data = 0.4;
        //  }
    }

    void make_step()
    {
        ccControler.step();
        ccControler.in.external_reset = false;
        double epsi = 0.0;
        std::cout << std::fixed << std::setprecision(2) << std::endl;
        std::cout << "------------------" << duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count() << "------------------" << std::endl;
        std::cout << "epsi: " << epsi << std::endl;
        std::cout << "GPS vel: " << egoVelocity << "km/h " << std::endl;
        std::cout << "out vel: " << ccControler.out.setpoint_velocity << "km/h" << std::endl;
        std::cout << "target: " << ccControler.in.target_velocity << "km/h" << std::endl;
        std::cout << "throttle: " << ccControler.out.throttle_percentage << "% - brake: " << ccControler.out.brake_percentage << "%" << std::endl;

        if (collectData && ccControler.out.setpoint_velocity < 130)
        {
            out << "------------------" << duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count() << "------------------" << std::endl;
            out << "GPS vel: " << egoVelocity << "km/h " << std::endl;
            out << "out vel: " << ccControler.out.setpoint_velocity << "km/h" << std::endl;
            out << "target: " << ccControler.in.target_velocity << "km/h" << std::endl;
            out << "throttle: " << ccControler.out.throttle_percentage << "% - brake: " << ccControler.out.brake_percentage << "%" << std::endl;
        }

        if (egoTargetVelocity < 1.0 && egoVelocity <= 6.0 || ccControler.out.setpoint_velocity > 200)
        {
            car_msgs::msg::ThrottleCMDStamped throttle_command;
            throttle_command.header.stamp = this->now();
            throttle_command.throttle.throttle_percentage.data = 0;
            pub_throttle->publish(throttle_command);

            car_msgs::msg::BrakeCMDStamped brake_command;
            brake_command.header.stamp = this->now();
            brake_command.brake.brake_percentage.data = 0.27;
            pub_brake->publish(brake_command);
            std::cout << "state: standing" << std::endl;
        }
        else if (ccControler.out.throttle_percentage > epsi)
        {
            car_msgs::msg::ThrottleCMDStamped throttle_command;
            throttle_command.header.stamp = this->now();
            throttle_command.throttle.throttle_percentage.data = ccControler.out.throttle_percentage;
            pub_throttle->publish(throttle_command);

            car_msgs::msg::BrakeCMDStamped brake_command;
            brake_command.header.stamp = this->now();
            brake_command.brake.brake_percentage.data = 0;
            pub_brake->publish(brake_command);
            std::cout << "state: throttle" << std::endl;
        }
        else if (ccControler.out.brake_percentage > epsi)
        {
            car_msgs::msg::ThrottleCMDStamped throttle_command;
            throttle_command.header.stamp = this->now();
            throttle_command.throttle.throttle_percentage.data = 0;
            pub_throttle->publish(throttle_command);

            car_msgs::msg::BrakeCMDStamped brake_command;
            brake_command.header.stamp = this->now();
            brake_command.brake.brake_percentage.data = ccControler.out.brake_percentage;
            pub_brake->publish(brake_command);
            std::cout << "state: brake" << std::endl;
        }
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        ccControler.in.pitch = pitch * (180 / PI);
    }

    // Initial the IDs should never be same, that would mean an ACC Car would be detected
    int idCIPV = 0;
    int idA1Obj = 1;
    double cipvVelocity = 0;
    double cipvDistance = 0;
    bool high_Beam_On = false;
};
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    std::vector<rclcpp::Parameter> params = {rclcpp::Parameter("use_sim_time", true)};
    auto node = std::make_shared<VehicleControlLong>();
    rcl_interfaces::msg::ParameterDescriptor pd;
    node->declare_parameter("VelocityFactor", DefVelocityFactor, pd);
    node->declare_parameter("DistanceFactor", DefDistanceFactor, pd);
    node->declare_parameter("LowSpeedVelocityCap", DefLowSpeedVelocityCap, pd);
    node->declare_parameter("LowSpeedDesiredDistanceConst", DefLowSpeedDesiredDistanceConst, pd);
    node->declare_parameter("LowSpeedMinDistanceConst", DefLowSpeedMinDistanceConst, pd);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}