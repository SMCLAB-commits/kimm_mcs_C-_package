#ifndef SERIAL_COMMUNICATION_SERIAL_NODE_HPP_
#define SERIAL_COMMUNICATION_SERIAL_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <vector>

#include <cmath>
#include "navsat_conversions.h" // for UTM

#include <geometry_msgs/msg/quaternion_stamped.hpp> // for gps heading
#include <sensor_msgs/msg/nav_sat_fix.hpp>          // for gps
#include <sensor_msgs/msg/point_cloud.hpp>          // for subscribe dcs data
#include <std_msgs/msg/byte_multi_array.hpp>        // for subscribe LP data

#include "kimm_mcs/msg/ugv_ctrl_cmd.hpp"

class kimm_mcs_node : public rclcpp::Node
{
public:
    kimm_mcs_node()
      : Node("kimm_mcs")
    {
        auto qos_profile = rclcpp::QoS(rclcpp::KeepLast(10));
        // qos_profile.best_effort();  // Best effort reliability
        qos_profile.reliable();  // reliable reliability
        
        // publisher
        pub_ = this->create_publisher<kimm_mcs::msg::UgvCtrlCmd>("mcs_cmd", qos_profile);

        // subscriber
        sub_ugv_ = create_subscription<sensor_msgs::msg::PointCloud>("ugv_sen", qos_profile,
            std::bind(&kimm_mcs_node::SubUgv, this, std::placeholders::_1));
        sub_gps_ = create_subscription<sensor_msgs::msg::NavSatFix>("fix", qos_profile,
            std::bind(&kimm_mcs_node::GPSCallback, this, std::placeholders::_1));
        sub_gps_heading_ = create_subscription<geometry_msgs::msg::QuaternionStamped>("heading", qos_profile,
            std::bind(&kimm_mcs_node::GPSHeadingCallback, this, std::placeholders::_1));
        sub_lp_status_ = create_subscription<std_msgs::msg::ByteMultiArray>("lp_status", qos_profile,
            std::bind(&kimm_mcs_node::LPCallback, this, std::placeholders::_1));

        declare_parameter("serial_port", "/dev/ttyUSB0");
        declare_parameter("baud_rate", 57600);
        declare_parameter("simulation", false);

        fd_ = -1;

        // if (!openPort()) {
        //     RCLCPP_FATAL(get_logger(), "Failed to open serial port");
        //     rclcpp::shutdown();
        // }

        // Read timer: 100ms마다 데이터를 읽음
        read_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&kimm_mcs_node::readSerialData, this));

        // Write timer: 100ms마다 데이터를 보냄
        write_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&kimm_mcs_node::sendPacket, this));
    }

    ~kimm_mcs_node() override;

    bool openPort();
    void closePort();
    int readData(char *buffer, size_t size);
    int writeData(const std::string &data);
    void init();
    
    std::string port_;
    int baud_rate_;
    kimm_mcs::msg::UgvCtrlCmd mcs_cmd;
    char recved_packet[256];
    char send_packet[256];

private:
    void readSerialData();  // read serial packet and call processPacket
    void sendPacket();      // put data into packet and send
    void processPacket(const char* packet, size_t length);  // packet to data variables
    void calc_simulation(); // for ugv moving simulation

    int fd_;  // File descriptor for the serial port
    struct termios tty_;

    std::vector<char> serial_buffer_;
    
    rclcpp::TimerBase::SharedPtr read_timer_;  // 데이터 읽기 타이머
    rclcpp::TimerBase::SharedPtr write_timer_; // 패킷 전송 타이머
    
    rclcpp::Publisher<kimm_mcs::msg::UgvCtrlCmd>::SharedPtr pub_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud>::SharedPtr sub_ugv_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_gps_;
    rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr sub_gps_heading_;
    rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr sub_lp_status_;

    void SubUgv(const sensor_msgs::msg::PointCloud::SharedPtr msg);
    void GPSCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
    void GPSHeadingCallback(const geometry_msgs::msg::QuaternionStamped::SharedPtr msg);
    void LPCallback(const std_msgs::msg::ByteMultiArray msg);

    size_t count_;

    char payload_length;
    char packet_sequency;
    char source_id;
    char destination_id;
    char message_id;

    // MCS
    bool f_simulation;
    bool f_gmcs_connected;

    // ugv ctrl cmd --
    // GMCS -> MCS
    char operation_mode;

    float stick_steer_cmd;
    float stick_brake_cmd;
    float stick_accel_cmd;
    
    char stick_ruddr_cmd;

    float waypt_altitude_cmd;
    float waypt_max_spd_cmd;
    float waypt_head_ang_cmd;

    float takeoff_altitude_cmd;
    float takeoff_climbrate_cmd;
    float takeoff_head_ang_cmd;

    char landing_site_cmd;
    float landing_climbrate_cmd;
    float landing_head_ang_cmd;

    char emergency_mode;

    double tar_waypt_latitude;
    double tar_waypt_longitude;

    char switch_cmd_1_8;
    char switch_cmd_9_16;

    char lp1_landing_cmd;
    char lp1_takeoff_cmd;
    char lp1_landing_done;
    char lp1_takeoff_done;
    char lp2_landing_cmd;
    char lp2_takeoff_cmd;
    char lp2_landing_done;
    char lp2_takeoff_done;

    // MCS -> GMCS
    // data set #0
    char DATASET_N;     //0
    char GPS_SAT_N;
    float ROLL_ANGLE;   // -180 ~ 180 deg, res 0.00549
    float PITCH_ANGLE;  // -180 ~ 180 deg, res 0.00549
    float YAW_ANGLE;    // -180 ~ 180 deg, res 0.00549

    double UGV_LAT;     // lat deg * 10,000,000, res 1cm
    double UGV_LON;     // lon deg * 10,000,000, res 1cm
    float UGV_ALT;      // -100 ~ 1000 m, res 0.0168m

    char GROUND_SPEED;  // m/s * 10, res 0.1m/s
    float COURSE_HEADING_ANGLE; // -180 ~ 180 deg, res 0.00549

    char SIMULATION_ONOFF;  // bit7 0:off, 1:on
    char ERROR_STATE;       // 0 : none, 1 : error
    char EMERGENCY_CONTROLLING; // 0 : none, 1 : controlling
    char SYSTEM_STATUS;     // bit7 0:normal 1:error, bit6 0:GMCS ctrl 1:emergency ctrl
    short SYSTEM_VOLTAGE1;  // 0~655.35V, res 0.01V
    char SYSTEM_CURRENT1;   // 0~25.5A, res 0.1A
    short SYSTEM_VOLTAGE2;  // 0~655.35V, res 0.01V
    char SYSTEM_CURRENT2;   // 0~25.5A, res 0.1A

    // data set #2
    // char DATASET_N;     //2
    char LP1_STATE;
    // bit2 : LP1 charge                - 0:not charging, 1:charging
    // bit3 : LP1 fix                   - 0:not fix, 1:fix
    // bit4 : LP1 up/down               - 0:down, 1:up
    // bit5 : LP1 takeoff/landing ready - 0:not ready, 1:ready
    // bit6 : LP1 takeoff/landing ok    - 0:not ok, 1:ok
    // bit7 : LP1 UAV occupancy         - 0:not occupied, 1:occupied
    
    char LP2_STATE;
    // bit2 : LP2 charge                - 0:not charging, 1:charging
    // bit3 : LP2 fix                   - 0:not fix, 1:fix
    // bit4 : LP2 up/down               - 0:down, 1:up
    // bit5 : LP2 takeoff/landing ready - 0:not ready, 1:ready
    // bit6 : LP2 takeoff/landing ok    - 0:not ok, 1:ok
    // bit7 : LP2 UAV occupancy         - 0:not occupied, 1:occupied

    // -- ugv ctrl cmd

    bool f_emergency;


    // simulation
    double lat_0;
    double lon_0;
    double lat_cur;
    double lon_cur;
    double lat_tar;
    double lon_tar;
    float simul_vel;
    double simul_time;
    double info_time;

    double ugv_real_str;
    double ugv_real_brk;
    double ugv_real_vel;
    double ugv_real_volt;
};

#endif  // SERIAL_COMMUNICATION_SERIAL_NODE_HPP_
