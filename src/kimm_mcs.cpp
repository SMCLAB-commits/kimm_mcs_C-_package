#include "kimm_mcs/kimm_mcs.hpp"


kimm_mcs_node::~kimm_mcs_node()
{
    closePort();
}

bool kimm_mcs_node::openPort()
{
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("kimm_mcs_node"), "Failed to open port: %s", strerror(errno));
        return false;
    }

    memset(&tty_, 0, sizeof(tty_));
    if (tcgetattr(fd_, &tty_) != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("kimm_mcs_node"), "Error getting terminal attributes: %s", strerror(errno));
        return false;
    }

    cfsetospeed(&tty_, baud_rate_);
    cfsetispeed(&tty_, baud_rate_);

    tty_.c_cflag = (tty_.c_cflag & ~CSIZE) | CS8;  // 8-bit chars
    tty_.c_iflag &= ~IGNBRK;  // Disable break processing
    tty_.c_lflag = 0;         // No signaling chars, no echo, no canonical processing
    tty_.c_oflag = 0;         // No remapping, no delays
    tty_.c_cc[VMIN]  = 0;     // Read at least 1 character
    tty_.c_cc[VTIME] = 0;     // Timeout in deciseconds

    tcflush(fd_, TCIFLUSH);
    if (tcsetattr(fd_, TCSANOW, &tty_) != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("kimm_mcs_node"), "Error setting terminal attributes: %s", strerror(errno));
        return false;
    }

    RCLCPP_INFO(rclcpp::get_logger("kimm_mcs_node"), "serial opened");
    return true;
}

void kimm_mcs_node::closePort()
{
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
    RCLCPP_INFO(rclcpp::get_logger("kimm_mcs_node"), "serial closed");
}

int kimm_mcs_node::readData(char *buffer, size_t size)
{
    if (fd_ < 0) return 0;
    return read(fd_, buffer, size);
}

int kimm_mcs_node::writeData(const std::string &data)
{
    if (fd_ < 0) return 0;
    return write(fd_, data.c_str(), data.size());
}

void kimm_mcs_node::readSerialData()
{
    if (fd_ < 0) return;

    char buffer[256];
    int bytes_read = readData(buffer, sizeof(buffer));

    if (bytes_read > 0) {
        serial_buffer_.insert(serial_buffer_.end(), buffer, buffer + bytes_read);
    }
    
    while (serial_buffer_.size() >= 63) {
        const char header[2] = {(char)0xAA, (char)0x55};
        auto it = std::search(serial_buffer_.begin(), serial_buffer_.end(), header, header + 2);

        if (it == serial_buffer_.end()) {
            break; 
        }

        if (it != serial_buffer_.begin()) {
            serial_buffer_.erase(serial_buffer_.begin(), it);
        }

        if (serial_buffer_.size() < 63) {
            break;
        }

        processPacket(serial_buffer_.data(), 63);
        serial_buffer_.erase(serial_buffer_.begin(), serial_buffer_.begin() + 63);
    }
}

void kimm_mcs_node::sendPacket()    // 100ms
{
    if(f_gmcs_connected){
        char send_packet[63];
        unsigned short temp_short;
        unsigned long temp_long;
        double temp_double;
        int i;
        // packet header
        send_packet[0] = 0xAA;
        send_packet[1] = 0x55;

        // echo from 0~31
        for(i=2;i<32;i++) send_packet[i] = recved_packet[i];

        // dataset 0 2 번갈아가며 보냄
        if(DATASET_N == 0){
            SIMULATION_ONOFF = 0;

            send_packet[32] = DATASET_N;
            send_packet[33] = GPS_SAT_N;

            temp_short = (ROLL_ANGLE + 180.0) / 360.0 * 65535;
            send_packet[34] = (temp_short & 0xFF00) >> 8;
            send_packet[35] = temp_short & 0x00FF;
            temp_short = (PITCH_ANGLE + 180.0) / 360.0 * 65535;
            send_packet[36] = (temp_short & 0xFF00) >> 8;
            send_packet[37] = temp_short & 0x00FF;
            temp_short = (YAW_ANGLE + 180.0) / 360.0 * 65535;
            send_packet[38] = (temp_short & 0xFF00) >> 8;
            send_packet[39] = temp_short & 0x00FF;

            temp_long = UGV_LAT * 10000000;
            send_packet[40] = (temp_long & 0xFF000000) >> 24;
            send_packet[41] = (temp_long & 0x00FF0000) >> 16;
            send_packet[42] = (temp_long & 0x0000FF00) >> 8;
            send_packet[43] = temp_long & 0x000000FF;
            temp_long = UGV_LON * 10000000;
            send_packet[44] = (temp_long & 0xFF000000) >> 24;
            send_packet[45] = (temp_long & 0x00FF0000) >> 16;
            send_packet[46] = (temp_long & 0x0000FF00) >> 8;
            send_packet[47] = temp_long & 0x000000FF;

            temp_short = (UGV_ALT + 100.0) / 1100.0 * 65535;
            send_packet[48] = (temp_short & 0xFF00) >> 8;
            send_packet[49] = temp_short & 0x00FF;

            send_packet[50] = GROUND_SPEED;

            temp_double = (-YAW_ANGLE + 0.5*M_PI) / M_PI *180.0;
            if(temp_double > 180) temp_double = temp_double - 360;
            if(temp_double < -180) temp_double = temp_double + 360;

            temp_short = temp_double + 180;
            send_packet[51] = (temp_short & 0xFF00) >> 8;
            send_packet[52] = temp_short & 0x00FF;

            send_packet[53] = SIMULATION_ONOFF << 7;
            send_packet[54] = ERROR_STATE << 7 | EMERGENCY_CONTROLLING << 6;

            temp_short = SYSTEM_VOLTAGE1;
            send_packet[55] = (temp_short & 0xFF00) >> 8;
            send_packet[56] = temp_short & 0x00FF;

            send_packet[57] = 0;
            send_packet[58] = 0;
            send_packet[59] = 0;
            send_packet[60] = 0;

            DATASET_N = 2;

            // 시뮬레이션 여부에 따라 넣는 변수 값이 달라짐
            if(f_simulation){
                SIMULATION_ONOFF = 1;

                lat_tar = tar_waypt_latitude;
                lon_tar = tar_waypt_longitude;

                calc_simulation();

                // GPS_SAT_N
                send_packet[33] = 10;

                // ROLL_ANGLE, PITCH_ANGLE, YAW_ANGLE
                temp_short = (0 + 180.0) / 360.0 * 65535;
                send_packet[34] = (temp_short & 0xFF00) >> 8;
                send_packet[35] = temp_short & 0x00FF;
                temp_short = (0 + 180.0) / 360.0 * 65535;
                send_packet[36] = (temp_short & 0xFF00) >> 8;
                send_packet[37] = temp_short & 0x00FF;
                temp_short = (0 + 180.0) / 360.0 * 65535;
                send_packet[38] = (temp_short & 0xFF00) >> 8;
                send_packet[39] = temp_short & 0x00FF;

                temp_long = lat_cur * 10000000;
                send_packet[40] = (temp_long & 0xFF000000) >> 24;
                send_packet[41] = (temp_long & 0x00FF0000) >> 16;
                send_packet[42] = (temp_long & 0x0000FF00) >> 8;
                send_packet[43] = temp_long & 0x000000FF;
                temp_long = lon_cur * 10000000;
                send_packet[44] = (temp_long & 0xFF000000) >> 24;
                send_packet[45] = (temp_long & 0x00FF0000) >> 16;
                send_packet[46] = (temp_long & 0x0000FF00) >> 8;
                send_packet[47] = temp_long & 0x000000FF;
                // 고흥 항공센터 격납고 앞34.610932, 127.207878

                // UGV_ALT
                temp_short = (10 + 100.0) / 1100.0 * 65535;
                send_packet[48] = (temp_short & 0xFF00) >> 8;
                send_packet[49] = temp_short & 0x00FF;
                
                // GROUND_SPEED
                send_packet[50] = 1 * 10;

                // YAW_ANGLE
                temp_short = 0 + 180;
                send_packet[51] = (temp_short & 0xFF00) >> 8;
                send_packet[52] = temp_short & 0x00FF;

                // SIMULATION_ONOFF
                send_packet[53] = SIMULATION_ONOFF << 7;
                send_packet[54] = ERROR_STATE << 7 | EMERGENCY_CONTROLLING << 6;

                // SYSTEM_VOLTAGE1
                temp_short = 78.0 * 10.0;
                send_packet[55] = (temp_short & 0xFF00) >> 8;
                send_packet[56] = temp_short & 0x00FF;

                send_packet[57] = 0;
                send_packet[58] = 0;
                send_packet[59] = 0;
                send_packet[60] = 0;
            }
        }
        else{
            send_packet[32] = 2;    // DATASET_N

            send_packet[33] = LP1_STATE;
            send_packet[34] = LP2_STATE;
            for(i=35;i<61;i++) send_packet[i] = 0;
            DATASET_N = 0;
        }

        temp_short = 0;
        for(i=2;i<61;i++) temp_short += send_packet[i];
        send_packet[61] = (temp_short & 0xFF00) >> 8;
        send_packet[62] = temp_short & 0x00FF;


        // // MCS -> GMCS
        // // data set #0
        // char DATASET_N;     //0
        // char GPS_SAT_N;
        // float ROLL_ANGLE;   // -180 ~ 180 deg, res 0.00549
        // float PITCH_ANGLE;  // -180 ~ 180 deg, res 0.00549
        // float YAW_ANGLE;    // -180 ~ 180 deg, res 0.00549

        // double UGV_LAT;     // lat deg * 10,000,000, res 1cm
        // double UGV_LON;     // lon deg * 10,000,000, res 1cm
        // float UGV_ALT;      // -100 ~ 1000 m, res 0.0168m

        // char GROUND_SPEED;  // m/s * 10, res 0.1m/s
        // float COURSE_HEADING_ANGLE; // -180 ~ 180 deg, res 0.00549

        // char SIMULATION_ONOFF;  // bit7 0:off, 1:on
        // char SYSTEM_STATUS;     // bit7 0:normal 1:error, bit6 0:GMCS ctrl 1:emergency ctrl
        // short SYSTEM_VOLTAGE1;  // 0~655.35V, res 0.01V
        // char SYSTEM_CURRENT1;   // 0~25.5A, res 0.1A
        // short SYSTEM_VOLTAGE2;  // 0~655.35V, res 0.01V
        // char SYSTEM_CURRENT2;   // 0~25.5A, res 0.1A

        // // data set #2
        // // char DATASET_N;     //2
        // char LP1_STATE;
        // // bit2 : LP1 charge                - 0:not charging, 1:charging
        // // bit3 : LP1 fix                   - 0:not fix, 1:fix
        // // bit4 : LP1 up/down               - 0:down, 1:up
        // // bit5 : LP1 takeoff/landing ready - 0:not ready, 1:ready
        // // bit6 : LP1 takeoff/landing ok    - 0:not ok, 1:ok
        // // bit7 : LP1 UAV occupancy         - 0:not occupied, 1:occupied
        
        // char LP2_STATE;
        // // bit2 : LP2 charge                - 0:not charging, 1:charging
        // // bit3 : LP2 fix                   - 0:not fix, 1:fix
        // // bit4 : LP2 up/down               - 0:down, 1:up
        // // bit5 : LP2 takeoff/landing ready - 0:not ready, 1:ready
        // // bit6 : LP2 takeoff/landing ok    - 0:not ok, 1:ok
        // // bit7 : LP2 UAV occupancy         - 0:not occupied, 1:occupied

        int bytes_written = writeData(send_packet);
        if (bytes_written <= 0) RCLCPP_WARN(get_logger(), "Failed to send packet");

        // 1초에 한 번 데이터 모니터링
        double temptime = get_clock()->now().seconds() - info_time;
        if(temptime > 1.0){
            info_time = get_clock()->now().seconds();
            RCLCPP_INFO(get_logger(), "==================== From GMCS ====================");
            RCLCPP_INFO(get_logger(), "operation mode : %d", operation_mode);
            if(operation_mode == 1) RCLCPP_INFO(get_logger(), "str : %f deg, brk : %f, acc : %f", stick_steer_cmd, stick_brake_cmd, stick_accel_cmd);
            if(operation_mode == 2) RCLCPP_INFO(get_logger(), "tar lat : %f, tar lon : %f", tar_waypt_latitude, tar_waypt_longitude);
            if(operation_mode == 5) RCLCPP_INFO(get_logger(), "take off heading angle : %f", takeoff_head_ang_cmd);
            if(operation_mode == 6) RCLCPP_INFO(get_logger(), "landing heading angle : %f", landing_head_ang_cmd);
            RCLCPP_INFO(get_logger(), "==================== From DCS ====================");
            RCLCPP_INFO(get_logger(), "UGV str : %lf, UGV vel : %lf, UGV brk : %lf, UGV voltage : %lf", ugv_real_str, ugv_real_vel, ugv_real_brk, ugv_real_volt);
            RCLCPP_INFO(get_logger(), "LP1 - charge : %d, fix : %d, up/down : %d, T/L ready : %d, T/L ok : %d, UAV OCC : %d",
                LP1_STATE/128, (LP1_STATE%128)/64, ((LP1_STATE%128)%64)/32, (((LP1_STATE%128)%64)%32)/16, ((((LP1_STATE%128)%64)%32)%16)/8, (((((LP1_STATE%128)%64)%32)%16)%8)/4);
            RCLCPP_INFO(get_logger(), "LP2 - charge : %d, fix : %d, up/down : %d, T/L ready : %d, T/L ok : %d, UAV OCC : %d",
                LP2_STATE/128, (LP2_STATE%128)/64, ((LP2_STATE%128)%64)/32, (((LP2_STATE%128)%64)%32)/16, ((((LP2_STATE%128)%64)%32)%16)/8, (((((LP2_STATE%128)%64)%32)%16)%8)/4);
        }
    }
}

void kimm_mcs_node::processPacket(const char* packet, size_t length)
{
    long unsigned int i;
    short calc_checksum = 0, bit_checksum = 0;
    // check packet header and length
    if(packet[0] == 0xAA && packet[1] == 0x55 && length == 63){
        // checksum
        unsigned short calc_checksum = 0;
        for (size_t i = 2; i < 61; ++i){
            calc_checksum += static_cast<unsigned char>(packet[i]);
        }

        unsigned short recv_checksum = (static_cast<unsigned char>(packet[61]) << 8) | (static_cast<unsigned char>(packet[62]));

        if (calc_checksum != recv_checksum) {
            RCLCPP_WARN(get_logger(), "checksum mismatch: calc: %d, recv: %d", calc_checksum, recv_checksum);
            return;
        } 
        else{
            RCLCPP_INFO(get_logger(), "checksum calc: %d, checksum recv: %d", calc_checksum, recv_checksum);
        }

        for (size_t i = 0; i < length; ++i){
            recved_packet[i] = packet[i];
        }

        f_gmcs_connected = true;

        payload_length = packet[2];
        packet_sequency = packet[3];
        source_id = packet[4];
        destination_id = packet[6];
        message_id = packet[9];
        operation_mode = packet[10];
        
        if(operation_mode == 255) f_emergency = true;// emergency
        else{
            f_emergency = false;
            if(operation_mode == 1){ // stick auto
                stick_steer_cmd = (packet[11] << 8 | packet[12]) * 180.0 / 65535.0 - 90.0;
                stick_brake_cmd = (packet[13] << 8 | packet[14]) * 100 / 65535.0;
                stick_accel_cmd = (packet[15] << 8 | packet[16]) * 100 / 65535.0;
                stick_ruddr_cmd = 0;
            }
            else{
                stick_steer_cmd = 0;
                stick_brake_cmd = 0;
                stick_accel_cmd = 0;
            }

            if(operation_mode == 2){ // waypoint
                waypt_altitude_cmd = (packet[11] << 8 | packet[12]) * 1000.0 / 65535.0;
                waypt_max_spd_cmd = (packet[13] << 8 | packet[14]) * 1000.0 / 65535.0;
                waypt_head_ang_cmd = (packet[15] << 8 | packet[16]) * 360.0 / 65535.0;
            }

            if(operation_mode == 5){ // auto take-off
                takeoff_altitude_cmd = (packet[11] << 8 | packet[12]) * 1000.0 / 65535.0;
                takeoff_climbrate_cmd = (packet[13] << 8 | packet[14]) * 100.0 / 65535.0 - 100.0;
                takeoff_head_ang_cmd = (packet[15] << 8 | packet[16]) * 360.0 / 65535.0;
            }

            if(operation_mode == 6){ // auto landing
                landing_site_cmd = packet[11];
                landing_climbrate_cmd = (packet[13] << 8 | packet[14]) * 100.0 / 65535.0 - 100.0;
                landing_head_ang_cmd = (packet[15] << 8 | packet[16]) * 360.0 / 65535.0;
            }
        }
        
        unsigned long int temp_lat, temp_lon;
        temp_lat = packet[21]<<24 | packet[22]<<16 | packet[23]<<8 | packet[24];
        temp_lon = packet[25]<<24 | packet[26]<<16 | packet[27]<<8 | packet[28];
        tar_waypt_latitude = (double)(temp_lat * 0.0000001);
        tar_waypt_longitude = (double)(temp_lon * 0.0000001);

        lp1_landing_cmd = packet[29] & 0b10000000;
        lp1_takeoff_cmd = packet[29] & 0b01000000;
        lp1_landing_done = packet[29] & 0b00100000;
        lp1_takeoff_done = packet[29] & 0b00010000;
        lp2_landing_cmd = packet[29] & 0b00001000;
        lp2_takeoff_cmd = packet[29] & 0b00000100;
        lp2_landing_done = packet[29] & 0b00000010;
        lp2_takeoff_done = packet[29] & 0b00000001;

        switch_cmd_9_16 = packet[30];
        switch_cmd_1_8 = packet[31];
        

        mcs_cmd.operation_mode = operation_mode;
        mcs_cmd.stick_steer_cmd = stick_steer_cmd;
        mcs_cmd.stick_brake_cmd = stick_brake_cmd;
        mcs_cmd.stick_accel_cmd = stick_accel_cmd;
        mcs_cmd.stick_ruddr_cmd = stick_ruddr_cmd;

        mcs_cmd.waypt_altitude_cmd = waypt_altitude_cmd;
        mcs_cmd.waypt_max_spd_cmd = waypt_max_spd_cmd;
        mcs_cmd.waypt_head_ang_cmd = waypt_head_ang_cmd;

        mcs_cmd.takeoff_altitude_cmd = takeoff_altitude_cmd;
        mcs_cmd.takeoff_climbrate_cmd = takeoff_climbrate_cmd;
        mcs_cmd.takeoff_head_ang_cmd = takeoff_head_ang_cmd;

        mcs_cmd.landing_site_cmd = landing_site_cmd;
        mcs_cmd.landing_climbrate_cmd = landing_climbrate_cmd;
        mcs_cmd.landing_head_ang_cmd = landing_head_ang_cmd;

        mcs_cmd.emergency_mode = f_emergency;

        mcs_cmd.tar_waypt_latitude = tar_waypt_latitude;
        mcs_cmd.tar_waypt_longitude = tar_waypt_longitude;

        mcs_cmd.switch_cmd_9_16 = switch_cmd_9_16;
        mcs_cmd.switch_cmd_1_8 = switch_cmd_1_8;

        pub_->publish(mcs_cmd);
    }
    else{
        RCLCPP_INFO(get_logger(), "packet is broken");
    }
}

void kimm_mcs_node::calc_simulation(){
    double dt;
    dt = this->get_clock()->now().seconds() - simul_time;
    simul_time = this->get_clock()->now().seconds();
    if(dt > 1) dt = 0;
    
    if(operation_mode == 2){
        double d_lat = lat_tar - lat_cur;
        double d_lon = lon_tar - lon_cur;
        double d = sqrt(d_lat * d_lat + d_lon * d_lon);

        double dlat = d_lat / d;
        double dlon = d_lon / d;
        lat_cur = (ugv_real_vel * 0.00001) * dlat * dt + lat_cur;
        lon_cur = (ugv_real_vel * 0.00001) * dlon * dt + lon_cur;
    }
}

void kimm_mcs_node::SubUgv(const sensor_msgs::msg::PointCloud::SharedPtr msg){
    // msg.channels[0].values[0] = ugv_brk_sen;
    // msg.channels[0].values[1] = ugv_str_sen1_rad;
    // msg.channels[0].values[2] = ugv_vel_sen * 0.7632 * M_PI / 9.0 / 60.0;
    // msg.channels[0].values[3] = bat_vol/10.0;
    ugv_real_brk = msg->channels[0].values[0];
    ugv_real_str = msg->channels[0].values[1];
    ugv_real_vel = msg->channels[0].values[2];
    ugv_real_volt = msg->channels[0].values[3];

    GROUND_SPEED = ugv_real_vel * 10;
    SYSTEM_VOLTAGE1 = ugv_real_volt * 100;

    // char GPS_SAT_N;
    // float ROLL_ANGLE;   // -180 ~ 180 deg, res 0.00549
    // float PITCH_ANGLE;  // -180 ~ 180 deg, res 0.00549
    // float YAW_ANGLE;    // -180 ~ 180 deg, res 0.00549

    // double UGV_LAT;     // lat deg * 10,000,000, res 1cm
    // double UGV_LON;     // lon deg * 10,000,000, res 1cm
    // float UGV_ALT;      // -100 ~ 1000 m, res 0.0168m

    // char GROUND_SPEED;  // m/s * 10, res 0.1m/s
    // float COURSE_HEADING_ANGLE; // -180 ~ 180 deg, res 0.00549

    // char SIMULATION_ONOFF;  // bit7 0:off, 1:on
    // char SYSTEM_STATUS;     // bit7 0:normal 1:error, bit6 0:GMCS ctrl 1:emergency ctrl
    // short SYSTEM_VOLTAGE1;  // 0~655.35V, res 0.01V
    // char SYSTEM_CURRENT1;   // 0~25.5A, res 0.1A
    // short SYSTEM_VOLTAGE2;  // 0~655.35V, res 0.01V
    // char SYSTEM_CURRENT2;   // 0~25.5A, res 0.1A
}

void kimm_mcs_node::GPSCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg){
    UGV_LAT = msg->latitude;
    UGV_LON = msg->longitude;
    UGV_ALT = msg->altitude;

    GPS_SAT_N = msg->status.status;
}

void kimm_mcs_node::GPSHeadingCallback(const geometry_msgs::msg::QuaternionStamped::SharedPtr msg){
    double x,y,z,w;
    x = msg->quaternion.x;
    y = msg->quaternion.y;
    z = msg->quaternion.z;
    w = msg->quaternion.w;

    double temp;
    // quaternion to euler
    temp = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    YAW_ANGLE = -temp + M_PI;
}

void kimm_mcs_node::LPCallback(const std_msgs::msg::ByteMultiArray msg){
    LP1_STATE = msg.data[0];
    LP2_STATE = msg.data[1];
}

void kimm_mcs_node::init(){
    f_emergency = false;
    f_gmcs_connected = false;
    get_parameter("serial_port", port_);
    get_parameter("baud_rate", baud_rate_);
    get_parameter("simulation", f_simulation);


    lat_0 = 34.6109320;
    lon_0 = 127.2078780;
    lat_cur = lat_0;
    lon_cur = lon_0;
    simul_time = 0;
    info_time = this->get_clock()->now().seconds();

    if (!f_simulation) {
        if (!openPort()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port in init()");
        }
    } else {
        RCLCPP_INFO(this->get_logger(), "Simulation mode is on. Serial port will not be opened.");
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<kimm_mcs_node>();
    node->init();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
