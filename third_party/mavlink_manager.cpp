#include "mavlink_manager.hpp"

#include <iostream>
#include <cstring>
#include <cerrno>
#include <cmath>
#include <sched.h>
#include <pthread.h>
#include <time.h>

// ════════════════════════════════════════════════════════════════════
//  Constructor / Destructor
// ════════════════════════════════════════════════════════════════════

MavlinkManager::MavlinkManager(const std::string& device, int baudrate)
    : MavlinkManager(device, baudrate, Config{})
{
}

MavlinkManager::MavlinkManager(const std::string& device, int baudrate,
                               const Config& config)
    : config_(config)
    , serial_(device, baudrate)
{
}

MavlinkManager::~MavlinkManager()
{
    stop();
}

// ════════════════════════════════════════════════════════════════════
//  Start / Stop
// ════════════════════════════════════════════════════════════════════

bool MavlinkManager::start()
{
    if (running_.load(std::memory_order_relaxed))
        return true;

    if (!serial_.open()) {
        return false;
    }

    running_.store(true, std::memory_order_release);

    read_thread_ = std::thread(&MavlinkManager::readLoop, this);

    if (config_.debug) {
        std::cerr << "[MavlinkManager] pornit, citire pe "
                  << "thread dedicat" << std::endl;
    }

    return true;
}

void MavlinkManager::stop()
{
    if (!running_.load(std::memory_order_relaxed))
        return;

    running_.store(false, std::memory_order_release);

    if (read_thread_.joinable()) read_thread_.join();

    serial_.close();

    if (config_.debug) {
        std::cerr << "[MavlinkManager] oprit" << std::endl;
    }
}

// ════════════════════════════════════════════════════════════════════
//  Getters  (lock-free prin SeqLock)
// ════════════════════════════════════════════════════════════════════

MavlinkManager::GlobalPositionData MavlinkManager::getGlobalPosition() const
{
    return global_pos_.load();
}

MavlinkManager::HeartbeatData MavlinkManager::getHeartbeat() const
{
    return heartbeat_.load();
}

MavlinkManager::HomePositionData MavlinkManager::getHomePosition() const
{
    return home_pos_.load();
}

MavlinkManager::OriginPositionData MavlinkManager::getOriginPosition() const
{
    return origin_pos_.load();
}

MavlinkManager::LocalPositionNedData MavlinkManager::getLocalPositionNed() const
{
    return local_pos_ned_.load();
}

// ════════════════════════════════════════════════════════════════════
//  Real-time scheduling
// ════════════════════════════════════════════════════════════════════

void MavlinkManager::setRealtimePriority(int priority)
{
    struct sched_param sp;
    sp.sched_priority = priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        std::cerr << "[RT] setRealtimePriority(" << priority << "): "
                  << strerror(errno) << std::endl;
    }
}

// ════════════════════════════════════════════════════════════════════
//  Helpers
// ════════════════════════════════════════════════════════════════════

uint64_t MavlinkManager::monotonicMicros()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000ULL
         + static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
}

// ════════════════════════════════════════════════════════════════════
//  Read thread — citeste continuu de pe serial, parseaza MAVLink
// ════════════════════════════════════════════════════════════════════

void MavlinkManager::readLoop()
{
    if (config_.read_rt_priority > 0) {
        setRealtimePriority(config_.read_rt_priority);
    }

    mavlink_message_t msg;
    mavlink_status_t  status;
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];

    while (running_.load(std::memory_order_relaxed)) {
        int n = serial_.read(buffer, sizeof(buffer));

        if (n <= 0) {
            continue;
        }

        for (int i = 0; i < n; ++i) {
            if (mavlink_parse_char(MAVLINK_COMM_0, buffer[i], &msg, &status)) {
                processMessage(msg);
            }
        }
    }
}

void MavlinkManager::processMessage(const mavlink_message_t& msg)
{
    switch (msg.msgid) {

    case MAVLINK_MSG_ID_HEARTBEAT: {
        target_sys_id_.store(msg.sysid, std::memory_order_release);
        last_heartbeat_us_.store(monotonicMicros(), std::memory_order_release);

        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(&msg, &hb);

        HeartbeatData data;
        data.type            = hb.type;
        data.autopilot       = hb.autopilot;
        data.base_mode       = hb.base_mode;
        data.custom_mode     = hb.custom_mode;
        data.system_status   = hb.system_status;
        data.mavlink_version = hb.mavlink_version;

        heartbeat_.store(data);

        if (config_.debug) {
            std::cerr << "[RX] HEARTBEAT sys=" << static_cast<int>(msg.sysid)
                      << " type=" << static_cast<int>(hb.type)
                      << " mode=0x" << std::hex << static_cast<int>(hb.base_mode)
                      << std::dec << std::endl;
        }
        break;
    }

    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        mavlink_global_position_int_t gp;
        mavlink_msg_global_position_int_decode(&msg, &gp);

        GlobalPositionData data;
        data.time_boot_ms = gp.time_boot_ms;
        data.lat          = gp.lat;
        data.lon          = gp.lon;
        data.alt          = gp.alt;
        data.relative_alt = gp.relative_alt;
        data.vx           = gp.vx;
        data.vy           = gp.vy;
        data.vz           = gp.vz;
        data.hdg          = gp.hdg;

        global_pos_.store(data);

        if (config_.debug) {
            std::cerr << "[RX] GLOBAL_POSITION_INT lat=" << gp.lat
                      << " lon=" << gp.lon
                      << " alt=" << gp.relative_alt << "mm" << std::endl;
        }
        break;
    }

    case MAVLINK_MSG_ID_HOME_POSITION: {
        mavlink_home_position_t hp;
        mavlink_msg_home_position_decode(&msg, &hp);

        HomePositionData data;
        data.latitude   = hp.latitude;
        data.longitude  = hp.longitude;
        data.altitude   = hp.altitude;
        data.x          = hp.x;
        data.y          = hp.y;
        data.z          = hp.z;
        data.q[0]       = hp.q[0];
        data.q[1]       = hp.q[1];
        data.q[2]       = hp.q[2];
        data.q[3]       = hp.q[3];
        data.approach_x = hp.approach_x;
        data.approach_y = hp.approach_y;
        data.approach_z = hp.approach_z;
        data.time_usec  = hp.time_usec;

        home_pos_.store(data);
        home_set_.store(true, std::memory_order_release);

        if (config_.debug) {
            std::cerr << "[RX] HOME_POSITION lat=" << hp.latitude
                      << " lon=" << hp.longitude
                      << " alt=" << hp.altitude << "mm" << std::endl;
        }
        break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
        mavlink_local_position_ned_t lp;
        mavlink_msg_local_position_ned_decode(&msg, &lp);

        LocalPositionNedData data;
        data.time_boot_ms = lp.time_boot_ms;
        data.x  = lp.x;
        data.y  = lp.y;
        data.z  = lp.z;
        data.vx = lp.vx;
        data.vy = lp.vy;
        data.vz = lp.vz;
        data.rx_us = monotonicMicros();

        local_pos_ned_.store(data);
        last_local_pos_ned_us_.store(data.rx_us, std::memory_order_release);

        if (config_.debug) {
            std::cerr << "[RX] LOCAL_POSITION_NED x=" << lp.x
                      << " y=" << lp.y << " z=" << lp.z
                      << " vx=" << lp.vx << " vy=" << lp.vy
                      << " vz=" << lp.vz << std::endl;
        }
        break;
    }

    case MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN: {
        mavlink_gps_global_origin_t go;
        mavlink_msg_gps_global_origin_decode(&msg, &go);

        OriginPositionData data;
        data.latitude  = go.latitude;
        data.longitude = go.longitude;
        data.altitude  = go.altitude;
        data.time_usec = go.time_usec;

        origin_pos_.store(data);
        origin_set_.store(true, std::memory_order_release);

        if (config_.debug) {
            std::cerr << "[RX] GPS_GLOBAL_ORIGIN lat=" << go.latitude
                      << " lon=" << go.longitude
                      << " alt=" << go.altitude << "mm" << std::endl;
        }
        break;
    }

    default:
        break;
    }
}

// ════════════════════════════════════════════════════════════════════
//  Trimitere mesaje (apelabil din orice thread)
// ════════════════════════════════════════════════════════════════════

bool MavlinkManager::sendVisionPositionEstimate(float x, float y, float z,
                                                float roll, float pitch, float yaw,
                                                const float covariance[21],
                                                uint8_t reset_counter)
{
    // Daca apelantul nu furnizeaza covarianta, trimitem un vector cu
    // primul element NaN — conventia MAVLink pentru "necunoscut".
    float cov[21];
    if (covariance == nullptr) {
        cov[0] = std::nanf("");
        for (int i = 1; i < 21; ++i) cov[i] = 0.0f;
    } else {
        for (int i = 0; i < 21; ++i) cov[i] = covariance[i];
    }

    mavlink_message_t msg;
    mavlink_msg_vision_position_estimate_pack(
        config_.system_id, config_.component_id, &msg,
        monotonicMicros(),
        x, y, z, roll, pitch, yaw,
        cov, reset_counter);

    int written = sendMessage(msg);

    if (config_.debug && written > 0) {
        std::cerr << "[TX] VISION_POSITION_ESTIMATE x=" << x
                  << " y=" << y << " z=" << z
                  << " yaw=" << yaw << "rad" << std::endl;
    }

    return written > 0;
}

bool MavlinkManager::sendSetHomePosition(int32_t latitude_degE7,
                                         int32_t longitude_degE7,
                                         int32_t altitude_mm,
                                         float x, float y, float z,
                                         const float q[4],
                                         float approach_x,
                                         float approach_y,
                                         float approach_z)
{
    uint8_t target = targetSystemId();
    if (target == 0) {
        if (config_.debug) {
            std::cerr << "[TX] SET_HOME_POSITION abandonat: "
                      << "niciun heartbeat primit inca" << std::endl;
        }
        return false;
    }

    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    if (q != nullptr) {
        quat[0] = q[0]; quat[1] = q[1]; quat[2] = q[2]; quat[3] = q[3];
    }

    mavlink_message_t msg;
    mavlink_msg_set_home_position_pack(
        config_.system_id, config_.component_id, &msg,
        target,
        latitude_degE7, longitude_degE7, altitude_mm,
        x, y, z,
        quat,
        approach_x, approach_y, approach_z,
        monotonicMicros());

    int written = sendMessage(msg);

    if (config_.debug && written > 0) {
        std::cerr << "[TX] SET_HOME_POSITION target=" << static_cast<int>(target)
                  << " lat=" << latitude_degE7
                  << " lon=" << longitude_degE7
                  << " alt=" << altitude_mm << "mm" << std::endl;
    }

    return written > 0;
}

bool MavlinkManager::sendSetGpsGlobalOrigin(int32_t latitude_degE7,
                                            int32_t longitude_degE7,
                                            int32_t altitude_mm)
{
    uint8_t target = targetSystemId();
    if (target == 0) {
        if (config_.debug) {
            std::cerr << "[TX] SET_GPS_GLOBAL_ORIGIN abandonat: "
                      << "niciun heartbeat primit inca" << std::endl;
        }
        return false;
    }

    mavlink_message_t msg;
    mavlink_msg_set_gps_global_origin_pack(
        config_.system_id, config_.component_id, &msg,
        target,
        latitude_degE7, longitude_degE7, altitude_mm,
        monotonicMicros());

    int written = sendMessage(msg);

    if (config_.debug && written > 0) {
        std::cerr << "[TX] SET_GPS_GLOBAL_ORIGIN target=" << static_cast<int>(target)
                  << " lat=" << latitude_degE7
                  << " lon=" << longitude_degE7
                  << " alt=" << altitude_mm << "mm" << std::endl;
    }

    return written > 0;
}

bool MavlinkManager::sendRequestMessage(uint32_t message_id)
{
    uint8_t target = targetSystemId();
    if (target == 0) {
        if (config_.debug) {
            std::cerr << "[TX] REQUEST_MESSAGE abandonat: "
                      << "niciun heartbeat primit inca" << std::endl;
        }
        return false;
    }

    mavlink_message_t msg;
    mavlink_msg_command_long_pack(
        config_.system_id, config_.component_id, &msg,
        target, 0,
        MAV_CMD_REQUEST_MESSAGE, 0,
        static_cast<float>(message_id),
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    int written = sendMessage(msg);

    if (config_.debug && written > 0) {
        std::cerr << "[TX] REQUEST_MESSAGE id=" << message_id
                  << " target=" << static_cast<int>(target) << std::endl;
    }

    return written > 0;
}

bool MavlinkManager::sendSetMessageInterval(uint32_t message_id,
                                            int32_t interval_us)
{
    uint8_t target = targetSystemId();
    if (target == 0) {
        if (config_.debug) {
            std::cerr << "[TX] SET_MESSAGE_INTERVAL abandonat: "
                      << "niciun heartbeat primit inca" << std::endl;
        }
        return false;
    }

    mavlink_message_t msg;
    mavlink_msg_command_long_pack(
        config_.system_id, config_.component_id, &msg,
        target, 0,
        MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        static_cast<float>(message_id),
        static_cast<float>(interval_us),
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    int written = sendMessage(msg);

    if (config_.debug && written > 0) {
        std::cerr << "[TX] SET_MESSAGE_INTERVAL id=" << message_id
                  << " interval=" << interval_us << "us"
                  << " target=" << static_cast<int>(target) << std::endl;
    }

    return written > 0;
}

// ════════════════════════════════════════════════════════════════════
//  Trimitere efectiva pe serial — protejata de mutex pentru ca
//  sendVisionPositionEstimate / sendSet... pot fi apelate din orice
//  thread, eventual concurent.
// ════════════════════════════════════════════════════════════════════

int MavlinkManager::sendMessage(const mavlink_message_t& msg)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    int len = mavlink_msg_to_send_buffer(buffer, &msg);

    int written;
    {
        std::lock_guard<std::mutex> lock(send_mutex_);
        written = serial_.write(buffer, static_cast<size_t>(len));
    }

    if (written < 0 && config_.debug) {
        std::cerr << "[TX] eroare sendMessage: " << strerror(errno) << std::endl;
    }

    return written;
}
