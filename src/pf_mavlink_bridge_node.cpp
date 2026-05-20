// pf_mavlink_bridge — subscribes to particle_filter_loc_cpp topics and emits
// MAVLink VISION_POSITION_ESTIMATE (#102) + SET_GPS_GLOBAL_ORIGIN (#48) to a
// flight controller over UART.
//
// Self-contained: all MAVLink + serial code is vendored under third_party/.
//
// Frame conventions:
//   - PF publishes nav_msgs/Odometry in REP-103 ENU (x=east, y=north, z=up,
//     yaw measured CCW from East).
//   - MAVLink VPE expects vehicle local NED (x=north, y=east, z=down, yaw
//     measured CW from North).
//   - Conversion: x_ned = pos.y, y_ned = pos.x, z_ned = -pos.z;
//                 yaw_ned = pi/2 - yaw_enu (== drone compass heading in rad).
//
// Robustness: SerialPort/MavlinkManager handle their own UART lifecycle. If
// the bridge can't open the UART at startup, it logs a fatal and exits — the
// PF process is unaffected (separate node).

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "mavlink_manager.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

double yaw_enu_from_quat(double qx, double qy, double qz, double qw) {
    // Yaw about ENU +Z (up), ROS REP-103 convention.
    return std::atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz));
}

double wrap_pi(double a) {
    while (a >  kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

}  // namespace

class PfMavlinkBridge : public rclcpp::Node {
public:
    PfMavlinkBridge()
        : Node("pf_mavlink_bridge")
    {
        // ── Parameters ──────────────────────────────────────────────
        device_      = declare_parameter<std::string>("device", "/dev/ttyUSB0");
        baudrate_    = declare_parameter<int>("baudrate", 230400);
        sysid_       = declare_parameter<int>("sysid", 1);
        compid_      = declare_parameter<int>("compid", 197);
        debug_       = declare_parameter<bool>("debug", false);
        send_home_   = declare_parameter<bool>("send_home", true);

        // FC LOCAL_POSITION_NED stream rate (Hz). 0 or negative disables.
        fc_local_position_hz_ = declare_parameter<double>("fc_local_position_hz", 5.0);
        fc_local_position_interval_us_ = (fc_local_position_hz_ > 0.0)
            ? static_cast<int32_t>(std::round(1.0e6 / fc_local_position_hz_))
            : -1;

        // Frame rotation (degrees, CCW about +Z_up) applied to the PF position
        // before ENU→NED conversion. Compensates for a PF internal frame that
        // is rotated relative to true ENU (e.g. ov_srvins motion-model offset
        // not absorbed by sat matching). Yaw is left untouched: in the field
        // we observed VISP.Y already matched FC compass, so only position
        // needed correcting.
        frame_rotation_deg_ = declare_parameter<double>("frame_rotation_deg", 0.0);
        const double th = frame_rotation_deg_ * kPi / 180.0;
        rot_cos_ = std::cos(th);
        rot_sin_ = std::sin(th);

        // ── MavlinkManager (vendored) ──────────────────────────────
        MavlinkManager::Config mcfg;
        mcfg.system_id    = static_cast<uint8_t>(sysid_);
        mcfg.component_id = static_cast<uint8_t>(compid_);
        mcfg.debug        = debug_;
        mav_ = std::make_unique<MavlinkManager>(device_, baudrate_, mcfg);

        if (!mav_->start()) {
            RCLCPP_FATAL(get_logger(),
                "MavlinkManager failed to open %s @ %d. Exiting.",
                device_.c_str(), baudrate_);
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(get_logger(),
            "MAVLink bridge up: device=%s baud=%d sysid=%d compid=%d "
            "frame_rotation=%.2f deg",
            device_.c_str(), baudrate_, sysid_, compid_, frame_rotation_deg_);

        // ── Subscribers ────────────────────────────────────────────
        // Latched origin / reset_counter (transient_local matches PF publisher).
        rclcpp::QoS latched(rclcpp::KeepLast(1));
        latched.transient_local().reliable();

        sub_origin_ = create_subscription<sensor_msgs::msg::NavSatFix>(
            "/pf_geo_loc/origin", latched,
            std::bind(&PfMavlinkBridge::on_origin, this, std::placeholders::_1));

        sub_reset_ = create_subscription<std_msgs::msg::UInt8>(
            "/pf_geo_loc/reset_counter", latched,
            std::bind(&PfMavlinkBridge::on_reset_counter, this, std::placeholders::_1));

        // Odometry stream — best-effort (matches PF publisher).
        rclcpp::QoS odom_qos(10);
        odom_qos.best_effort();
        sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
            "/pf_geo_loc/odom_local", odom_qos,
            std::bind(&PfMavlinkBridge::on_odom, this, std::placeholders::_1));

        // ── Bridge status publisher ────────────────────────────────
        // Surface what the watchdog already knows so the preflight UI can show
        // FC heartbeat liveness, origin handshake, and VPE counters without
        // shelling into journalctl.
        pub_status_ = create_publisher<std_msgs::msg::String>(
            "/pf_geo_loc/bridge_status", 10);

        // ── FC LOCAL_POSITION_NED republisher ──────────────────────
        // Raw NED — values are exactly what the FC reports (north, east, down).
        pub_fc_local_pos_ = create_publisher<geometry_msgs::msg::PointStamped>(
            "/pf_geo_loc/fc_local_position", rclcpp::SensorDataQoS());

        // Poll the lock-free snapshot at 20 Hz; publish whenever a fresher
        // sample than the last one has arrived from the read thread.
        fc_local_pos_timer_ = create_wall_timer(std::chrono::milliseconds(50),
            std::bind(&PfMavlinkBridge::publish_fc_local_pos, this));

        // ── Stats timer ────────────────────────────────────────────
        stats_timer_ = create_wall_timer(std::chrono::seconds(5),
            std::bind(&PfMavlinkBridge::print_stats, this));

        // ── Watchdog timer (1 Hz) ──────────────────────────────────
        // Detects:
        //   • heartbeat liveness    (FC silent for >2 s)
        //   • FC reboot             (system_status returning to BOOT/CALIBRATING)
        //   • origin lost on FC     (resends cached origin until echo confirms)
        watchdog_timer_ = create_wall_timer(std::chrono::seconds(1),
            std::bind(&PfMavlinkBridge::watchdog_tick, this));
    }

    ~PfMavlinkBridge() override {
        if (mav_) mav_->stop();
    }

private:
    // Handler: latched origin → SET_GPS_GLOBAL_ORIGIN (#48). May fire repeatedly
    // on re-init; sysid is only learned after a HEARTBEAT, so retry is built
    // into MavlinkManager (returns false until target_sysid is known).
    void on_origin(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
        int32_t lat_e7 = static_cast<int32_t>(std::round(msg->latitude  * 1e7));
        int32_t lon_e7 = static_cast<int32_t>(std::round(msg->longitude * 1e7));
        int32_t alt_mm = static_cast<int32_t>(std::round(msg->altitude  * 1000.0));

        if (lat_e7 == last_origin_lat_e7_ && lon_e7 == last_origin_lon_e7_) {
            // Same origin — could be the latched message arriving on
            // (re)subscribe. Don't spam the FC.
            return;
        }
        last_origin_lat_e7_ = lat_e7;
        last_origin_lon_e7_ = lon_e7;

        bool ok = mav_->sendSetGpsGlobalOrigin(lat_e7, lon_e7, alt_mm);
        if (ok) {
            origin_pushed_.store(true, std::memory_order_release);
            // Cache for resend after FC reboot.
            cached_origin_lat_e7_ = lat_e7;
            cached_origin_lon_e7_ = lon_e7;
            cached_origin_alt_mm_ = alt_mm;
            have_cached_origin_ = true;
            RCLCPP_INFO(get_logger(),
                "→ SET_GPS_GLOBAL_ORIGIN sent: lat=%.7f lon=%.7f alt=%.1fm "
                "(dropped %lu pre-origin odom frames)",
                msg->latitude, msg->longitude, msg->altitude,
                static_cast<unsigned long>(pre_origin_dropped_));

            if (send_home_) {
                bool home_ok = mav_->sendSetHomePosition(lat_e7, lon_e7, alt_mm);
                if (home_ok) {
                    RCLCPP_INFO(get_logger(),
                        "→ SET_HOME_POSITION sent: lat=%.7f lon=%.7f alt=%.1fm",
                        msg->latitude, msg->longitude, msg->altitude);
                } else {
                    RCLCPP_WARN(get_logger(),
                        "SET_HOME_POSITION deferred (no HEARTBEAT yet); watchdog will retry");
                }
            }
        } else {
            RCLCPP_WARN(get_logger(),
                "SET_GPS_GLOBAL_ORIGIN deferred (no HEARTBEAT from FC yet); "
                "will retry when next origin update arrives");
            // Reset cache so the next on_origin call retries even if same value.
            last_origin_lat_e7_ = 0;
            last_origin_lon_e7_ = 0;
        }
    }

    void on_reset_counter(const std_msgs::msg::UInt8::ConstSharedPtr msg) {
        reset_counter_.store(msg->data, std::memory_order_release);
        RCLCPP_INFO(get_logger(), "reset_counter ← %u", static_cast<unsigned>(msg->data));
    }

    void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        // Gate: don't forward VPE until origin has been pushed to the FC.
        // Otherwise AP silently rejects every frame (no EKF origin yet).
        if (!origin_pushed_.load(std::memory_order_acquire)) {
            ++pre_origin_dropped_;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "odom dropped: origin not yet pushed to FC (waiting on /pf_geo_loc/origin)");
            return;
        }

        // PF publishes takeoff-relative ENU. Combined transform:
        //   1) rotate (x,y) by frame_rotation_deg (CCW about +Z_up)
        //   2) ENU→NED axis swap (n=y_enu, e=x_enu, d=-z_enu)
        // Folded into one step:
        const double px = msg->pose.pose.position.x;
        const double py = msg->pose.pose.position.y;
        const float x_ned = static_cast<float>( rot_sin_ * px + rot_cos_ * py);   // north
        const float y_ned = static_cast<float>( rot_cos_ * px - rot_sin_ * py);   // east
        const float z_ned = static_cast<float>(-msg->pose.pose.position.z);       // down

        // Yaw: ENU yaw → NED yaw = pi/2 - ENU yaw, then wrap to (-pi, pi].
        const auto& q = msg->pose.pose.orientation;
        const double yaw_enu = yaw_enu_from_quat(q.x, q.y, q.z, q.w);
        const float yaw_ned = static_cast<float>(wrap_pi(kPi * 0.5 - yaw_enu));

        // Covariance: ROS pose.covariance is row-major 6×6 [x y z roll pitch yaw]
        // in ENU; MAVLink VPE wants 21-element upper triangle in NED of the
        // same 6-vector. PF only fills the diagonal in ENU (var_x_pf, var_y_pf,
        // var_yaw). We rotate-then-swap the 2D position block into NED; z and
        // roll/pitch are not measured by PF and stay 0. cov[1]=cov(x_ned,y_ned)
        // becomes nonzero when frame_rotation_deg is not a multiple of 90°.
        float cov[21];
        for (int i = 0; i < 21; ++i) cov[i] = 0.0f;
        const double vx = msg->pose.covariance[0];
        const double vy = msg->pose.covariance[7];
        const double c2 = rot_cos_ * rot_cos_;
        const double s2 = rot_sin_ * rot_sin_;
        const double cs = rot_cos_ * rot_sin_;
        cov[0] = static_cast<float>(s2 * vx + c2 * vy);   // var x_ned (north)
        cov[6] = static_cast<float>(c2 * vx + s2 * vy);   // var y_ned (east)
        cov[1] = static_cast<float>(cs * (vx - vy));      // cov(x_ned, y_ned), 0 at θ∈{0,±90,180}
        cov[11] = 0.0f;   // z: not measured — send 0 (FC ignores per-axis when it has its own source)
        cov[15] = 0.0f;   // roll
        cov[18] = 0.0f;   // pitch
        cov[20] = static_cast<float>(msg->pose.covariance[35]);  // var yaw

        const uint8_t rc = reset_counter_.load(std::memory_order_acquire);
        const float roll  = 0.0f;   // PF doesn't track roll/pitch — let FC use IMU
        const float pitch = 0.0f;

        bool ok = mav_->sendVisionPositionEstimate(
            x_ned, y_ned, z_ned, roll, pitch, yaw_ned, cov, rc);

        if (ok) {
            ++sent_;
        } else {
            ++dropped_;
        }
    }

    void watchdog_tick() {
        constexpr uint64_t HB_TIMEOUT_US = 2'000'000;       // 2 s
        constexpr uint8_t  MAV_STATE_BOOT        = 0;
        constexpr uint8_t  MAV_STATE_CALIBRATING = 1;

        const uint64_t hb_us  = mav_->lastHeartbeatUs();
        const uint64_t now_us = MavlinkManager::nowMicros();

        // ── Heartbeat watchdog ──
        bool hb_alive_now = (hb_us != 0) && (now_us - hb_us < HB_TIMEOUT_US);
        if (hb_alive_now != hb_alive_) {
            hb_alive_ = hb_alive_now;
            if (hb_alive_) {
                RCLCPP_INFO(get_logger(), "FC HEARTBEAT alive (sysid learned).");
            } else {
                RCLCPP_WARN(get_logger(),
                    "FC HEARTBEAT lost (no message in %.1f s) — UART or FC issue.",
                    (now_us - hb_us) / 1.0e6);
                hb_was_lost_ = true;   // arm reboot detector
            }
        }
        if (hb_us == 0) return;  // never heard from FC yet — nothing else to do

        // ── FC reboot detection ──
        // Status flicker alone is unreliable: ArduPilot can momentarily report
        // CRITICAL → UNINIT → ACTIVE without restarting. A real reboot
        // *interrupts the HEARTBEAT stream* for several seconds, then resumes
        // with system_status=BOOT/CALIBRATING. Require both signals.
        const uint8_t status = mav_->getHeartbeat().system_status;
        if (hb_was_lost_ && hb_alive_ &&
            (status == MAV_STATE_BOOT || status == MAV_STATE_CALIBRATING))
        {
            RCLCPP_WARN(get_logger(),
                "FC REBOOT detected (HB recovered, system_status=%u). "
                "Forcing origin re-push.",
                static_cast<unsigned>(status));
            origin_pushed_.store(false, std::memory_order_release);
            mav_->clearOriginSet();
            stream_requested_ = false;   // FC forgot our stream request — re-ask
            hb_was_lost_ = false;
        } else if (hb_alive_ &&
                   status != MAV_STATE_BOOT &&
                   status != MAV_STATE_CALIBRATING) {
            // Once FC settles back into a normal state, disarm the detector
            // so a later flicker without a real HB gap is ignored.
            hb_was_lost_ = false;
        }
        last_system_status_ = status;

        // ── Verify FC-echoed values match what we requested ──
        // The FC may already have an origin/home set (from a prior session,
        // GPS lock, or another GCS). isOriginSet/isHomeSet flip true on any
        // GPS_GLOBAL_ORIGIN/HOME_POSITION receipt, so cross-check the lat/lon/alt
        // against our QR-locked target and force a re-push if they disagree.
        constexpr int32_t kLatLonTolE7 = 10;        // ~1 mm at the equator
        constexpr int32_t kAltTolMm    = 100;       // 10 cm
        if (have_cached_origin_ && mav_->isOriginSet()) {
            const auto op = mav_->getOriginPosition();
            if (std::abs(op.latitude  - cached_origin_lat_e7_) > kLatLonTolE7 ||
                std::abs(op.longitude - cached_origin_lon_e7_) > kLatLonTolE7 ||
                std::abs(op.altitude  - cached_origin_alt_mm_) > kAltTolMm) {
                RCLCPP_WARN(get_logger(),
                    "FC origin mismatch: got lat=%.7f lon=%.7f alt=%.2fm, "
                    "expected lat=%.7f lon=%.7f alt=%.2fm — clearing & resending.",
                    op.latitude  / 1e7, op.longitude / 1e7, op.altitude / 1000.0,
                    cached_origin_lat_e7_ / 1e7, cached_origin_lon_e7_ / 1e7,
                    cached_origin_alt_mm_ / 1000.0);
                mav_->clearOriginSet();
                origin_pushed_.store(false, std::memory_order_release);
            }
        }
        if (send_home_ && have_cached_origin_ && mav_->isHomeSet()) {
            const auto hp = mav_->getHomePosition();
            if (std::abs(hp.latitude  - cached_origin_lat_e7_) > kLatLonTolE7 ||
                std::abs(hp.longitude - cached_origin_lon_e7_) > kLatLonTolE7 ||
                std::abs(hp.altitude  - cached_origin_alt_mm_) > kAltTolMm) {
                RCLCPP_WARN(get_logger(),
                    "FC home mismatch: got lat=%.7f lon=%.7f alt=%.2fm, "
                    "expected lat=%.7f lon=%.7f alt=%.2fm — clearing & resending.",
                    hp.latitude  / 1e7, hp.longitude / 1e7, hp.altitude / 1000.0,
                    cached_origin_lat_e7_ / 1e7, cached_origin_lon_e7_ / 1e7,
                    cached_origin_alt_mm_ / 1000.0);
                mav_->clearHomeSet();
            }
        }

        // ── Origin resend until FC echoes GPS_GLOBAL_ORIGIN back ──
        // (covers reboot recovery and "we sent, FC missed it" cases.) After
        // resending, ask the FC to emit #49 so we can verify on the next tick
        // even if it doesn't auto-broadcast.
        if (have_cached_origin_ && !mav_->isOriginSet()) {
            bool ok = mav_->sendSetGpsGlobalOrigin(
                cached_origin_lat_e7_, cached_origin_lon_e7_, cached_origin_alt_mm_);
            if (ok) {
                origin_pushed_.store(true, std::memory_order_release);
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Resent SET_GPS_GLOBAL_ORIGIN (FC has not echoed yet).");
            }
            mav_->sendRequestMessage(MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN);
        }

        // ── Home resend until FC echoes HOME_POSITION back ──
        if (send_home_ && have_cached_origin_ && !mav_->isHomeSet()) {
            bool ok = mav_->sendSetHomePosition(
                cached_origin_lat_e7_, cached_origin_lon_e7_, cached_origin_alt_mm_);
            if (ok) {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Resent SET_HOME_POSITION (FC has not echoed yet).");
            }
            mav_->sendRequestMessage(MAVLINK_MSG_ID_HOME_POSITION);
        }

        // ── Request LOCAL_POSITION_NED stream from FC ──
        // FC won't broadcast #32 unless asked. Defer until HB is alive (target
        // sysid known); re-issue after reboot detection clears the flag above.
        if (hb_alive_ && !stream_requested_) {
            if (mav_->sendSetMessageInterval(MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                                             fc_local_position_interval_us_)) {
                stream_requested_ = true;
                RCLCPP_INFO(get_logger(),
                    "→ SET_MESSAGE_INTERVAL: LOCAL_POSITION_NED @ %.1f Hz (%d us)",
                    fc_local_position_hz_, fc_local_position_interval_us_);
            }
        }

        publish_status();
    }

    void publish_fc_local_pos() {
        const uint64_t rx_us = mav_->lastLocalPositionNedUs();
        if (rx_us == 0 || rx_us == last_fc_local_pos_rx_us_) return;
        last_fc_local_pos_rx_us_ = rx_us;

        const auto d = mav_->getLocalPositionNed();
        geometry_msgs::msg::PointStamped msg;
        msg.header.stamp = now();
        msg.header.frame_id = "fc_local_ned";
        msg.point.x = d.x;   // north
        msg.point.y = d.y;   // east
        msg.point.z = d.z;   // down
        pub_fc_local_pos_->publish(msg);
        ++fc_local_pos_published_;
    }

    void publish_status() {
        const uint64_t hb_us  = mav_->lastHeartbeatUs();
        const uint64_t now_us = MavlinkManager::nowMicros();
        const double secs_since_hb = (hb_us == 0)
            ? -1.0
            : static_cast<double>(now_us - hb_us) * 1e-6;

        std::ostringstream os;
        os.setf(std::ios::fixed);
        auto bool_str = [](bool b) { return b ? "true" : "false"; };

        os << "{";
        os << "\"fc_heartbeat_alive\":" << bool_str(hb_alive_) << ",";
        os.precision(2);
        os << "\"seconds_since_heartbeat\":" << secs_since_hb << ",";
        os << "\"fc_system_status\":" << static_cast<unsigned>(last_system_status_) << ",";
        os << "\"origin_pushed\":"     << bool_str(origin_pushed_.load(std::memory_order_acquire)) << ",";
        os << "\"origin_acked_by_fc\":"<< bool_str(mav_->isOriginSet()) << ",";
        os << "\"home_acked_by_fc\":"  << bool_str(mav_->isHomeSet()) << ",";
        // FC-reported origin/home (from #49/#242). null until first echo.
        if (mav_->isOriginSet()) {
            const auto op = mav_->getOriginPosition();
            os.precision(7);
            os << "\"fc_origin_lat\":" << (op.latitude  / 1e7) << ",";
            os << "\"fc_origin_lon\":" << (op.longitude / 1e7) << ",";
            os.precision(2);
            os << "\"fc_origin_alt_m\":" << (op.altitude / 1000.0) << ",";
        } else {
            os << "\"fc_origin_lat\":null,\"fc_origin_lon\":null,\"fc_origin_alt_m\":null,";
        }
        if (mav_->isHomeSet()) {
            const auto hp = mav_->getHomePosition();
            os.precision(7);
            os << "\"fc_home_lat\":" << (hp.latitude  / 1e7) << ",";
            os << "\"fc_home_lon\":" << (hp.longitude / 1e7) << ",";
            os.precision(2);
            os << "\"fc_home_alt_m\":" << (hp.altitude / 1000.0) << ",";
        } else {
            os << "\"fc_home_lat\":null,\"fc_home_lon\":null,\"fc_home_alt_m\":null,";
        }
        os << "\"vpe_sent\":"              << static_cast<unsigned long long>(sent_) << ",";
        os << "\"vpe_dropped\":"           << static_cast<unsigned long long>(dropped_) << ",";
        os << "\"fc_local_pos_published\":"<< static_cast<unsigned long long>(fc_local_pos_published_) << ",";
        os << "\"pre_origin_dropped\":"<< static_cast<unsigned long long>(pre_origin_dropped_) << ",";
        if (have_cached_origin_) {
            os.precision(7);
            os << "\"origin_lat\":" << (cached_origin_lat_e7_ / 1e7) << ",";
            os << "\"origin_lon\":" << (cached_origin_lon_e7_ / 1e7) << ",";
            os.precision(2);
            os << "\"origin_alt_m\":" << (cached_origin_alt_mm_ / 1000.0);
        } else {
            os << "\"origin_lat\":null,\"origin_lon\":null,\"origin_alt_m\":null";
        }
        os << "}";

        std_msgs::msg::String msg;
        msg.data = os.str();
        pub_status_->publish(msg);
    }

    void print_stats() {
        RCLCPP_INFO(get_logger(),
            "stats: VPE sent=%lu dropped=%lu | origin_set(FC echo)=%d | rc=%u",
            static_cast<unsigned long>(sent_),
            static_cast<unsigned long>(dropped_),
            mav_->isOriginSet() ? 1 : 0,
            static_cast<unsigned>(reset_counter_.load(std::memory_order_acquire)));
    }

    // ── State ──────────────────────────────────────────────────────
    std::string device_;
    int baudrate_ = 0;
    int sysid_ = 1, compid_ = 197;
    bool debug_ = false;
    bool send_home_ = true;
    double frame_rotation_deg_ = 0.0;
    double rot_cos_ = 1.0, rot_sin_ = 0.0;
    double fc_local_position_hz_ = 5.0;
    int32_t fc_local_position_interval_us_ = 200000;

    std::unique_ptr<MavlinkManager> mav_;

    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_origin_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr        sub_reset_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr     sub_odom_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr          pub_status_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_fc_local_pos_;

    std::atomic<uint8_t> reset_counter_{0};
    std::atomic<bool>    origin_pushed_{false};
    uint64_t             pre_origin_dropped_ = 0;
    int32_t              last_origin_lat_e7_ = 0;
    int32_t              last_origin_lon_e7_ = 0;

    rclcpp::TimerBase::SharedPtr stats_timer_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    rclcpp::TimerBase::SharedPtr fc_local_pos_timer_;
    uint64_t sent_ = 0, dropped_ = 0;
    uint64_t fc_local_pos_published_ = 0;
    uint64_t last_fc_local_pos_rx_us_ = 0;
    bool     stream_requested_ = false;

    // Watchdog state
    bool    hb_alive_           = false;
    bool    hb_was_lost_        = false;        // armed by HB-loss; cleared once FC stable again
    uint8_t last_system_status_ = 255;          // sentinel = no observation yet
    bool    have_cached_origin_ = false;
    int32_t cached_origin_lat_e7_ = 0;
    int32_t cached_origin_lon_e7_ = 0;
    int32_t cached_origin_alt_mm_ = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PfMavlinkBridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
