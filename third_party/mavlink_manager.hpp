#pragma once

#include "serial_port.hpp"
#include "seqlock.hpp"

#include <common/mavlink.h>

#include <thread>
#include <atomic>
#include <mutex>
#include <cstdint>
#include <string>

class MavlinkManager {
public:
    // ── Configurare ────────────────────────────────────────────────
    struct Config {
        uint8_t system_id     = 1;
        uint8_t component_id  = 197;   // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
        int read_rt_priority  = 0;     // 0 = fara SCHED_FIFO
        bool debug            = false; // mesaje de debug pe stderr
    };

    // ── Date primite de la flight controller ────────────────────────

    // GLOBAL_POSITION_INT (#33)
    struct GlobalPositionData {
        uint32_t time_boot_ms = 0;
        int32_t  lat          = 0;     // [degE7]
        int32_t  lon          = 0;     // [degE7]
        int32_t  alt          = 0;     // [mm] AMSL
        int32_t  relative_alt = 0;     // [mm] above ground
        int16_t  vx           = 0;     // [cm/s] NED
        int16_t  vy           = 0;
        int16_t  vz           = 0;
        uint16_t hdg          = 0;     // [cdeg]
    };

    // HEARTBEAT (#0)
    struct HeartbeatData {
        uint32_t custom_mode     = 0;
        uint8_t  type            = 0;
        uint8_t  autopilot       = 0;
        uint8_t  base_mode       = 0;
        uint8_t  system_status   = 0;
        uint8_t  mavlink_version = 0;
    };

    // HOME_POSITION (#242) — pozitia "home" raportata de FC
    struct HomePositionData {
        int32_t  latitude    = 0;          // [degE7]
        int32_t  longitude   = 0;          // [degE7]
        int32_t  altitude    = 0;          // [mm] AMSL
        float    x           = 0.0f;       // [m] NED, relativ la origin
        float    y           = 0.0f;       // [m]
        float    z           = 0.0f;       // [m]
        float    q[4]        = {1, 0, 0, 0}; // quaternion w,x,y,z
        float    approach_x  = 0.0f;       // [m]
        float    approach_y  = 0.0f;       // [m]
        float    approach_z  = 0.0f;       // [m]
        uint64_t time_usec   = 0;          // timestamp
    };

    // GPS_GLOBAL_ORIGIN (#49) — originea sistemului de coordonate locale (LLA)
    struct OriginPositionData {
        int32_t  latitude  = 0;            // [degE7]
        int32_t  longitude = 0;            // [degE7]
        int32_t  altitude  = 0;            // [mm] AMSL
        uint64_t time_usec = 0;            // timestamp
    };

    // LOCAL_POSITION_NED (#32) — pozitia/viteza vehiculului in cadrul local NED
    struct LocalPositionNedData {
        uint32_t time_boot_ms = 0;
        float    x  = 0.0f;   // [m] North
        float    y  = 0.0f;   // [m] East
        float    z  = 0.0f;   // [m] Down
        float    vx = 0.0f;   // [m/s] North
        float    vy = 0.0f;   // [m/s] East
        float    vz = 0.0f;   // [m/s] Down
        uint64_t rx_us = 0;   // CLOCK_MONOTONIC when received
    };

    MavlinkManager(const std::string& device, int baudrate,
                   const Config& config);
    MavlinkManager(const std::string& device, int baudrate);
    ~MavlinkManager();

    MavlinkManager(const MavlinkManager&) = delete;
    MavlinkManager& operator=(const MavlinkManager&) = delete;

    bool start();
    void stop();

    // ── Citire date primite (lock-free, snapshot al ultimului mesaj) ─
    GlobalPositionData   getGlobalPosition()   const;
    HeartbeatData        getHeartbeat()        const;
    HomePositionData     getHomePosition()     const;
    OriginPositionData   getOriginPosition()   const;
    LocalPositionNedData getLocalPositionNed() const;

    // CLOCK_MONOTONIC microseconds at last received LOCAL_POSITION_NED, 0 if none.
    uint64_t lastLocalPositionNedUs() const {
        return last_local_pos_ned_us_.load(std::memory_order_acquire);
    }

    // True dupa ce FC-ul a confirmat home / origin printr-un mesaj
    // HOME_POSITION (#242) respectiv GPS_GLOBAL_ORIGIN (#49).
    bool isHomeSet()   const { return home_set_.load(std::memory_order_acquire); }
    bool isOriginSet() const { return origin_set_.load(std::memory_order_acquire); }

    // Microseconds (CLOCK_MONOTONIC) of the last received HEARTBEAT, or 0 if
    // none yet. Compare against nowMicros() for "seconds since last HB".
    uint64_t lastHeartbeatUs() const {
        return last_heartbeat_us_.load(std::memory_order_acquire);
    }

    // Public wrapper around the static monotonic clock helper.
    static uint64_t nowMicros() { return monotonicMicros(); }

    // Manually mark the FC's origin as no longer set (e.g. on detected reboot)
    // so the next sendSetGpsGlobalOrigin retries from scratch and isOriginSet()
    // returns false until the FC echoes GPS_GLOBAL_ORIGIN again.
    void clearOriginSet() {
        origin_set_.store(false, std::memory_order_release);
    }
    void clearHomeSet() {
        home_set_.store(false, std::memory_order_release);
    }

    // ════════════════════════════════════════════════════════════════
    //  Trimitere mesaje catre flight controller (thread-safe)
    // ════════════════════════════════════════════════════════════════

    /**
     * Trimite VISION_POSITION_ESTIMATE (#102) — estimare a pozitiei si
     * orientarii vehiculului produsa de un sistem extern (VIO, mocap, etc.).
     *
     * EKF-ul de pe flight controller fuzioneaza acest mesaj ca masuratoare
     * de pozitie absoluta in cadrul local NED al vehiculului. Pentru ca FC-ul
     * sa accepte fuziunea, originea cadrului local trebuie sa fie deja stabilita
     * (vezi sendSetGpsGlobalOrigin) si parametrii EKF2_AID_MASK / EKF2_HGT_REF
     * trebuie configurati pentru vision pe PX4.
     *
     * Frecventa recomandata: 10–50 Hz. Apelantul este responsabil de
     * cadenta — clasa nu mai contine un thread de trimitere periodica.
     *
     * Cadru de coordonate: cadru local NED (X = Nord, Y = Est, Z = Jos),
     * unghiurile in radiani urmand conventia roll-pitch-yaw (Tait–Bryan,
     * ordinea ZYX intrinseca, yaw masurat de la Nord catre Est).
     *
     * Timestamp-ul (campul `usec` din mesaj) este generat intern din
     * CLOCK_MONOTONIC, in microsecunde.
     *
     * @param x              Pozitie Nord [m]
     * @param y              Pozitie Est  [m]
     * @param z              Pozitie Jos  [m]   (negativ = sus fata de origin)
     * @param roll           Roll  [rad]
     * @param pitch          Pitch [rad]
     * @param yaw            Yaw   [rad], wrap-uit in (-pi, pi]
     * @param covariance     Pointer la 21 de float reprezentand triunghiul
     *                       superior (row-major) al matricei 6x6 de covarianta
     *                       a estimarii (ordinea variabilelor: x, y, z, roll,
     *                       pitch, yaw). nullptr => primul element NaN, ceea
     *                       ce semnaleaza FC-ului sa foloseasca covarianta
     *                       implicita din parametrii EKF.
     * @param reset_counter  Contor incrementat de fiecare data cand sursa
     *                       externa isi reseteaza estimarea (jump-uri de
     *                       pozitie/yaw). FC-ul foloseste schimbarea acestui
     *                       contor pentru a re-initializa fuziunea fara
     *                       a interpreta saltul ca outlier.
     *
     * @return true daca scrierea pe serial a reusit, false altfel.
     */
    bool sendVisionPositionEstimate(float x, float y, float z,
                                    float roll, float pitch, float yaw,
                                    const float covariance[21] = nullptr,
                                    uint8_t reset_counter = 0);

    /**
     * Trimite SET_HOME_POSITION (#243) — cere FC-ului sa-si fixeze
     * pozitia "home" la coordonatele furnizate. "Home" este punctul
     * de referinta folosit pentru Return-To-Launch si pentru raportarea
     * altitudinii relative; este distinct de originea cadrului local
     * (vezi sendSetGpsGlobalOrigin).
     *
     * Confirmarea sosirii setarii poate fi observata prin primirea
     * unui mesaj HOME_POSITION (#242) de la FC — vezi getHomePosition()
     * si isHomeSet(). Daca dupa cateva sute de ms isHomeSet() ramane
     * false, retrimiteti mesajul.
     *
     * `target_system` este preluat automat din ultimul HEARTBEAT primit;
     * pana la primirea unui heartbeat valid, mesajul nu este trimis si
     * functia returneaza false.
     *
     * @param latitude_degE7   Latitudine [degE7]
     * @param longitude_degE7  Longitudine [degE7]
     * @param altitude_mm      Altitudine AMSL [mm]
     * @param x,y,z            Pozitia "home" in cadrul local NED relativ
     *                         la origin [m]. Implicit (0,0,0).
     * @param q                Quaternion (w,x,y,z) reprezentand orientarea
     *                         normalei suprafetei de aterizare in cadrul
     *                         local. nullptr => identitate (1,0,0,0).
     * @param approach_x,y,z   Vector de apropiere pentru aterizare,
     *                         in cadrul local NED [m]. Implicit (0,0,0).
     *
     * @return true daca s-a putut trimite, false daca target_system
     *         inca nu a fost invatat dintr-un heartbeat sau scrierea
     *         pe serial a esuat.
     */
    bool sendSetHomePosition(int32_t latitude_degE7,
                             int32_t longitude_degE7,
                             int32_t altitude_mm,
                             float x = 0.0f, float y = 0.0f, float z = 0.0f,
                             const float q[4] = nullptr,
                             float approach_x = 0.0f,
                             float approach_y = 0.0f,
                             float approach_z = 0.0f);

    /**
     * Trimite SET_GPS_GLOBAL_ORIGIN (#48) — cere FC-ului sa-si fixeze
     * originea cadrului local NED la coordonatele LLA furnizate.
     *
     * Acest mesaj este preconditia uzuala pentru fuziunea unei surse
     * de pozitie locale (vision / mocap) atunci cand vehiculul nu are
     * GPS: fara o origine globala, FC-ul nu poate raporta pozitia in
     * latitudine/longitudine si nu accepta VISION_POSITION_ESTIMATE.
     *
     * Confirmarea sosirii setarii poate fi observata prin primirea
     * unui mesaj GPS_GLOBAL_ORIGIN (#49) de la FC — vezi
     * getOriginPosition() si isOriginSet().
     *
     * Timestamp-ul (`time_usec`) este generat intern din CLOCK_MONOTONIC.
     *
     * @param latitude_degE7   Latitudine origin [degE7]
     * @param longitude_degE7  Longitudine origin [degE7]
     * @param altitude_mm      Altitudine origin AMSL [mm]
     *
     * @return true daca s-a putut trimite, false daca target_system
     *         inca nu a fost invatat dintr-un heartbeat sau scrierea
     *         pe serial a esuat.
     */
    bool sendSetGpsGlobalOrigin(int32_t latitude_degE7,
                                int32_t longitude_degE7,
                                int32_t altitude_mm);

    /**
     * Trimite COMMAND_LONG cu MAV_CMD_REQUEST_MESSAGE (512) — cere FC-ului
     * sa emita o singura instanta a unui mesaj cu id-ul specificat
     * (e.g. GPS_GLOBAL_ORIGIN=49, HOME_POSITION=242). Folosit pentru a
     * forta echo-ul dupa SET_GPS_GLOBAL_ORIGIN / SET_HOME_POSITION.
     *
     * @return true daca s-a putut trimite, false daca target_system
     *         inca nu a fost invatat dintr-un heartbeat sau scrierea
     *         pe serial a esuat.
     */
    bool sendRequestMessage(uint32_t message_id);

    /**
     * Trimite COMMAND_LONG cu MAV_CMD_SET_MESSAGE_INTERVAL (511) — cere FC-ului
     * sa emita periodic un mesaj cu id-ul specificat. `interval_us` este
     * intervalul dintre mesaje, in microsecunde; valoarea -1 dezactiveaza
     * streaming-ul, 0 cere rata implicita.
     *
     * @return true daca s-a putut trimite, false daca target_system nu a fost
     *         inca invatat sau scrierea pe serial a esuat.
     */
    bool sendSetMessageInterval(uint32_t message_id, int32_t interval_us);

    // Aplica SCHED_FIFO pe thread-ul curent (necesita CAP_SYS_NICE)
    static void setRealtimePriority(int priority);

private:
    void readLoop();
    void processMessage(const mavlink_message_t& msg);
    int  sendMessage(const mavlink_message_t& msg);

    // Returneaza system id-ul invatat din ultimul heartbeat (0 = inca nimic)
    uint8_t targetSystemId() const
    {
        return target_sys_id_.load(std::memory_order_acquire);
    }

    static uint64_t monotonicMicros();

    Config     config_;
    SerialPort serial_;
    std::mutex send_mutex_;          // serializeaza scrierile pe serial

    std::atomic<uint8_t> target_sys_id_{0};  // invatat din heartbeat

    // Date partajate intre thread-uri (lock-free via SeqLock)
    SeqLock<GlobalPositionData> global_pos_;
    SeqLock<HeartbeatData>      heartbeat_;
    SeqLock<HomePositionData>     home_pos_;
    SeqLock<OriginPositionData>   origin_pos_;
    SeqLock<LocalPositionNedData> local_pos_ned_;

    std::atomic<bool> home_set_{false};
    std::atomic<bool> origin_set_{false};
    std::atomic<uint64_t> last_heartbeat_us_{0};
    std::atomic<uint64_t> last_local_pos_ned_us_{0};

    std::atomic<bool> running_{false};
    std::thread read_thread_;
};
