// File: kinisi_protocol.h
// Synchronous API-v2 session state shared by generated command methods.
#ifndef KINISI_PROTOCOL_H
#define KINISI_PROTOCOL_H
#include "i2cutils.h"
#include "kinisi_types.h"
#include "kinisi_board_profiles.h"

// Bound RAM usage on small MCUs; configure consistently for the library and sketch.
#ifndef KINISI_MAX_SUBSCRIPTIONS
#define KINISI_MAX_SUBSCRIPTIONS 8
#endif
static_assert(KINISI_MAX_SUBSCRIPTIONS >= 1 && KINISI_MAX_SUBSCRIPTIONS <= 16, "Subscription capacity must be 1..16");

/** Local failures are separate from the controller's shared wire error codes. */
enum class KinisiFailure : uint8_t {
    NONE, NOT_READY, TIMEOUT, TRANSPORT, FRAME_TOO_LARGE,
    MALFORMED_RESPONSE, INCOMPATIBLE_PROTOCOL, CONTROLLER,
    INVALID_ARGUMENT, UNSUPPORTED_COMMAND, SENSOR_NOT_AVAILABLE, SUBSCRIPTION_LIMIT
};
/** Result of the most recent operation; zero-valued getter results may be errors. */
struct KinisiError {
    KinisiFailure failure;
    KinisiErrorCode code;
    uint8_t command;
    uint16_t message_id;
};

/** Board-to-chassis angles in degrees; tracking-origin to PCB underside-center offsets in chassis metres. */
struct KinisiBoardMountGeometry {
    double roll_deg, pitch_deg, yaw_deg;
    double x_m, y_m, z_m;
    bool configured;
};

/** Board-to-chassis angles in degrees; tracking-origin to BMI088 offsets in chassis metres. */
struct KinisiImuMountGeometry {
    double roll_deg, pitch_deg, yaw_deg;
    double x_m, y_m, z_m;
    bool configured;
};

class KinisiProtocol {
public:
    /** Create an inactive session. Request IDs persist across begin() calls. */
    explicit KinisiProtocol(uint8_t address);
    /** Await uptime INIT/READY and enable heartbeat; pass zero to opt out of monitoring. */
    bool begin(uint32_t timeout_ms = 1000, uint32_t heartbeat_timeout_ms = 500);
    /** Call frequently from loop(): drain due telemetry and send PING only after idle. */
    bool poll();
    /** Copy the latest streamed encoder measurement; false until a sample is available. */
    bool getSubscribedEncoderOdometry(uint8_t index, encoder_odometry_sample& sample) const;
    /** Copy the latest streamed platform measurement; false until a sample is available. */
    bool getSubscribedPlatformOdometry(platform_odometry_sample& sample) const;
    /** Whether the last handshake completed and transport remains usable. */
    bool ready() const { return ready_; }
    /** Board identity from the most recent successful INIT. */
    const init_response& boardInfo() const { return identity_; }
    /** Exact bundled hardware profile, or nullptr before READY/on unknown boards. */
    const KinisiBoardProfile* boardProfile() const { return profile_known_ ? &profile_ : nullptr; }
    /** Check fitted hardware, firmware protocol, and configured Wire capacity. */
    bool supportsSensor(KinisiSensor kind, uint8_t index = 0) const;
    bool supportsMotorCurrent(uint8_t index = 0) const;
    /** Discrete hardware options, or nullptr for unknown/unsupported motors. */
    const KinisiPwmFrequencyOptions* getPwmFrequencyOptions() const;
    bool supportsPwmFrequency() const;
    /** Ready FRAM-equipped Mini v0.4.0 (2.14+) or Nano 1.0 v0.3.1 (2.27+). */
    bool supportsConfigurationSave() const;
    /** Read the configured mecanum layout. Firmware before 2.25 always uses STANDARD. */
    bool getMecanumRollerOrientation(KinisiMecanumRollerOrientation& orientation);
    /** Read the configured single-wheel position. Firmware before 2.26 always uses REAR. */
    bool getOmniWheelOrientation(KinisiOmniWheelOrientation& orientation);
    /** Require READY and an exact profile: v0.3/Nano protocol 2.17+, v0.4 protocol 2.15+. */
    bool supportsDriverSleep() const;
    /** Require READY and an exact idle-capable profile: v0.3/Nano 2.18+, v0.4 2.16+. */
    bool supportsBoardIdle() const;
    /** Exact v0.4.0 experiment capability and READY protocol 2.19+. */
    bool supportsFusionExperiment() const;
    bool supportsImuTracking() const;
    bool supportsBoardMounting() const;
    /** Deprecated chip-reference API, available since protocol 2.23. */
    bool supportsImuMounting() const;
    bool supportsFeedbackSourceSelector() const;
    bool supportsFeedbackSourceHealth() const;
    bool supportsFeedbackImuChannels() const;
    const KinisiCurrentLimitOptions* getMotorCurrentLimitOptions(uint8_t index = 0) const;
    bool supportsMotorCurrentLimit(uint8_t index = 0) const;
    bool supportsMotorFaults(uint8_t index = 0) const;
    /** Check topic hardware, protocol and full event size against Wire capacity. */
    bool supportsTopic(KinisiTopic topic, uint8_t index = 0) const;
    /** Copy cached data without I/O; board idle pauses events, so check sample timestamps for freshness. */
    bool getSubscriptionSample(KinisiTopic topic, uint8_t index, KinisiTelemetrySample& sample) const;
    /** Failure of the most recent operation; inspect after every value-returning getter. */
    const KinisiError& lastError() const { return error_; }
protected:
    /** Set structured failure; fatal transport/protocol failures invalidate the session. */
    bool fail(KinisiFailure failure, uint8_t command, uint16_t id,
              KinisiErrorCode code = KinisiErrorCode::NONE);
    /** Reject invalid velocity gains locally; integral contribution is 0..100 PWM points. */
    bool validateVelocityTuning(uint8_t command, double kp, double ki, double kd, double limit);
    /** Execute exactly one request; never retry an operation that might have executed. */
    bool request(uint8_t command, const uint8_t* payload, uint8_t length,
                 uint8_t* response, uint8_t response_length);
private:
    template<typename Orientation> bool readPlatformOrientation(uint8_t field_id, Orientation& orientation);
    uint8_t address_;
    uint16_t next_id_;
    uint32_t timeout_ms_;
    bool ready_;
    init_response identity_;
    KinisiBoardProfile profile_;
    bool profile_known_;
    KinisiError error_;
    uint32_t heartbeat_ms_, last_sent_ms_, last_poll_ms_;
    uint32_t subscription_ms_[5];
    uint8_t sample_mask_;
    encoder_odometry_sample encoder_samples_[4];
    platform_odometry_sample platform_sample_;
    struct SubscriptionSlot {
        uint32_t interval_ms;
        bool has_sample;
        KinisiTelemetrySample sample;
    } subscriptions_[KINISI_MAX_SUBSCRIPTIONS];
    int findSubscription(KinisiTopic topic, uint8_t index) const;
    void clearSubscriptions();
    /** Validate and cache one unsolicited ID-zero telemetry frame. */
    bool telemetry(const uint8_t* frame, uint8_t size);
    /** Write a frame only after validating request and response buffer limits. */
    bool send(uint8_t command, uint16_t id, const uint8_t* payload,
              uint8_t length, uint8_t response_length);
    /** Match command and message ID, ignore old IDs, and decode shared ERROR frames. */
    bool receive(uint8_t expected_command, uint8_t failed_command, uint16_t id,
                 uint8_t* payload, uint8_t length, uint32_t started);
    /** Return the next nonzero ID; wrap 65535 to 1. */
    uint16_t allocateId();
};
#endif
