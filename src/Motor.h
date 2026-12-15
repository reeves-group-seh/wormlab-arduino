#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

/// Motor hardware logic.
class Motor {
  public:
    /// The length of a step pulse in microseconds.
    static constexpr unsigned int STEP_PULSE_MICROS = 10u;

    /// The minimum time between steps in microseconds.
    static constexpr unsigned long MIN_STEP_INTERVAL_MICROS = 500ul;

    /// The maximum time between steps in microseconds.
    static constexpr unsigned long MAX_STEP_INTERVAL_MICROS = 1000000ul;

    /// Direction for the X-motor to move.
    enum class XDirection : char { LEFT = 'L', RIGHT = 'R', NONE = '0' };

    /// Direction for the Y-motor to move.
    enum class YDirection : char { UP = 'U', DOWN = 'D', NONE = '0' };

    /// What the motor is doing.
    enum class State : char { IDLE = 'I', MOVING = 'M', JOGGING = 'J' };

    /// Why a movement ended. The values match the protocol's `end_reason`.
    enum class EndReason : uint8_t {
        /// Stopped on request.
        STOPPED = 0,

        /// A move ran for the requested number of steps. Never used for a jog.
        COMPLETED = 1,

        /// Stopped at a travel limit. Not produced yet (see `limits`).
        LIMIT = 2,

        /// Stopped because the host went silent.
        TIMEOUT = 3
    };

    /// Bit in `limits` for the left travel limit.
    static constexpr uint8_t LIMIT_LEFT = 0x01;

    /// Bit in `limits` for the right travel limit.
    static constexpr uint8_t LIMIT_RIGHT = 0x02;

    /// Bit in `limits` for the up travel limit.
    static constexpr uint8_t LIMIT_UP = 0x04;

    /// Bit in `limits` for the down travel limit.
    static constexpr uint8_t LIMIT_DOWN = 0x08;

    /// The result of a move or jog.
    struct MovementResult {
        /// Whether the movement was a jog.
        bool jog;

        /// Why the movement ended.
        EndReason endReason;

        /// The number of steps (in each direction) traveled.
        unsigned long steps;

        /// The time between steps, in microseconds.
        unsigned long stepIntervalMicros;

        /// Start time, in milliseconds.
        unsigned long startMillis;

        /// End time, in milliseconds.
        unsigned long endMillis;

        /// Direction of X-movement.
        XDirection xDirection;

        /// Direction of Y-movement.
        YDirection yDirection;
    };

    /// Why a movement could not be started.
    enum class StartError : uint8_t {
        /// The movement started.
        OK,

        /// `init` has not been called.
        NOT_INITIALIZED,

        /// A movement is already in progress.
        MOVING,

        /// A finished movement has not been collected yet (see `takeMovementResult`).
        RESULT_PENDING,

        /// `steps` was zero.
        INVALID_STEPS,

        /// The step interval was outside the permitted bounds.
        INVALID_INTERVAL,

        /// Both axes were `NONE`.
        INVALID_DIRECTION,

        /// The movement heads into an active travel limit. Not produced yet (see `limits`).
        AT_LIMIT
    };

    /// Create a new `Motor` with the given output pins.
    /// @param xDirectionPin Pin for controlling the direction of the X motor.
    /// @param xPulsePin Pin for pulsing the X motor.
    /// @param yDirectionPin Pin for controlling the direction of the Y motor.
    /// @param yPulsePin Pin for pulsing the Y motor.
    Motor(
        uint8_t xDirectionPin,
        uint8_t xPulsePin,
        uint8_t yDirectionPin,
        uint8_t yPulsePin
    );

    /// Initialize the motor hardware. This should be ran in the Arduino's `setup` function.
    void init();

    /// Start a movement of defined length. Refuses if the motor is currently busy or a finished
    /// movement has not been cleared yet (see `takeMovementResult`).
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    /// @param nowMicros System clock time in microseconds (from calling `micros`).
    /// @param steps Number of pulses to send to the driver. Must be non-zero.
    /// @param stepIntervalMicros Number of microseconds between steps.
    /// @param xDirection Direction of the X-movement.
    /// @param yDirection Direction of the Y-movement.
    /// @returns Whether the movement started successfully and, if not, why.
    StartError startMove(
        unsigned long nowMillis,
        unsigned long nowMicros,
        unsigned long steps,
        unsigned long stepIntervalMicros,
        XDirection xDirection,
        YDirection yDirection
    );

    /// Start a movement of indefinite length. Refuses if the motor is currently busy or a finished
    /// movement has not been cleared yet (see `takeMovementResult`).
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    /// @param nowMicros System clock time in microseconds (from calling `micros`).
    /// @param stepIntervalMicros Number of microseconds between steps.
    /// @param xDirection Direction of the X-movement.
    /// @param yDirection Direction of the Y-movement.
    /// @returns Whether the movement started successfully and, if not, why.
    StartError startJog(
        unsigned long nowMillis,
        unsigned long nowMicros,
        unsigned long stepIntervalMicros,
        XDirection xDirection,
        YDirection yDirection
    );

    /// Stop a move or jog action.
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    /// @param reason Why the movement is being stopped.
    void stop(unsigned long nowMillis, EndReason reason);

    /// Update the motor state. Call on every main loop iteration.
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    /// @param nowMicros System clock time in microseconds (from calling `micros`).
    void update(unsigned long nowMillis, unsigned long nowMicros);

    /// Retrieve and clear the pending result of the last finished movement.
    /// @param result Populated when a finished movement is pending.
    /// @returns `true` if a movement was pending (and then cleared), `false` otherwise.
    bool takeMovementResult(MovementResult & result);

    /// Whether the motor is ready to start a new move.
    bool isReady() const {
        return isInitialized_ && !isMoving_ && !hasResult_;
    }

    /// Whether the motor is currently moving.
    bool isMoving() const {
        return isMoving_;
    }

    /// The current state: idle, executing a bounded move, or jogging.
    State state() const {
        if (!isMoving_) { return State::IDLE; }
        return movement_.stepsRequested == 0 ? State::JOGGING : State::MOVING;
    }

    /// Offset from starting x value, in number of steps.
    signed long xPos() const {
        return xPos_;
    }

    /// Offset from starting y value, in number of steps.
    signed long yPos() const {
        return yPos_;
    }

    /// The active travel limits, as a combination of the `LIMIT_*` bits.
    uint8_t limits() const {
        // TODO: read the limit sensors. Until then no limit is ever reported,
        // movements are not stopped at a limit, and movements into a limit are
        // not refused.
        return 0;
    }

  private:
    /// Logic for controlling single-axis of the motor hardware.
    class Axis {
      public:
        /// Create a new Axis with the given output pins.
        /// @param directionPin Pin for controlling the direction of the motor.
        /// @param pulsePin Pin for pulsing the motor.
        Axis(uint8_t directionPin, uint8_t pulsePin);

        /// Initialize the axis' pins.
        void init() const;

        /// Change the direction of movement.
        void setDirection(uint8_t direction) const;

        /// Start a pulse to the motor.
        void startStep() const;

        /// Stop a pulse to the motor.
        void stopStep() const;

      private:
        /// Pin for controlling the direction of the motor.
        uint8_t directionPin_;

        /// Pin for pulsing the motor.
        uint8_t pulsePin_;
    };

    struct Movement {
        /// The number of steps requested. When jogging, this value is 0.
        unsigned long stepsRequested;

        /// The number of steps (in each direction) completed.
        unsigned long stepsCompleted;

        /// The time between steps, in microseconds.
        unsigned long stepIntervalMicros;

        /// Start time, in milliseconds.
        unsigned long startMillis;

        /// Last step time, in microseconds.
        unsigned long lastStepMicros;

        /// Direction of X-movement.
        XDirection xDirection;

        /// Direction of Y-movement.
        YDirection yDirection;
    };

    /// The x motor axis.
    Axis xAxis_;

    /// The y motor axis.
    Axis yAxis_;

    /// Whether the motors have been initialized.
    bool isInitialized_ = false;

    /// Offset from starting x value, in number of steps.
    signed long xPos_ = 0;

    /// Offset from starting y value, in number of steps.
    signed long yPos_ = 0;

    /// Whether the motors are currently performing a move.
    bool isMoving_ = false;

    /// The current motor action.
    Movement movement_ = {};

    /// Whether there is a pending finished movement.
    bool hasResult_ = false;

    /// The result of the last finished movement.
    MovementResult result_ = {};

    /// Stop the motor.
    /// @param reason Why the movement ended.
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    void finishMovement(EndReason reason, unsigned long nowMillis);

    /// Set the given x and y directions.
    void setDirections(XDirection xDirection, YDirection yDirection) const;
};

#endif // MOTOR_H
