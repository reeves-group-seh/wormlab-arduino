#ifndef LASER_H
#define LASER_H

#include <Arduino.h>

/// Laser hardware logic.
class Laser {
  public:
    /// Max time the laser will fire for.
    static constexpr unsigned long MAX_FIRE_DURATION_MILLIS = 5000;

    /// What the laser is doing.
    enum class State : char { IDLE = 'I', FIRING = 'F' };

    /// Outcome of a fire that has finished.
    struct FireResult {
        /// Whether the fire ran for its full requested duration. This is `false` when the fire is
        /// stopped early.
        bool completed;

        /// Start time, in milliseconds.
        unsigned long startMillis;

        /// End time, in milliseconds.
        unsigned long endMillis;
    };

    /// Why a fire could not be started.
    enum class StartError : uint8_t {
        /// The fire started.
        OK,

        /// `init` has not been called.
        NOT_INITIALIZED,

        /// A fire is already in progress.
        FIRING,

        /// A finished fire has not been collected yet (see `takeFireResult`).
        RESULT_PENDING,

        /// `durationMillis` was zero.
        INVALID_DURATION
    };

    /// Construct a new laser controller. This does not do any setup logic, only creates the object.
    /// See `init` for more info.
    /// @param laserPin Output pin for communication to the laser.
    Laser(uint8_t laserPin);

    /// Initialize the laser hardware. This should be ran in the Arduino's `setup` function.
    void init();

    /// Start a laser fire. Refuses if the laser is currently busy or a finished fire has not been
    /// cleared yet (see `takeFireResult`).
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    /// @param durationMillis Number of milliseconds to fire for. Must be non-zero.
    /// @returns Whether the fire started successfully and, if not, why.
    StartError startFire(unsigned long nowMillis, unsigned long durationMillis);

    /// Stop the current fire (if firing).
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    void stop(unsigned long nowMillis);

    /// Update the laser state. Call on every main loop iteration.
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    void update(unsigned long nowMillis);

    /// Retrieve and clear the pending result of the last finished fire.
    /// @param result Populated when a finished fire is pending.
    /// @returns `true` if a fire was pending (and then cleared), `false` otherwise.
    bool takeFireResult(FireResult & result);

    /// Whether the laser is ready to start a new fire.
    bool isReady() const {
        return isInitialized_ && !isFiring_ && !hasResult_;
    }

    /// Whether the laser is currently firing.
    bool isFiring() const {
        return isFiring_;
    }

    /// The current state: idle or firing.
    State state() const {
        return isFiring_ ? State::FIRING : State::IDLE;
    }

  private:
    /// Information about a given fire.
    struct Fire {
        /// Requested duration of a given fire in milliseconds.
        unsigned long durationMillis;

        /// System time (from `millis`) of fire start.
        unsigned long startMillis;
    };

    /// Output pin for communication to the laser.
    uint8_t laserPin_;

    /// Whether the laser has been initialized.
    bool isInitialized_ = false;

    /// Whether the laser is currently firing.
    bool isFiring_ = false;

    /// The current laser fire.
    Fire fire_ = {};

    /// Whether there is a pending finished fire.
    bool hasResult_ = false;

    /// The result of the last finished fire.
    FireResult result_ = {};

    /// Stop the laser from firing.
    /// @param completed Whether the fire ran for its full requested duration. This is `false` when
    /// the fire is stopped early.
    /// @param nowMillis System clock time in milliseconds (from calling `millis`).
    void finishFire(bool completed, unsigned long nowMillis);
};

#endif // LASER_H
