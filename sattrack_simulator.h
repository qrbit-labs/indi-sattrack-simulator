// SPDX-License-Identifier: LGPL-2.1-or-later
/*
    SatTrack Mount Simulator: an INDI alt-az mount for testing satellite tracking software.

    Satellite tracking steers the mount with continuous, signed rates on both axes. In custom tracking mode,
    TELESCOPE_TRACK_RATE sets *axis* rates in arcseconds/second: TRACK_RATE_RA drives the azimuth axis and
    TRACK_RATE_DE the altitude axis, positive or negative, up to 16384 arcsec/s (about 4.55 deg/s).

    The mount reports its encoder position (HORIZONTAL_COORD, EQUATORIAL_EOD_COORD) every polling period, as real
    mount drivers do, and its true pointing (EQUATORIAL_PE: encoders plus a settable misalignment), which INDI's CCD
    simulator draws its star field at. SIM_TRUTH gives the exact motion, for tests.
*/

#pragma once

#include "axis_model.h"

#include <inditelescope.h>
#include <inditimer.h>

class SatTrackSim : public INDI::Telescope
{
    public:
        SatTrackSim();

        const char *getDefaultName() override;
        bool initProperties() override;
        bool updateProperties() override;
        bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;

    protected:
        bool Connect() override;
        bool Disconnect() override;
        bool ReadScopeStatus() override;

        bool Goto(double ra, double dec) override;
        bool Sync(double ra, double dec) override;
        bool Abort() override;
        bool Park() override;
        bool UnPark() override;
        bool SetCurrentPark() override;
        bool SetDefaultPark() override;
        bool MoveNS(INDI_DIR_NS dir, TelescopeMotionCommand command) override;
        bool MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command) override;

        bool SetTrackMode(uint8_t mode) override;
        bool SetTrackRate(double raRate, double deRate) override;
        void busy(double ms);
        bool SetTrackEnabled(bool enabled) override;

        bool updateLocation(double latitude, double longitude, double elevation) override;
        bool updateTime(ln_date *utc, double utc_offset) override;

    private:
        /// What the servo (a 10 Hz loop steering the axes to a moving or fixed target) is doing.
        enum class Servo
        {
            Off,      ///< Rates are set directly (custom tracking, manual motion, stopped)
            Slew,     ///< Going to a target; then tracking it (equatorial target) or stopping (horizontal target)
            Park,     ///< Going to the park position
            Follow    ///< Tracking an equatorial target (sidereal, solar or lunar rate)
        };

        static double now();
        double lst(double t) const;
        void horizontalToEquatorial(double alt, double az, double t, double &ra, double &dec) const;
        void equatorialToHorizontal(double ra, double dec, double t, double &alt, double &az) const;

        /// Encoder alt/az at time t (az in [0, 360)).
        void encoderAltAz(double t, double &alt, double &az) const;
        /// True pointing alt/az at time t: encoders plus the sky offset.
        void trueAltAz(double t, double &alt, double &az) const;
        /// Where the servo's target is at time t.
        bool targetAltAz(double t, double &alt, double &az) const;

        /// Command axis rates (degrees/second), with the simulated delay, step and limit.
        void commandRates(double altRate, double azRate);
        /// Apply rate commands that are due, publish the truth if the motion changed, and schedule the next one.
        void advance();
        void publishTruth();

        void startServo(Servo mode);
        void stopServo();
        void servoStep();
        /// Track the current pointing (or the GoTo target) at the selected track mode's rate.
        void followCurrentPosition();
        /// Rate of the selected track mode, arcsec/s (for following equatorial targets).
        double trackModeRate() const;
        bool allowReversal() const;
        /// Seconds added to the computer's clock for sky coordinates: the last TIME_UTC from a client minus the
        /// computer's clock when it was sent, if SIM_OPTIONS.USE_CLIENT_TIME is on, otherwise 0.
        double skyTimeOffset() const;
        double slewRate() const;

        MountModel model;
        Servo servo {Servo::Off};
        bool trackAfterSlew {true};
        // Servo target: equatorial (RA hours, Dec degrees) moving with the track mode rate from targetTime, or
        // horizontal (alt, az degrees)
        bool targetEquatorial {true};
        double targetRA {0}, targetDec {0}, targetTime {0};
        double targetAlt {0}, targetAz {0};
        // Manual motion (MoveNS/MoveWE): -1, 0 or +1 per axis
        int manualAlt {0}, manualAz {0};

        double latitude {0}, longitude {0};
        double clientTimeOffset {0};  // Last TIME_UTC from a client minus the computer's clock, seconds
        double lastTruthSegment {-1};

        INDI::Timer servoTimer;
        INDI::Timer commandTimer;

        INDI::PropertyNumber HorizontalNP {2};
        enum { HOR_ALT, HOR_AZ };
        INDI::PropertyNumber TruePointingNP {2};
        enum { PE_RA, PE_DEC };
        INDI::PropertyNumber SimSettingsNP {8};
        enum { SIM_ACCELERATION, SIM_RATE_DELAY, SIM_RATE_STEP, SIM_OFFSET_ALT, SIM_OFFSET_AZ, SIM_SLEW_RATE, SIM_COMMAND_TIME,
               SIM_READ_TIME
             };
        INDI::PropertySwitch SimOptionsSP {2};
        enum { SIM_ALLOW_REVERSAL, SIM_USE_CLIENT_TIME };
        INDI::PropertyNumber SimPositionNP {2};
        enum { POS_ALT, POS_AZ };
        INDI::PropertyNumber SimTruthNP {10};
        enum { TRUTH_TIME, TRUTH_ALT, TRUTH_AZ, TRUTH_ALT_RATE, TRUTH_AZ_RATE, TRUTH_ALT_TARGET, TRUTH_AZ_TARGET,
               TRUTH_ACCELERATION, TRUTH_OFFSET_ALT, TRUTH_OFFSET_AZ
             };
};
