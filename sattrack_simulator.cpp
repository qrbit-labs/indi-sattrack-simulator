// SPDX-License-Identifier: LGPL-2.1-or-later
#include "sattrack_simulator.h"

#include <indicom.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <memory>
#include <thread>

static std::unique_ptr<SatTrackSim> simulator(new SatTrackSim());

namespace
{
const char *SIMULATION_TAB = "Simulation";
const double SIDEREAL_PER_SOLAR = 1.00273790935;  // Sidereal seconds per SI second
const int SERVO_PERIOD_MS = 100;
const double SERVO_GAIN = 4.0;             // 1/s: rate correction per degree of error (stable at 10 Hz)
const double ARRIVED = 1.0 / 3600;         // Degrees: a slew has ended within 1 arcsec
const double MANUAL_RATES[4] = {16.0 / 3600, 0.25, 1.0, 0};  // deg/s for the 4 slew rates (the last: SLEW_RATE)

double rad(double degrees)
{
    return degrees * M_PI / 180;
}
double deg(double radians)
{
    return radians * 180 / M_PI;
}
double wrap180(double degrees)
{
    double x = std::fmod(degrees + 180, 360);
    return (x < 0 ? x + 360 : x) - 180;
}
double wrap360(double degrees)
{
    double x = std::fmod(degrees, 360);
    return x < 0 ? x + 360 : x;
}
}

SatTrackSim::SatTrackSim() : model(now())
{
    setVersion(0, 1);
    setTelescopeConnection(CONNECTION_NONE);
    SetTelescopeCapability(TELESCOPE_CAN_GOTO | TELESCOPE_CAN_SYNC | TELESCOPE_CAN_PARK | TELESCOPE_CAN_ABORT |
                           TELESCOPE_HAS_TIME | TELESCOPE_HAS_LOCATION | TELESCOPE_HAS_TRACK_MODE |
                           TELESCOPE_CAN_CONTROL_TRACK | TELESCOPE_HAS_TRACK_RATE, 4);
    model.setPosition(now(), 45, 180);

    servoTimer.setInterval(SERVO_PERIOD_MS);
    servoTimer.callOnTimeout([this]()
    {
        servoStep();
    });
    commandTimer.setSingleShot(true);
    commandTimer.callOnTimeout([this]()
    {
        advance();
    });
}

const char *SatTrackSim::getDefaultName()
{
    return "SatTrack Mount Simulator";
}

bool SatTrackSim::initProperties()
{
    INDI::Telescope::initProperties();

    AddTrackMode("TRACK_SIDEREAL", "Sidereal", true);
    AddTrackMode("TRACK_SOLAR", "Solar");
    AddTrackMode("TRACK_LUNAR", "Lunar");
    AddTrackMode("TRACK_CUSTOM", "Custom (axis rates)");
    SetParkDataType(PARK_AZ_ALT);

    // An alt-az mount (the base class has the property read-only)
    MountTypeSP.reset();
    MountTypeSP[MOUNT_ALTAZ].setState(ISS_ON);

    HorizontalNP[HOR_ALT].fill("ALT", "Alt  D:M:S", "%10.6m", -90, 90, 0, 0);
    HorizontalNP[HOR_AZ].fill("AZ", "Az D:M:S", "%10.6m", 0, 360, 0, 0);
    HorizontalNP.fill(getDeviceName(), "HORIZONTAL_COORD", "Horizontal Coord", MAIN_CONTROL_TAB, IP_RW, 60, IPS_IDLE);

    TruePointingNP[PE_RA].fill("RA_PE", "RA (hh:mm:ss)", "%010.6m", 0, 24, 0, 0);
    TruePointingNP[PE_DEC].fill("DEC_PE", "DEC (dd:mm:ss)", "%010.6m", -90, 90, 0, 0);
    TruePointingNP.fill(getDeviceName(), "EQUATORIAL_PE", "True Pointing", SIMULATION_TAB, IP_RO, 0, IPS_IDLE);

    SimSettingsNP[SIM_ACCELERATION].fill("ACCELERATION", "Acceleration (deg/s^2, 0 = instant)", "%.3f", 0, 100, 0, 0);
    SimSettingsNP[SIM_RATE_DELAY].fill("RATE_DELAY_MS", "Rate command delay (ms)", "%.1f", 0, 2000, 0, 0);
    SimSettingsNP[SIM_RATE_STEP].fill("RATE_STEP", "Rate step (arcsec/s, 0 = exact)", "%.4f", 0, 100, 0, 0.25);
    SimSettingsNP[SIM_OFFSET_ALT].fill("SKY_OFFSET_ALT", "Pointing offset alt (arcsec)", "%.2f", -36000, 36000, 0, 0);
    SimSettingsNP[SIM_OFFSET_AZ].fill("SKY_OFFSET_AZ", "Pointing offset az (arcsec)", "%.2f", -36000, 36000, 0, 0);
    SimSettingsNP[SIM_SLEW_RATE].fill("SLEW_RATE", "GoTo rate (deg/s)", "%.3f", 0.01, 16384.0 / 3600, 0, 4);
    // A mount on a serial line keeps its driver busy for each command: a Celestron about 70 ms for both axis rates
    // and 130 ms for a position read
    SimSettingsNP[SIM_COMMAND_TIME].fill("COMMAND_TIME_MS", "Driver busy per rate command (ms)", "%.1f", 0, 2000, 0, 0);
    SimSettingsNP[SIM_READ_TIME].fill("READ_TIME_MS", "Driver busy per position read (ms)", "%.1f", 0, 2000, 0, 0);
    SimSettingsNP.fill(getDeviceName(), "SIM_SETTINGS", "Mount", SIMULATION_TAB, IP_RW, 60, IPS_IDLE);
    model.rateStepArcsec = 0.25;

    SimOptionsSP[SIM_ALLOW_REVERSAL].fill("ALLOW_REVERSAL", "Allow rate reversal while tracking", ISS_OFF);
    SimOptionsSP[SIM_USE_CLIENT_TIME].fill("USE_CLIENT_TIME", "Use clients' TIME_UTC for RA/Dec", ISS_OFF);
    SimOptionsSP.fill(getDeviceName(), "SIM_OPTIONS", "Options", SIMULATION_TAB, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);

    SimPositionNP[POS_ALT].fill("ALT", "Alt (deg)", "%.6f", -90, 90, 0, 45);
    SimPositionNP[POS_AZ].fill("AZ", "Az (deg)", "%.6f", -360, 360, 0, 180);
    SimPositionNP.fill(getDeviceName(), "SIM_POSITION", "Put the axes at", SIMULATION_TAB, IP_RW, 60, IPS_IDLE);

    SimTruthNP[TRUTH_TIME].fill("TIME", "Segment start (POSIX s)", "%.6f", 0, 1e12, 0, 0);
    SimTruthNP[TRUTH_ALT].fill("ALT", "Alt at start (deg)", "%.9f", -1e9, 1e9, 0, 0);
    SimTruthNP[TRUTH_AZ].fill("AZ", "Az at start (deg)", "%.9f", -1e9, 1e9, 0, 0);
    SimTruthNP[TRUTH_ALT_RATE].fill("ALT_RATE", "Alt rate at start (deg/s)", "%.9f", -10, 10, 0, 0);
    SimTruthNP[TRUTH_AZ_RATE].fill("AZ_RATE", "Az rate at start (deg/s)", "%.9f", -10, 10, 0, 0);
    SimTruthNP[TRUTH_ALT_TARGET].fill("ALT_TARGET_RATE", "Alt commanded rate (deg/s)", "%.9f", -10, 10, 0, 0);
    SimTruthNP[TRUTH_AZ_TARGET].fill("AZ_TARGET_RATE", "Az commanded rate (deg/s)", "%.9f", -10, 10, 0, 0);
    SimTruthNP[TRUTH_ACCELERATION].fill("ACCELERATION", "Acceleration (deg/s^2)", "%.6f", 0, 100, 0, 0);
    SimTruthNP[TRUTH_OFFSET_ALT].fill("OFFSET_ALT", "Pointing offset alt (deg)", "%.9f", -10, 10, 0, 0);
    SimTruthNP[TRUTH_OFFSET_AZ].fill("OFFSET_AZ", "Pointing offset az (deg)", "%.9f", -10, 10, 0, 0);
    SimTruthNP.fill(getDeviceName(), "SIM_TRUTH", "Exact motion", SIMULATION_TAB, IP_RO, 60, IPS_IDLE);

    setDefaultPollingPeriod(1000);
    addDebugControl();
    addConfigurationControl();  // The base class adds the polling period; no SIMULATION switch: always simulated
    return true;
}

bool SatTrackSim::updateProperties()
{
    INDI::Telescope::updateProperties();

    if (isConnected())
    {
        latitude = LocationNP[LOCATION_LATITUDE].getValue();
        longitude = LocationNP[LOCATION_LONGITUDE].getValue();
        if (InitPark())
        {
            SetAxis1ParkDefault(0);
            SetAxis2ParkDefault(0);
        }
        else
        {
            SetAxis1Park(0);
            SetAxis2Park(0);
            SetAxis1ParkDefault(0);
            SetAxis2ParkDefault(0);
        }
        if (isParked())
            model.setPosition(now(), GetAxis2Park(), GetAxis1Park());

        defineProperty(HorizontalNP);
        defineProperty(TruePointingNP);
        defineProperty(SimSettingsNP);
        defineProperty(SimOptionsSP);
        defineProperty(SimPositionNP);
        defineProperty(SimTruthNP);
        lastTruthSegment = -1;
        publishTruth();
        ReadScopeStatus();
    }
    else
    {
        deleteProperty(HorizontalNP);
        deleteProperty(TruePointingNP);
        deleteProperty(SimSettingsNP);
        deleteProperty(SimOptionsSP);
        deleteProperty(SimPositionNP);
        deleteProperty(SimTruthNP);
    }
    return true;
}

bool SatTrackSim::Connect()
{
    LOG_INFO("SatTrack mount simulator is online.");
    SetTimer(getCurrentPollingPeriod());
    return true;
}

bool SatTrackSim::Disconnect()
{
    stopServo();
    model.halt(now());
    LOG_INFO("SatTrack mount simulator is offline.");
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Time and coordinates

double SatTrackSim::now()
{
    using namespace std::chrono;
    return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count() / 1e6;
}

double SatTrackSim::lst(double t) const
{
    // get_local_sidereal_time() gives apparent sidereal time (hours) for the computer's clock now
    return range24(get_local_sidereal_time(longitude) + (t - now() + skyTimeOffset()) * SIDEREAL_PER_SOLAR / 3600);
}

void SatTrackSim::horizontalToEquatorial(double alt, double az, double t, double &ra, double &dec) const
{
    double a = rad(alt), z = rad(az), lat = rad(latitude);
    double sinDec = std::sin(a) * std::sin(lat) + std::cos(a) * std::cos(lat) * std::cos(z);
    dec = deg(std::asin(std::clamp(sinDec, -1.0, 1.0)));
    double ha = deg(std::atan2(-std::sin(z) * std::cos(a),
                               std::sin(a) * std::cos(lat) - std::cos(a) * std::sin(lat) * std::cos(z)));
    ra = range24(lst(t) - ha / 15);
}

void SatTrackSim::equatorialToHorizontal(double ra, double dec, double t, double &alt, double &az) const
{
    double ha = rad((lst(t) - ra) * 15), d = rad(dec), lat = rad(latitude);
    double sinAlt = std::sin(d) * std::sin(lat) + std::cos(d) * std::cos(lat) * std::cos(ha);
    alt = deg(std::asin(std::clamp(sinAlt, -1.0, 1.0)));
    az = wrap360(deg(std::atan2(-std::cos(d) * std::sin(ha),
                                std::sin(d) * std::cos(lat) - std::cos(d) * std::sin(lat) * std::cos(ha))));
}

void SatTrackSim::encoderAltAz(double t, double &alt, double &az) const
{
    alt = model.position(MountModel::ALT, t);
    az = wrap360(model.position(MountModel::AZ, t));
}

void SatTrackSim::trueAltAz(double t, double &alt, double &az) const
{
    encoderAltAz(t, alt, az);
    alt += SimSettingsNP[SIM_OFFSET_ALT].getValue() / 3600;
    az = wrap360(az + SimSettingsNP[SIM_OFFSET_AZ].getValue() / 3600);
}

double SatTrackSim::trackModeRate() const
{
    switch (TrackModeSP.findOnSwitchIndex())
    {
        case TRACK_SOLAR:
            return TRACKRATE_SOLAR;
        case TRACK_LUNAR:
            return TRACKRATE_LUNAR;
        default:
            return TRACKRATE_SIDEREAL;
    }
}

bool SatTrackSim::targetAltAz(double t, double &alt, double &az) const
{
    if (!targetEquatorial)
    {
        alt = targetAlt;
        az = targetAz;
        return true;
    }
    // The target moves in RA relative to the stars at the track mode's rate (the Sun and Moon drift east)
    double ra = range24(targetRA + (TRACKRATE_SIDEREAL - trackModeRate()) * (t - targetTime) / 15 / 3600);
    equatorialToHorizontal(ra, targetDec, t, alt, az);
    return true;
}

bool SatTrackSim::updateLocation(double lat, double lon, double elevation)
{
    INDI_UNUSED(elevation);
    latitude = lat;
    longitude = lon;
    return true;
}

bool SatTrackSim::updateTime(ln_date *utc, double utc_offset)
{
    // Motion always uses the computer's clock. RA/Dec use the client's time if SIM_OPTIONS.USE_CLIENT_TIME is on,
    // e.g. for a planetarium running at a simulated time.
    INDI_UNUSED(utc_offset);
    std::tm tm {};
    tm.tm_year = utc->years - 1900;
    tm.tm_mon = utc->months - 1;
    tm.tm_mday = utc->days;
    tm.tm_hour = utc->hours;
    tm.tm_min = utc->minutes;
    double whole = std::floor(utc->seconds);
    tm.tm_sec = static_cast<int>(whole);
    clientTimeOffset = timegm(&tm) + (utc->seconds - whole) - now();
    LOGF_INFO("Client time is %.1f s from the computer's clock%s.", clientTimeOffset,
              SimOptionsSP[SIM_USE_CLIENT_TIME].getState() == ISS_ON ? "; using it for RA/Dec" : "");
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Motion

void SatTrackSim::commandRates(double altRate, double azRate)
{
    model.command(now(), altRate, azRate);
    advance();
}

void SatTrackSim::advance()
{
    double t = now();
    model.update(t);
    publishTruth();
    double next = model.nextCommandTime();
    if (next >= 0)
        commandTimer.start(std::max(1, static_cast<int>(std::ceil((next - t) * 1000))));
}

void SatTrackSim::publishTruth()
{
    if (!isConnected())
        return;
    if (model.segmentStart() == lastTruthSegment
            && SimTruthNP[TRUTH_OFFSET_ALT].getValue() == SimSettingsNP[SIM_OFFSET_ALT].getValue() / 3600
            && SimTruthNP[TRUTH_OFFSET_AZ].getValue() == SimSettingsNP[SIM_OFFSET_AZ].getValue() / 3600)
        return;
    lastTruthSegment = model.segmentStart();
    const AxisModel &alt = model.axis(MountModel::ALT), &az = model.axis(MountModel::AZ);
    SimTruthNP[TRUTH_TIME].setValue(model.segmentStart());
    SimTruthNP[TRUTH_ALT].setValue(alt.p0);
    SimTruthNP[TRUTH_AZ].setValue(az.p0);
    SimTruthNP[TRUTH_ALT_RATE].setValue(alt.v0);
    SimTruthNP[TRUTH_AZ_RATE].setValue(az.v0);
    SimTruthNP[TRUTH_ALT_TARGET].setValue(alt.target);
    SimTruthNP[TRUTH_AZ_TARGET].setValue(az.target);
    SimTruthNP[TRUTH_ACCELERATION].setValue(model.acceleration());
    SimTruthNP[TRUTH_OFFSET_ALT].setValue(SimSettingsNP[SIM_OFFSET_ALT].getValue() / 3600);
    SimTruthNP[TRUTH_OFFSET_AZ].setValue(SimSettingsNP[SIM_OFFSET_AZ].getValue() / 3600);
    SimTruthNP.setState(IPS_OK);
    SimTruthNP.apply();
}

double SatTrackSim::slewRate() const
{
    return SimSettingsNP[SIM_SLEW_RATE].getValue();
}

bool SatTrackSim::allowReversal() const
{
    return SimOptionsSP[SIM_ALLOW_REVERSAL].getState() == ISS_ON;
}

double SatTrackSim::skyTimeOffset() const
{
    return SimOptionsSP[SIM_USE_CLIENT_TIME].getState() == ISS_ON ? clientTimeOffset : 0;
}

void SatTrackSim::startServo(Servo mode)
{
    servo = mode;
    manualAlt = manualAz = 0;
    servoStep();
    if (!servoTimer.isActive())
        servoTimer.start();
}

void SatTrackSim::stopServo()
{
    servo = Servo::Off;
    servoTimer.stop();
}

void SatTrackSim::servoStep()
{
    if (servo == Servo::Off)
    {
        servoTimer.stop();
        return;
    }
    double t = now();
    model.update(t);
    double alt, az, goalAlt, goalAz, nextAlt, nextAz;
    encoderAltAz(t, alt, az);
    targetAltAz(t, goalAlt, goalAz);
    targetAltAz(t + 1, nextAlt, nextAz);
    double errors[2] = {goalAlt - alt, wrap180(goalAz - az)};
    double feedForward[2] = {nextAlt - goalAlt, wrap180(nextAz - goalAz)};
    double limit = servo == Servo::Follow ? model.maxRate : slewRate();
    double acceleration = model.acceleration();
    double rates[2];
    for (int i = 0; i < 2; i++)
    {
        double correction = SERVO_GAIN * errors[i];
        if (acceleration > 0)  // Slow down in time to stop at the target
            correction = std::clamp(correction, -std::sqrt(2 * acceleration * std::fabs(errors[i])),
                                    std::sqrt(2 * acceleration * std::fabs(errors[i])));
        rates[i] = std::clamp(feedForward[i] + correction, -limit, limit);
    }
    bool arrived = std::fabs(errors[0]) < ARRIVED && std::fabs(errors[1]) * std::cos(rad(alt)) < ARRIVED;
    if (servo == Servo::Slew && arrived)
    {
        if (targetEquatorial && trackAfterSlew)
        {
            LOG_INFO("Slew complete, tracking.");
            TrackState = SCOPE_TRACKING;
            if (TrackModeSP.findOnSwitchIndex() == TRACK_CUSTOM)
            {
                stopServo();
                commandRates(TrackRateNP[AXIS_DE].getValue() / 3600, TrackRateNP[AXIS_RA].getValue() / 3600);
                return;
            }
            servo = Servo::Follow;
        }
        else
        {
            LOG_INFO("Slew complete.");
            TrackState = SCOPE_IDLE;
            stopServo();
            commandRates(0, 0);
            return;
        }
    }
    else if (servo == Servo::Park && arrived)
    {
        stopServo();
        commandRates(0, 0);
        SetParked(true);
        LOG_INFO("Mount is parked.");
        return;
    }
    commandRates(rates[0], rates[1]);
}

void SatTrackSim::followCurrentPosition()
{
    double t = now(), alt, az;
    encoderAltAz(t, alt, az);
    horizontalToEquatorial(alt, az, t, targetRA, targetDec);
    targetTime = t;
    targetEquatorial = true;
    startServo(Servo::Follow);
}

bool SatTrackSim::ReadScopeStatus()
{
    busy(SimSettingsNP[SIM_READ_TIME].getValue());
    double t = now();
    model.update(t);
    publishTruth();

    double alt, az, ra, dec;
    encoderAltAz(t, alt, az);
    HorizontalNP[HOR_ALT].setValue(alt);
    HorizontalNP[HOR_AZ].setValue(az);
    HorizontalNP.setState(TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING ? IPS_BUSY : IPS_OK);
    HorizontalNP.apply();

    horizontalToEquatorial(alt, az, t, ra, dec);
    NewRaDec(ra, dec);

    double trueAlt, trueAz, trueRA, trueDec;
    trueAltAz(t, trueAlt, trueAz);
    horizontalToEquatorial(trueAlt, trueAz, t, trueRA, trueDec);
    TruePointingNP[PE_RA].setValue(trueRA);
    TruePointingNP[PE_DEC].setValue(trueDec);
    TruePointingNP.setState(IPS_OK);
    TruePointingNP.apply();
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// INDI commands

bool SatTrackSim::Goto(double ra, double dec)
{
    targetRA = ra;
    targetDec = dec;
    targetTime = now();
    targetEquatorial = true;
    trackAfterSlew = !CoordSP.isSwitchOn("SLEW");
    TrackState = SCOPE_SLEWING;
    char raText[32], decText[32];
    fs_sexa(raText, ra, 2, 3600);
    fs_sexa(decText, dec, 2, 3600);
    LOGF_INFO("Slewing to RA %s Dec %s", raText, decText);
    startServo(Servo::Slew);
    return true;
}

bool SatTrackSim::Sync(double ra, double dec)
{
    // The mount is really pointing at ra/dec: change the encoders, keep where it physically points
    double t = now(), alt, az, trueAlt, trueAz, newAlt, newAz;
    encoderAltAz(t, alt, az);
    trueAltAz(t, trueAlt, trueAz);
    equatorialToHorizontal(ra, dec, t, newAlt, newAz);
    model.setPosition(t, newAlt, newAz);
    SimSettingsNP[SIM_OFFSET_ALT].setValue((trueAlt - newAlt) * 3600);
    SimSettingsNP[SIM_OFFSET_AZ].setValue(wrap180(trueAz - newAz) * 3600);
    SimSettingsNP.apply();
    if (servo == Servo::Follow)
        followCurrentPosition();
    publishTruth();
    LOG_INFO("Synced.");
    ReadScopeStatus();
    return true;
}

bool SatTrackSim::Abort()
{
    if (TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING)
        TrackState = SCOPE_IDLE;
    stopServo();
    manualAlt = manualAz = 0;
    if (TrackState == SCOPE_TRACKING)
        return SetTrackEnabled(true);  // Abort stops motion, not tracking
    commandRates(0, 0);
    return true;
}

bool SatTrackSim::Park()
{
    targetEquatorial = false;
    targetAlt = GetAxis2Park();
    targetAz = GetAxis1Park();
    TrackState = SCOPE_PARKING;
    LOG_INFO("Parking...");
    startServo(Servo::Park);
    return true;
}

bool SatTrackSim::UnPark()
{
    SetParked(false);
    return true;
}

bool SatTrackSim::SetCurrentPark()
{
    double alt, az;
    encoderAltAz(now(), alt, az);
    SetAxis1Park(az);
    SetAxis2Park(alt);
    return true;
}

bool SatTrackSim::SetDefaultPark()
{
    SetAxis1Park(0);
    SetAxis2Park(0);
    return true;
}

bool SatTrackSim::MoveNS(INDI_DIR_NS dir, TelescopeMotionCommand command)
{
    if (TrackState == SCOPE_PARKED)
    {
        LOG_ERROR("Please unpark the mount before issuing any motion commands.");
        return false;
    }
    stopServo();
    manualAlt = command == MOTION_START ? (dir == DIRECTION_NORTH ? 1 : -1) : 0;
    int index = std::max(0, SlewRateSP.findOnSwitchIndex());
    double rate = index >= 3 ? slewRate() : MANUAL_RATES[index];
    double t = now();
    model.update(t);
    if (command == MOTION_STOP && manualAz == 0 && TrackState == SCOPE_TRACKING)
        return SetTrackEnabled(true);
    commandRates(manualAlt * rate, manualAz ? model.axis(MountModel::AZ).target : 0);
    return true;
}

bool SatTrackSim::MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command)
{
    if (TrackState == SCOPE_PARKED)
    {
        LOG_ERROR("Please unpark the mount before issuing any motion commands.");
        return false;
    }
    stopServo();
    manualAz = command == MOTION_START ? (dir == DIRECTION_EAST ? 1 : -1) : 0;
    int index = std::max(0, SlewRateSP.findOnSwitchIndex());
    double rate = index >= 3 ? slewRate() : MANUAL_RATES[index];
    double t = now();
    model.update(t);
    if (command == MOTION_STOP && manualAlt == 0 && TrackState == SCOPE_TRACKING)
        return SetTrackEnabled(true);
    commandRates(manualAlt ? model.axis(MountModel::ALT).target : 0, manualAz * rate);
    return true;
}

bool SatTrackSim::SetTrackMode(uint8_t mode)
{
    // Called only while tracking
    if (mode == TRACK_CUSTOM)
    {
        stopServo();
        return SetTrackRate(TrackRateNP[AXIS_RA].getValue(), TrackRateNP[AXIS_DE].getValue());
    }
    followCurrentPosition();
    return true;
}

bool SatTrackSim::SetTrackRate(double raRate, double deRate)
{
    // Axis rates: RA = azimuth axis, DE = altitude axis, arcsec/s
    busy(SimSettingsNP[SIM_COMMAND_TIME].getValue());
    stopServo();
    commandRates(deRate / 3600, raRate / 3600);
    return true;
}

// Keep the driver busy, as a command on a serial line does: requests wait in the queue meanwhile
void SatTrackSim::busy(double ms)
{
    if (ms > 0)
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(ms * 1000)));
}

bool SatTrackSim::SetTrackEnabled(bool enabled)
{
    manualAlt = manualAz = 0;
    if (!enabled)
    {
        stopServo();
        commandRates(0, 0);
        return true;
    }
    if (TrackModeSP.findOnSwitchIndex() == TRACK_CUSTOM)
        return SetTrackRate(TrackRateNP[AXIS_RA].getValue(), TrackRateNP[AXIS_DE].getValue());
    followCurrentPosition();
    return true;
}

bool SatTrackSim::ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n)
{
    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0)
    {
        if (TrackRateNP.isNameMatch(name) && allowReversal())
        {
            // As the base class, without refusing to reverse a rate while tracking
            TrackRateNP.update(values, names, n);
            TrackRateNP.setState(IPS_OK);
            if (TrackState == SCOPE_TRACKING && TrackModeSP.findOnSwitchIndex() == TRACK_CUSTOM)
                SetTrackRate(TrackRateNP[AXIS_RA].getValue(), TrackRateNP[AXIS_DE].getValue());
            TrackRateNP.apply();
            return true;
        }
        if (HorizontalNP.isNameMatch(name))
        {
            if (TrackState == SCOPE_PARKED)
            {
                LOG_ERROR("Please unpark the mount first.");
                HorizontalNP.setState(IPS_ALERT);
                HorizontalNP.apply();
                return false;
            }
            double alt = HorizontalNP[HOR_ALT].getValue(), az = HorizontalNP[HOR_AZ].getValue();
            for (int i = 0; i < n; i++)
            {
                if (strcmp(names[i], "ALT") == 0)
                    alt = values[i];
                else if (strcmp(names[i], "AZ") == 0)
                    az = values[i];
            }
            targetEquatorial = false;
            targetAlt = alt;
            targetAz = az;
            TrackState = SCOPE_SLEWING;
            LOGF_INFO("Slewing to Alt %.4f Az %.4f", alt, az);
            startServo(Servo::Slew);
            HorizontalNP.setState(IPS_BUSY);
            HorizontalNP.apply();
            return true;
        }
        if (SimSettingsNP.isNameMatch(name))
        {
            double t = now();
            SimSettingsNP.update(values, names, n);
            model.update(t);
            model.setAcceleration(t, SimSettingsNP[SIM_ACCELERATION].getValue());
            model.rateDelay = SimSettingsNP[SIM_RATE_DELAY].getValue() / 1000;
            model.rateStepArcsec = SimSettingsNP[SIM_RATE_STEP].getValue();
            SimSettingsNP.setState(IPS_OK);
            SimSettingsNP.apply();
            publishTruth();
            return true;
        }
        if (SimPositionNP.isNameMatch(name))
        {
            SimPositionNP.update(values, names, n);
            model.setPosition(now(), SimPositionNP[POS_ALT].getValue(), SimPositionNP[POS_AZ].getValue());
            if (servo == Servo::Follow)
                followCurrentPosition();
            SimPositionNP.setState(IPS_OK);
            SimPositionNP.apply();
            publishTruth();
            ReadScopeStatus();
            return true;
        }
    }
    return INDI::Telescope::ISNewNumber(dev, name, values, names, n);
}

bool SatTrackSim::ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n)
{
    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0 && SimOptionsSP.isNameMatch(name))
    {
        SimOptionsSP.update(states, names, n);
        SimOptionsSP.setState(IPS_OK);
        SimOptionsSP.apply();
        return true;
    }
    return INDI::Telescope::ISNewSwitch(dev, name, states, names, n);
}
