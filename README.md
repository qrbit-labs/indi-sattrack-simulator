# SatTrack Mount Simulator (INDI)

An INDI driver that simulates an alt-az mount steered the way satellite tracking needs: continuous, signed rates on
both axes. INDI's own telescope simulator can't do this: in alt-az mode it moves only the azimuth axis with custom
rates and ignores negative rates. This driver behaves like the Celestron driver with custom axis rates
([indilib/indi#2591](https://github.com/indilib/indi/pull/2591)) that
[OpenPOGS](https://github.com/qrbit-labs/openpogs) uses to track satellites. It is built on INDI's `INDI::Telescope`
base class, so it behaves like any INDI mount driver (KStars/Ekos, other clients, and the CCD simulator, which draws
its star field where this mount points).

OpenPOGS uses it to test its INDI support and to run whole simulated passes through `indiserver`.

## Build

Needs INDI 2's development files and CMake; tested with INDI 2.2.6. On Ubuntu, Ubuntu's own `libindi-dev` is INDI
1.9, too old: install INDI from its PPA instead (built for the latest Ubuntu release):

    sudo add-apt-repository ppa:mutlaqja/ppa
    sudo apt install libindi-dev libnova-dev cmake

Then:

    cmake -B build
    cmake --build build
    ctest --test-dir build          # Tests of the motion model

Optionally `sudo cmake --install build` installs `indi_sattrack_simulator` and its KStars driver entry.

## Run

    indiserver ./build/indi_sattrack_simulator indi_simulator_ccd

The device is called `SatTrack Mount Simulator`. To have INDI's CCD simulator follow it, set the CCD's
`ACTIVE_DEVICES.ACTIVE_TELESCOPE` to `SatTrack Mount Simulator`.

## How it is steered

Custom tracking, as in INDI's standard properties, but with **axis** rates:

1. `TELESCOPE_TRACK_MODE` = `TRACK_CUSTOM`
2. `TELESCOPE_TRACK_RATE`: `TRACK_RATE_RA` = azimuth axis rate, `TRACK_RATE_DE` = altitude axis rate, arcseconds per
   second, signed, at most 16384 (about 4.55°/s). Rates are rounded to 0.25″/s (`SIM_SETTINGS.RATE_STEP`), like the
   NexStar protocol's 16-bit rate commands.
3. `TELESCOPE_TRACK_STATE` = `TRACK_ON`

INDI's base class refuses to reverse a rate while tracking ("Cannot reverse tracking while tracking is engaged"); a
client switches tracking off, sets the rate and switches tracking on again. `SIM_OPTIONS.ALLOW_REVERSAL` lifts this
restriction, to test drivers that allow reversals.

Also: GoTo by RA/Dec (`EQUATORIAL_EOD_COORD`, then tracking at the sidereal, solar or lunar rate) or by alt/az
(`HORIZONTAL_COORD`), Abort, Park/Unpark (park position alt/az, default 0/0), manual motion (N/S = altitude,
E/W = azimuth), Sync.

## Properties

| Property | What it is |
|---|---|
| `HORIZONTAL_COORD` | Encoder position (ALT, AZ degrees, azimuth from north through east), sent every `POLLING_PERIOD` (default 1 s, like real drivers). Writable: GoTo alt/az. |
| `EQUATORIAL_EOD_COORD` | Encoder position as RA/Dec of date. |
| `EQUATORIAL_PE` | True pointing as RA/Dec of date: the encoders plus the simulated misalignment. INDI's CCD simulator draws its stars here. |
| `SIM_SETTINGS` | `ACCELERATION` (°/s², 0 = rate changes at once), `RATE_DELAY_MS` (time before a rate command takes effect), `RATE_STEP` (″/s), `SKY_OFFSET_ALT`/`SKY_OFFSET_AZ` (misalignment, ″ of altitude and azimuth angle), `SLEW_RATE` (GoTo speed, °/s), `COMMAND_TIME_MS` and `READ_TIME_MS` (time the driver is busy for each rate command and position read, as on a serial line: 70 and 130 emulate a Celestron). |
| `SIM_OPTIONS` | `ALLOW_REVERSAL`; `USE_CLIENT_TIME` (RA/Dec for the time clients send in `TIME_UTC`, see below). |
| `SIM_POSITION` | Puts the axes at ALT/AZ at once (for setting up tests). |
| `SIM_TRUTH` | The exact motion, for tests: the start `TIME` (POSIX seconds) of the current motion segment, the axes' position (`ALT`, `AZ`) and rate (`ALT_RATE`, `AZ_RATE`) then, the commanded rates (`ALT_TARGET_RATE`, `AZ_TARGET_RATE`), `ACCELERATION` and the misalignment (`OFFSET_ALT`, `OFFSET_AZ`), all in degrees. Sent whenever the motion changes. |

From a segment, the position at time t is exact: each axis changes from its rate to its commanded rate at the
acceleration (or at once if it is 0), then moves at the commanded rate. `axis_model.h` has the model.

Times come from the computer's clock, and RA/Dec use the location in `GEOGRAPHIC_COORD`. With
`SIM_OPTIONS.USE_CLIENT_TIME` on, RA/Dec (`EQUATORIAL_EOD_COORD`, `EQUATORIAL_PE`, GoTo by RA/Dec) are for the time a
client last sent in `TIME_UTC` instead, running on from there: for a planetarium such as KStars running at a
simulated time (it sends its time when the mount connects), so that it draws the telescope in the right place. The
motion and `SIM_TRUTH` always use the computer's clock. `TIME_UTC` has whole seconds, which is 15″ of sky rotation.

## Files

| File | |
|---|---|
| `axis_model.h/.cpp` | Motion model of the two axes (no INDI): rates, acceleration, command delay, rate step and limit, all exact. |
| `sattrack_simulator.h/.cpp` | The INDI driver. |
| `tests/test_axis_model.cpp` | Tests of the motion model (ctest). |
| `indi_sattrack_simulator.xml` | KStars driver list entry. |

OpenPOGS tests the driver from Python (`tests/test_indi.py`, `TestSatTrackSimulator`, with `INDI_SATTRACK_SIM` set
to the built driver) and runs a closed-loop satellite pass through it
(`tests/regression/closed_loop_sim.py --mount indi-server`).

## License

Copyright 2026 QRBIT. Author: Nikolaos Karampitsos (QRBIT).

The SatTrack Mount Simulator is free software: you can redistribute it and/or modify it under the terms of the
[GNU Lesser General Public License](LICENSE) as published by the Free Software Foundation, either version 2.1 of the
License, or (at your option) any later version, like INDI's library.
