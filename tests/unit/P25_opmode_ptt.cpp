/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "emulator.h"
#include "rtx/OpMode_P25.hpp"
#include "rtx/rtx.h"

/*
 * Drives the OpMode_P25 state machine on the Linux platform. PTT is the
 * emulator_state.PTTstatus flag read by platform_getPttStatus(). The RX
 * baseband comes from /tmp/baseband.raw, the path set in audio_linux.c: the
 * demodulator needs it to open its input stream.
 */

static const char *BASEBAND_FILE = "/tmp/baseband.raw";
static constexpr size_t BASEBAND_SAMPLES = 1024;

/*
 * Provides the baseband file for the duration of a test. A file already
 * there is left alone, as the emulator may be using it; a file created here
 * is removed afterwards.
 */
class BasebandFile
{
public:
    BasebandFile()
    {
        FILE *fp = fopen(BASEBAND_FILE, "rb");
        if (fp != NULL) {
            fclose(fp);
            return;
        }

        int16_t zeros[BASEBAND_SAMPLES] = { 0 };

        fp = fopen(BASEBAND_FILE, "wb");
        REQUIRE(fp != NULL);
        created = true;
        REQUIRE(fwrite(zeros, sizeof(int16_t), BASEBAND_SAMPLES, fp)
                == BASEBAND_SAMPLES);
        fclose(fp);
    }

    ~BasebandFile()
    {
        if (created)
            remove(BASEBAND_FILE);
    }

private:
    bool created = false;
};

static void initStatus(rtxStatus_t *status)
{
    memset(status, 0x00, sizeof(rtxStatus_t));
    status->opMode = OPMODE_P25;
    status->opStatus = OFF;
}

// Statically allocated, as in rtx.cpp
static OpMode_P25 p25;

TEST_CASE("P25 OpMode: PTT with PTT disabled stays in RX", "[p25][rtx]")
{
    BasebandFile baseband;
    rtxStatus_t status;

    initStatus(&status);
    emulator_state.PTTstatus = false;
    p25.enable();

    p25.update(&status, true);
    REQUIRE(status.opStatus == RX);

    // PTT pressed while the UI is in a menu
    status.pttDisable = 1;
    emulator_state.PTTstatus = true;
    for (int i = 0; i < 3; i++) {
        p25.update(&status, false);
        REQUIRE(status.opStatus == RX);
    }

    // PTT released, then back to the main screen
    emulator_state.PTTstatus = false;
    status.pttDisable = 0;
    p25.update(&status, false);
    REQUIRE(status.opStatus == RX);

    p25.disable();
}

TEST_CASE("P25 OpMode: OFF state goes back to RX when TX cannot start",
          "[p25][rtx]")
{
    BasebandFile baseband;
    rtxStatus_t status;

    initStatus(&status);
    emulator_state.PTTstatus = false;
    p25.enable();

    p25.update(&status, true);
    REQUIRE(status.opStatus == RX);

    SECTION("PTT gate closed before TX starts")
    {
        emulator_state.PTTstatus = true;
        p25.update(&status, false);
        REQUIRE(status.opStatus == OFF);

        status.pttDisable = 1;
        p25.update(&status, false);
        REQUIRE(status.opStatus == RX);
    }

    SECTION("PTT released before TX starts")
    {
        emulator_state.PTTstatus = true;
        p25.update(&status, false);
        REQUIRE(status.opStatus == OFF);

        emulator_state.PTTstatus = false;
        p25.update(&status, false);
        REQUIRE(status.opStatus == RX);
    }

    p25.update(&status, false);
    REQUIRE(status.opStatus == RX);

    emulator_state.PTTstatus = false;
    p25.disable();
}
