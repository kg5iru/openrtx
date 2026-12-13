/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "hwconfig.h"
#include <pthread.h>
#include "core/ui.h"
#include "core/state.h"
#include "core/threads.h"
#include "core/graphics.h"
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "interfaces/radio.h"
#include "core/event.h"
#include "rtx/rtx.h"
#include <string.h>
#include "core/utils.h"
#include "core/input.h"
#include "core/backup.h"
#include "core/gps.h"
#include "core/voicePrompts.h"
#include "core/log.h"
#include "core/cat.h"
#include "core/messages.h"
#include "protocols/M17/MessageSource.h"
#include "core/beeps.h"

#if defined(PLATFORM_TTWRPLUS)
#include "pmu.h"
#endif

#ifdef CONFIG_DMR_CS7000
#include "drivers/baseband/dmr_diag_CS7000.h"
#endif

/* Mutex for concurrent access to RTX state variable */
pthread_mutex_t rtx_mutex;

/**
 * \internal Thread managing user input and UI
 */
void *ui_threadFunc(void *arg)
{
    (void)arg;

    kbd_msg_t kbd_msg;
    rtxStatus_t rtx_cfg = { 0 };
    bool sync_rtx = true;
    long long time = 0;

    #if defined(CONFIG_MESSAGES)
    messages_init();
    #endif

    #if defined(CONFIG_M17_SMS)
    messages_registerSource(&m17_sms_src);
    #endif

    // Load initial state and update the UI
    ui_saveState();
    ui_updateGUI();

    // Keep the splash screen for one second  before rendering the new UI screen
    sleepFor(1u, 0u);
    gfx_render();

    while (state.devStatus != SHUTDOWN) {
        time = getTick();

        if (input_scanKeyboard(&kbd_msg)) {
            ui_pushEvent(EVENT_KBD, kbd_msg.value);
        }

        pthread_mutex_lock(&state_mutex);   // Lock r/w access to radio state
        ui_updateFSM(&sync_rtx);            // Update UI FSM
        ui_saveState();                     // Save local state copy
        pthread_mutex_unlock(&state_mutex); // Unlock r/w access to radio state

        vp_tick(); // continue playing voice prompts in progress if any.

        #if defined(CONFIG_MESSAGES)
        if(messages_task(state.channel.mode) > 0)
            vp_beep(BEEP_NEW_MESSAGE, LONG_BEEP);
        #endif

        // If synchronization needed take mutex and update RTX configuration
        if (sync_rtx) {
            pthread_mutex_lock(&rtx_mutex);
            rtx_cfg.opMode = state.channel.mode;
            rtx_cfg.bandwidth = state.channel.bandwidth;
            rtx_cfg.rxFrequency = state.channel.rx_frequency;
            rtx_cfg.txFrequency = state.channel.tx_frequency;
            rtx_cfg.txPower     = state.channel.power;
            rtx_cfg.sqlLevel    = state.channel.sqlLevel;
            rtx_cfg.rxToneEn    = state.channel.fm.rxToneEn;
            rtx_cfg.rxTone      = ctcss_tone[state.channel.fm.rxTone];
            rtx_cfg.txToneEn    = state.channel.fm.txToneEn;
            rtx_cfg.txTone      = ctcss_tone[state.channel.fm.txTone];
            rtx_cfg.toneEn      = state.tone_enabled;

            // Hard channel TX lockout: rx-only channels block all transmission.
            // PTT gate: additionally blocked when the UI is outside VFO/MEM screens.
            rtx_cfg.txDisable  = state.channel.rx_only;
            rtx_cfg.pttDisable = state.channel.rx_only || state.pttDisable;

            // Copy new M17 CAN, source and destination addresses
            rtx_cfg.m17_can = state.channel.m17_can;
            rtx_cfg.canRxEn = state.settings.m17_can_rx;
            strncpy(rtx_cfg.source_address, state.settings.callsign, 10);
            strncpy(rtx_cfg.destination_address, state.channel.m17_dest, 10);
#if defined(CONFIG_P25)
            // Copy new P25 NAC, IDs, level and options
            rtx_cfg.p25Nac = state.settings.p25_nac;
            rtx_cfg.p25SrcId = state.settings.p25_srcId;
            rtx_cfg.p25DstId = state.settings.p25_dstId;
            rtx_cfg.p25TxLevel = state.settings.p25_tx_level;
            rtx_cfg.p25Preamble = state.settings.p25_preamble;
            rtx_cfg.p25TxInvert = state.settings.p25_tx_invert;
            rtx_cfg.p25RxInvert = state.settings.p25_rx_invert;
            rtx_cfg.p25DstCheck = state.settings.p25_dst_check;
#endif

            #ifdef CONFIG_DMR_CS7000
            rtx_cfg.dmrColourCode  = settings_dmrColourCode(&state.settings);
            rtx_cfg.dmrRxTalkgroup = state.settings.dmr_rxTg;
            rtx_cfg.dmrTimeslot    = settings_dmrTimeslot(&state.settings);
            rtx_cfg.dmrRadioId     = state.settings.dmr_id;
            rtx_cfg.dmrMicGain     = settings_dmrMicGainStep(&state.settings);
            rtx_cfg.dmrPrivateId   = state.settings.dmr_privId;
            rtx_cfg.dmrTalkerAlias = (state.settings.dmr_taOff == 0);
            rtx_cfg.dmrMonitor     = settings_dmrMonitor(&state.settings);
            rtx_cfg.dmrAprsId      = state.settings.dmr_aprsId;
            rtx_cfg.dmrAprsPtt     = (state.settings.dmr_aprsPtt != 0);
            rtx_cfg.dmrAprsInterval =
                settings_dmrAprsIntervalSec(state.settings.dmr_aprsInterval);
            #endif
            #ifdef CONFIG_YSF_CS7000
            memset(rtx_cfg.ysfDest, 0, sizeof(rtx_cfg.ysfDest));
            strncpy(rtx_cfg.ysfDest, state.settings.ysf_dest, 10);
            rtx_cfg.ysfTxDgid = settings_ysfDgid(state.settings.ysf_txDgid);
            rtx_cfg.ysfRxDgid = settings_ysfDgid(state.settings.ysf_rxDgid);
            #endif
            #if defined(CONFIG_YSF_CS7000) && defined(CONFIG_P25)
            rtx_cfg.ysfTxVw = (state.settings.ysf_txVw == 1);
            #endif
            #ifdef CONFIG_NXDN_CS7000
            rtx_cfg.nxdnRan = settings_nxdnRan(&state.settings);
            rtx_cfg.nxdnId  = settings_nxdnId(&state.settings);
            rtx_cfg.nxdnTg  = settings_nxdnTg(&state.settings);
            #endif
            #ifdef CONFIG_SPK_GAIN
            rtx_cfg.spkGain = settings_spkGain(&state.settings);
            rtx_cfg.voiceGain = settings_voiceGain(&state.settings);
            #endif

            pthread_mutex_unlock(&rtx_mutex);

            rtx_configure(&rtx_cfg);
            sync_rtx = false;
        }

        // Update UI and render on screen, if necessary
        if (ui_updateGUI() == true) {
            gfx_render();
        }

        // 40Hz update rate for keyboard and UI
        time += 25;
        sleepUntil(time);
    }

    ui_terminate();
    gfx_terminate();

    #if defined(CONFIG_MESSAGES)
    messages_terminate();
    #endif

    return NULL;
}

/**
 * \internal Thread managing the device and update the global state variable.
 */
void *main_thread(void *arg)
{
    (void)arg;

    long long time = 0;

#if defined(CONFIG_GPS)
    const struct gpsDevice *gps = platform_initGps();
    if (gps != NULL)
        state.gpsDetected = true;
#endif

    while (state.devStatus != SHUTDOWN) {
        time = getTick();

#if defined(PLATFORM_TTWRPLUS)
        pmu_handleIRQ();
#endif

        // Check if power off is requested
        pthread_mutex_lock(&state_mutex);
        if (platform_pwrButtonStatus() == false)
            state.devStatus = SHUTDOWN;
        pthread_mutex_unlock(&state_mutex);

// Run GPS task
#if defined(CONFIG_GPS)
        gps_task(gps);
#endif

        // Run state update task
        state_task();

        // Run this loop once every 5ms
        time += 5;
        sleepUntil(time);
    }

    return NULL;
}

/**
 * \internal Thread for RTX management.
 */
void *rtx_threadFunc(void *arg)
{
    (void)arg;

    rtx_init(&rtx_mutex);

    while (state.devStatus == RUNNING) {
        rtx_task();
        #ifdef CONFIG_DMR_CS7000
        // Started by the first DMR transmission: a stall of this thread
        // resets the radio (see dmr_diag_CS7000.h)
        dmrDiag_kickWatchdog();
        #endif
    }

    rtx_terminate();
    #ifdef CONFIG_DMR_CS7000
    dmrDiag_kickWatchdog();
    #endif

    return NULL;
}

#ifdef CONFIG_CAT
/**
 * \internal CAT thread: answers the CAT commands of a computer.  Normal
 * priority, so that answers come within the few hundred milliseconds CAT
 * programs wait for them.
 */
static void *cat_threadFunc(void *arg)
{
    (void) arg;

    while(state.devStatus != SHUTDOWN)
    {
        cat_task(getTick());
        sleepFor(0u, 5u);
    }

    return NULL;
}
#endif

#ifdef CONFIG_RTXLINK_LOG
/**
 * \internal Log thread: formats queued log records and sends them over
 * rtxlink. Lowest priority, so it only runs when the radio is idle.
 */
static void *log_threadFunc(void *arg)
{
    (void) arg;

    while(state.devStatus != SHUTDOWN)
    {
        log_task();
        sleepFor(0u, 5u);
    }

    // Give the last records a chance to leave
    log_task();

    return NULL;
}
#endif

/**
 * \internal This function creates all the system tasks and mutexes.
 */
void create_threads()
{
    // Create RTX state mutex
    pthread_mutex_init(&rtx_mutex, NULL);

    // Create rtx radio thread
    pthread_attr_t rtx_attr;
    pthread_attr_init(&rtx_attr);

#ifndef __ZEPHYR__
    pthread_attr_setstacksize(&rtx_attr, RTX_THREAD_STKSIZE);
#else
    void *rtx_thread_stack = malloc(RTX_THREAD_STKSIZE * sizeof(uint8_t));
    pthread_attr_setstack(&rtx_attr, rtx_thread_stack, RTX_THREAD_STKSIZE);
#endif

#ifdef _MIOSIX
    // Max priority for RTX thread when running with miosix rtos
    struct sched_param param;
    param.sched_priority = THREAD_PRIO_HIGH;
    pthread_attr_setschedparam(&rtx_attr, &param);
#endif

    pthread_t rtx_thread;
    pthread_create(&rtx_thread, &rtx_attr, rtx_threadFunc, NULL);

    // Create UI thread
    pthread_attr_t ui_attr;
    pthread_attr_init(&ui_attr);

#ifndef __ZEPHYR__
    pthread_attr_setstacksize(&ui_attr, UI_THREAD_STKSIZE);
#else
    void *ui_thread_stack = malloc(UI_THREAD_STKSIZE * sizeof(uint8_t));
    pthread_attr_setstack(&ui_attr, ui_thread_stack, UI_THREAD_STKSIZE);
#endif

    pthread_t ui_thread;
    pthread_create(&ui_thread, &ui_attr, ui_threadFunc, NULL);

    #ifdef CONFIG_RTXLINK_LOG
    pthread_attr_t log_attr;
    pthread_attr_init(&log_attr);
    pthread_attr_setstacksize(&log_attr, LOG_THREAD_STKSIZE);

    #ifdef _MIOSIX
    struct sched_param log_param;
    log_param.sched_priority = THREAD_PRIO_LOW;
    pthread_attr_setschedparam(&log_attr, &log_param);
    #endif

    pthread_t log_thread;
    pthread_create(&log_thread, &log_attr, log_threadFunc, NULL);
    #endif

    #ifdef CONFIG_CAT
    pthread_attr_t cat_attr;
    pthread_attr_init(&cat_attr);
    pthread_attr_setstacksize(&cat_attr, CAT_THREAD_STKSIZE);

    #ifdef _MIOSIX
    struct sched_param cat_param;
    cat_param.sched_priority = THREAD_PRIO_NORMAL;
    pthread_attr_setschedparam(&cat_attr, &cat_param);
    #endif

    pthread_t cat_thread;
    pthread_create(&cat_thread, &cat_attr, cat_threadFunc, NULL);
    #endif
}
