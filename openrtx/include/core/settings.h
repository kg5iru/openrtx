/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef SETTINGS_H
#define SETTINGS_H

#include "hwconfig.h"
#include <stdbool.h>

/**
 * \file
 * This file contains the definition for the device settings data structure and
 * the functions to load/save its content from non-volatile memory.
 *
 * Settings are saved alternately across two partitions using an A/B partitions
 * scheme to ensure that there is always a valid copy of the settings on the
 * device. If an error occurs during the save, or if the latest copy gets
 * corruptes, there is at lease one previous copy stored in the other
 * partition.
 */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    TIMER_OFF =  0,
    TIMER_5S  =  1,
    TIMER_10S =  2,
    TIMER_15S =  3,
    TIMER_20S =  4,
    TIMER_25S =  5,
    TIMER_30S =  6,
    TIMER_1M  =  7,
    TIMER_2M  =  8,
    TIMER_3M  =  9,
    TIMER_4M  = 10,
    TIMER_5M  = 11,
    TIMER_15M = 12,
    TIMER_30M = 13,
    TIMER_45M = 14,
    TIMER_1H  = 15
}
display_timer_t;

struct oldSettings
{
    uint8_t brightness;           // Display brightness
    uint8_t contrast;             // Display contrast
    uint8_t sqlLevel;             // Squelch level
    uint8_t voxLevel;             // Vox level
    int8_t  utc_timezone;         // Timezone, in units of half hours
    bool    gps_enabled;          // GPS active
    char    callsign[10];         // Plaintext callsign
    uint8_t display_timer   : 4,  // Standby timer
            m17_can         : 4;  // M17 CAN
    uint8_t vpLevel         : 3,  // Voice prompt level
            vpPhoneticSpell : 1,  // Phonetic spell enabled
            macroMenuLatch  : 1,  // Automatic latch of macro menu
            _reserved       : 3;
    bool    m17_can_rx;           // Check M17 CAN on RX
    char    m17_dest[10];         // M17 destination
    bool    showBatteryIcon;      // Battery display true: icon, false: percentage
    bool    gpsSetTime;           // Use GPS to ajust RTC time
    char    M17_meta_text[53];    // M17 Meta Text to send
    /*
     * CS7000-PLUS all-mode builds stored their fields here, after the
     * upstream ones: kept so that state_init() can migrate them.
     */
#ifdef CONFIG_DMR_CS7000
    uint8_t dmr_cc;               // DMR colour code + 1, 0 = not set (1)
    uint32_t dmr_rxTg;            // DMR talkgroup to receive, 0 = all
    uint8_t dmr_ts;               // DMR timeslot to receive, 0 = any, 1 or 2
    uint32_t dmr_id;              // Own DMR radio ID, 0 = not set (no TX)
    uint8_t dmr_micGain;          // DMR mic gain step + 1, 0 = not set (0 dB)
    uint32_t dmr_privId;          // DMR private call target, 0 = group calls
    uint8_t dmr_taOff;            // 1 = don't send the DMR talker alias
    uint8_t dmr_monitor;          // DMR monitor: 0 off, 1 own TS, 2 any TS
    uint32_t dmr_aprsId;          // DMR GPS/APRS destination, 0 = off
    uint8_t dmr_aprsPtt;          // 1 = send the position after each TX
    uint8_t dmr_aprsInterval;     // DMR APRS beacon interval index, 0 = off
#endif
#ifdef CONFIG_P25
    // After the DMR fields, so that a record saved by a DMR build keeps them
    uint8_t p25_preamble;         // P25 TX preamble option, bring-up aid
    uint8_t p25_tx_level;         // P25 TX BB level
    uint32_t p25_srcId;           // P25 Source ID (DMR ID)
    uint32_t p25_dstId;           // P25 Destination ID (DMR ID or TG)
    uint16_t p25_nac;             // P25 NAC
    uint8_t p25_rx_invert : 1,    // P25 RX signal invert
            p25_tx_invert : 1,    // P25 TX signal invert
            p25_dst_check : 1;    // Check P25 destination ID on RX
#endif
#ifdef CONFIG_YSF_CS7000
    char    ysf_dest[10];         // YSF destination callsign, empty = all
    uint8_t ysf_txDgid;           // YSF DG-ID sent, 0..99
    uint8_t ysf_rxDgid;           // YSF DG-ID received, 0 = all, 1..99
#endif
#if defined(CONFIG_YSF_CS7000) && defined(CONFIG_P25)
    uint8_t ysf_txVw;             // 1 = YSF voice full rate (VW), 0 = DN
#endif
#ifdef CONFIG_NXDN_CS7000
    uint8_t nxdn_ran;             // NXDN RAN, 0 = any (sent as 0), 1..63
    uint16_t nxdn_id;             // Own NXDN unit ID, 0 = not set (no TX)
    uint16_t nxdn_tg;             // NXDN talkgroup called, 0 = not set (10)
#endif
#ifdef CONFIG_SPK_GAIN
    uint8_t spk_gain;             // Speaker gain step, 0 = not set (default)
    uint8_t voice_gain;           // Digital voice gain step + 1, 0 = default
#endif
}
__attribute__((packed));

typedef struct oldSettings settings_t;

/**
 * Device settings data structure.
 *
 * Updating the data structure MUST be done according to the following rules:
 * - obsolete fields are never removed;
 * - new fields have to be added at the end of the structure;
 * - for entries requiring less than 8 bits, use bitfields;
 * - do not use bool for true/false settings entries.
 */
struct settings
{
    uint8_t  brightness;           ///< Display brightness
    uint8_t  contrast;             ///< Display contrast
    uint8_t  voxLevel;             ///< Vox level
    int8_t   utc_timezone;         ///< Timezone, in units of half hours
    char     callsign[12];         ///< Plaintext callsign
    uint32_t display_timer   : 4,  ///< Standby timer
             vpLevel         : 3,  ///< Voice prompt level
             vpPhoneticSpell : 1,  ///< Phonetic spell enabled
             macroMenuLatch  : 1,  ///< Automatic latch of macro menu
             gps_enabled     : 1,  ///< GPS active
             gpsSetTime      : 1,  ///< Use GPS to ajust RTC time
             m17_can_rx      : 1,  ///< Check M17 CAN on RX
             showBatteryIcon : 1,  ///< Battery display true: icon, false: percentage
             _reserved       : 19; ///< Reserved for future use, keep set to 0
    /*
     * CS7000-PLUS all-mode fields.  A record saved without them (a build
     * with other options, or upstream OpenRTX) reads them back from
     * default_settings, and the accessors below take 0 or erased flash
     * (0xFF) as not set.
     */
#ifdef CONFIG_DMR_CS7000
    uint8_t dmr_cc;               // DMR colour code + 1, 0 = not set (1)
    uint32_t dmr_rxTg;            // DMR talkgroup to receive, 0 = all
    uint8_t dmr_ts;               // DMR timeslot to receive, 0 = any, 1 or 2
    uint32_t dmr_id;              // Own DMR radio ID, 0 = not set (no TX)
    uint8_t dmr_micGain;          // DMR mic gain step + 1, 0 = not set (0 dB)
    uint32_t dmr_privId;          // DMR private call target, 0 = group calls
    uint8_t dmr_taOff;            // 1 = don't send the DMR talker alias
    uint8_t dmr_monitor;          // DMR monitor: 0 off, 1 own TS, 2 any TS
    uint32_t dmr_aprsId;          // DMR GPS/APRS destination, 0 = off
    uint8_t dmr_aprsPtt;          // 1 = send the position after each TX
    uint8_t dmr_aprsInterval;     // DMR APRS beacon interval index, 0 = off
#endif
#ifdef CONFIG_P25
    // After the DMR fields, so that a record saved by a DMR build keeps them
    uint8_t p25_preamble;         // P25 TX preamble option, bring-up aid
    uint8_t p25_tx_level;         // P25 TX BB level
    uint32_t p25_srcId;           // P25 Source ID (DMR ID)
    uint32_t p25_dstId;           // P25 Destination ID (DMR ID or TG)
    uint16_t p25_nac;             // P25 NAC
    uint8_t p25_rx_invert : 1,    // P25 RX signal invert
            p25_tx_invert : 1,    // P25 TX signal invert
            p25_dst_check : 1;    // Check P25 destination ID on RX
#endif
#ifdef CONFIG_YSF_CS7000
    char    ysf_dest[10];         // YSF destination callsign, empty = all
    uint8_t ysf_txDgid;           // YSF DG-ID sent, 0..99
    uint8_t ysf_rxDgid;           // YSF DG-ID received, 0 = all, 1..99
#endif
#if defined(CONFIG_YSF_CS7000) && defined(CONFIG_P25)
    uint8_t ysf_txVw;             // 1 = YSF voice full rate (VW), 0 = DN
#endif
#ifdef CONFIG_NXDN_CS7000
    uint8_t nxdn_ran;             // NXDN RAN, 0 = any (sent as 0), 1..63
    uint16_t nxdn_id;             // Own NXDN unit ID, 0 = not set (no TX)
    uint16_t nxdn_tg;             // NXDN talkgroup called, 0 = not set (10)
#endif
#ifdef CONFIG_SPK_GAIN
    uint8_t spk_gain;             // Speaker gain step, 0 = not set (default)
    uint8_t voice_gain;           // Digital voice gain step + 1, 0 = default
#endif
}
__attribute__((packed));

#ifdef CONFIG_P25
// P25 TX preamble options: field-test/bring-up aid. The Kenwood options
// are an official fielded configuration (+3,+3,-3,-3, 144 or 255
// repetitions), TIA is the alternating +-3 preamble, MMDVM the repeated
// 0x77 octets and the sweep visits all four levels.
enum p25_preamble_t
{
    P25_PREAMBLE_TIA180 = 0,
    P25_PREAMBLE_MMDVM,
    P25_PREAMBLE_KENWOOD_SHORT,
    P25_PREAMBLE_KENWOOD_LONG,
    P25_PREAMBLE_SWEEP_SHORT,
    P25_PREAMBLE_SWEEP_LONG,
    P25_PREAMBLE_NUM
};
#endif


static const struct settings default_settings =
{
    100,                          // Brightness
#ifdef CONFIG_SCREEN_CONTRAST
    CONFIG_DEFAULT_CONTRAST,      // Contrast
#else
    255,                          // Contrast
#endif
    0,                            // Vox level
    0,                            // UTC Timezone
    "N0CALL",                     // Default callsign
    TIMER_30S,                    // 30 seconds
    0,                            // Voice prompts off
    false,                        // Phonetic spell off
    true,                         // Automatic latch of macro menu enabled
    false,                        // GPS disabled
    false,                        // Don't update RTC with GPS
    false,                        // Do not check M17 CAN on RX
    false,                        // No battery icon
    0,                            // not used
#ifdef CONFIG_DMR_CS7000
    0,                            // DMR colour code not set (1)
    0,                            // Receive all DMR talkgroups
    0,                            // Receive either DMR timeslot
    0,                            // DMR radio ID not set
    0,                            // DMR mic gain not set (0 dB)
    0,                            // DMR group calls
    0,                            // Send the DMR talker alias
    0,                            // DMR monitor off
    0,                            // DMR APRS off
    0,                            // No DMR APRS after TX
    0,                            // No DMR APRS beacon
#endif
#ifdef CONFIG_P25
    P25_PREAMBLE_KENWOOD_SHORT,   // Default P25 TX preamble: official Kenwood
                                  // configuration, +3,+3,-3,-3 x 144 (120 ms)
    166,                          // Default P25 TX BB level: 96 counts/step;
                                  // on-air calibration of the CS7000P
                                  // (HR_C6000 LINE_IN, deviation coefficient
                                  // 0x25) gives 10.8 Hz per step, so 166 =
                                  // +-1800 Hz outer deviation (TIA-102)
    0,                            // Empty P25 Source ID
    0,                            // Empty P25 Destination ID
    293,                          // Default P25 NAC
    1,                            // P25 RX invert
    0,                            // P25 TX invert
    0,                            // Check P25 destination ID on RX
#endif
#ifdef CONFIG_YSF_CS7000
    "",                           // YSF call to all
    0,                            // YSF DG-ID 0
    0,                            // Receive every YSF DG-ID
#endif
#if defined(CONFIG_YSF_CS7000) && defined(CONFIG_P25)
    0,                            // YSF DN (V/D mode 2)
#endif
#ifdef CONFIG_NXDN_CS7000
    0,                            // Any NXDN RAN
    0,                            // NXDN ID not set
    0,                            // NXDN talkgroup not set
#endif
#ifdef CONFIG_SPK_GAIN
    0,                            // Speaker gain not set (default)
    0,                            // Digital voice gain not set (default)
#endif
};

#ifdef CONFIG_DMR_CS7000
/*
 * The DMR fields were added at the end of struct settings: settings saved
 * by an older build read back with them zeroed, so the colour code is stored plus
 * one and zero means the usual default of 1.
 */
static inline uint8_t settings_dmrColourCode(const struct settings *s)
{
    return (s->dmr_cc == 0) ? 1 : ((s->dmr_cc - 1) & 0x0F);
}

static inline void settings_setDmrColourCode(struct settings *s, uint8_t cc)
{
    s->dmr_cc = (cc & 0x0F) + 1;
}

/*
 * DMR microphone gain, in 3 dB steps from -12 dB (step 0) to +12 dB (step
 * 8); stored plus one, zero (older settings) meaning 0 dB.
 */
#define DMR_MIC_GAIN_STEPS 9

static inline uint8_t settings_dmrMicGainStep(const struct settings *s)
{
    if ((s->dmr_micGain == 0) || (s->dmr_micGain > DMR_MIC_GAIN_STEPS))
        return 4;
    return s->dmr_micGain - 1;
}

static inline void settings_setDmrMicGainStep(struct settings *s, uint8_t step)
{
    s->dmr_micGain = (step % DMR_MIC_GAIN_STEPS) + 1;
}

/*
 * DMR digital monitor: 0 = off (talkgroup, private call and timeslot
 * filters apply), 1 = single timeslot (every call on the timeslot set),
 * 2 = any timeslot (every call).
 */
static inline uint8_t settings_dmrMonitor(const struct settings *s)
{
    return (s->dmr_monitor > 2) ? 0 : s->dmr_monitor;
}

/*
 * DMR GPS position (digital APRS) beacon interval: index 0 = off, then 1, 2,
 * 5, 10 and 30 minutes.
 */
#define DMR_APRS_INTERVALS 6

static inline uint16_t settings_dmrAprsIntervalSec(uint8_t index)
{
    static const uint16_t sec[DMR_APRS_INTERVALS] = { 0, 60, 120, 300, 600,
                                                      1800 };
    return (index < DMR_APRS_INTERVALS) ? sec[index] : 0;
}

// DMR timeslot filter: 0 = either timeslot, 1 = TS1, 2 = TS2
static inline uint8_t settings_dmrTimeslot(const struct settings *s)
{
    return (s->dmr_ts > 2) ? 0 : s->dmr_ts;
}
#endif

#ifdef CONFIG_YSF_CS7000
/*
 * YSF DG-ID (Digital Group ID), 0..99, as Yaesu radios set it.  Received
 * calls are filtered on the RX DG-ID unless it is 0, which receives every
 * DG-ID, as on a Yaesu radio.
 */
#define YSF_DGID_MAX 99

static inline uint8_t settings_ysfDgid(uint8_t value)
{
    return (value > YSF_DGID_MAX) ? 0 : value;
}
#endif

#ifdef CONFIG_NXDN_CS7000
/*
 * NXDN fields, after the others: settings saved by an older build read them
 * back as zeroes or as erased flash (0xFF), so out of range values mean not
 * set.  Unit and group IDs are 16 bits, 1..65519 (above are reserved).
 */
#define NXDN_RAN_MAX 63
#define NXDN_ID_MAX 65519
#define NXDN_TG_DEFAULT 10

static inline uint8_t settings_nxdnRan(const struct settings *s)
{
    return (s->nxdn_ran > NXDN_RAN_MAX) ? 0 : s->nxdn_ran;
}

static inline uint16_t settings_nxdnId(const struct settings *s)
{
    return (s->nxdn_id > NXDN_ID_MAX) ? 0 : s->nxdn_id;
}

static inline uint16_t settings_nxdnTg(const struct settings *s)
{
    if ((s->nxdn_tg == 0) || (s->nxdn_tg > NXDN_ID_MAX))
        return NXDN_TG_DEFAULT;
    return s->nxdn_tg;
}
#endif

#ifdef CONFIG_SPK_GAIN
/*
 * Speaker gain: the baseband's audio DAC gain, in its steps of 1.5 dB
 * (nominal), from SPK_GAIN_MIN to SPK_GAIN_MAX.  It sets the level ahead of
 * the volume control.  Settings saved by an older build read back as 0 or
 * as erased flash (0xFF), which mean the default.
 */
#define SPK_GAIN_MIN 1
#define SPK_GAIN_MAX 31
#define SPK_GAIN_DEFAULT 8

static inline uint8_t settings_spkGain(const struct settings *s)
{
    if ((s->spk_gain < SPK_GAIN_MIN) || (s->spk_gain > SPK_GAIN_MAX))
        return SPK_GAIN_DEFAULT;
    return s->spk_gain;
}

/*
 * Digital voice gain: applied to the decoded voice (and the voice prompts)
 * before the audio DAC, with a soft limiter, in 3 dB steps from 0 dB (step
 * 0) to +24 dB (step VOICE_GAIN_STEPS - 1).  Stored plus one, so that 0 or
 * erased flash mean the default.
 */
#define VOICE_GAIN_STEPS 9
#define VOICE_GAIN_DEFAULT 4

static inline uint8_t settings_voiceGain(const struct settings *s)
{
    if ((s->voice_gain == 0) || (s->voice_gain > VOICE_GAIN_STEPS))
        return VOICE_GAIN_DEFAULT;
    return s->voice_gain - 1;
}
#endif

/**
 * Initialize a settings storage.
 *
 * @param devA: NVM device number for storage partition A
 * @param partA: partition number for storage partition A
 * @param devB: NVM device number for storage partition B
 * @param partB: partition number for storage partition B
 * @return 0 if successful, a negative error code otherwise
 */
int settings_init(const uint32_t devA, const uint32_t partA,
                  const uint32_t devB, const uint32_t partB);

/**
 * Initialize a settings storage using a single partition.
 *
 * @param dev: NVM device number
 * @param part: partition number
 * @return 0 if successful, a negative error code otherwise
 */
#define settings_initSingle(dev, part) \
    settings_init(dev, part, NVM_DEVICE_NONE, NVM_PART_WHOLE_DEVICE)

/**
 * Load device settings from non-volatile memory.
 *
 * @param settings: pointer to settings data structure
 * @return 0 if successful, a negative error code otherwise
 */
int settings_load(struct settings *settings);

/**
 * Save device settings to non-volatile memory.
 * Will not perform any actual write if the settings haven't changed.
 *
 * @param settings: pointer to settings data structure
 * @return 0 if successful, a negative error code otherwise
 */
int settings_save(const struct settings *settings);

#ifdef __cplusplus
}
#endif

#endif /* SETTINGS_H */
