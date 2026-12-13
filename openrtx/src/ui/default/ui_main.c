/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "interfaces/platform.h"
#include "interfaces/cps_io.h"
#include "interfaces/delays.h"
#include <stdio.h>
#include <stdint.h>
#include "ui/ui_default.h"
#include <string.h>
#include "ui/ui_strings.h"
#include "core/utils.h"
#include "ui/utils.h"
#include "core/messages.h"
#ifdef CONFIG_DMR_CS7000
#include "dmr_CS7000.h"
#include "dmr_audio_CS7000.h"
#endif
#ifdef CONFIG_YSF_CS7000
#include "ysf_CS7000.h"
#endif
#ifdef CONFIG_NXDN_CS7000
#include "nxdn_CS7000.h"
#endif

void _ui_drawMainBackground()
{
    // Print top bar line of hline_h pixel height
    gfx_drawHLine(layout.top_h, layout.hline_h, color_grey);
    // Print bottom bar line of 1 pixel height
    gfx_drawHLine(CONFIG_SCREEN_HEIGHT - layout.bottom_h - 1, layout.hline_h,
                  color_grey);
}

void _ui_drawMainTop(ui_state_t *ui_state)
{
#ifdef CONFIG_RTC
    // Print clock on top bar
    datetime_t local_time = utcToLocalTime(last_state.time,
                                           last_state.settings.utc_timezone);
    gfx_print(layout.top_pos, layout.top_font, TEXT_ALIGN_CENTER, color_white,
              "%02d:%02d:%02d", local_time.hour, local_time.minute,
              local_time.second);
#endif
    // If the radio has no built-in battery, print input voltage
#ifdef CONFIG_BAT_NONE
    gfx_print(layout.top_pos, layout.top_font, TEXT_ALIGN_RIGHT, color_white,
              "%u.%uV", last_state.v_bat / 1000,
              (last_state.v_bat % 1000) / 100);
#else
    if (last_state.settings.showBatteryIcon) {
        // print battery icon on top bar, use 4 px padding
        uint16_t bat_width = CONFIG_SCREEN_WIDTH / 9;
        uint16_t bat_height = layout.top_h - (layout.status_v_pad * 2);
        point_t bat_pos = { CONFIG_SCREEN_WIDTH - bat_width
                                - layout.horizontal_pad,
                            layout.status_v_pad };
        gfx_drawBattery(bat_pos, bat_width, bat_height, last_state.charge);
    } else {
        // print the battery percentage
        point_t bat_pos = { layout.top_pos.x, layout.top_pos.y - 2 };
        gfx_print(bat_pos, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, color_white, "%d%%",
                  last_state.charge);
    }
#endif
    point_t icon_pos = layout.top_pos;
    if (ui_state->input_locked == true)
      icon_pos = gfx_drawSymbol(icon_pos, layout.top_symbol_size,
                                TEXT_ALIGN_LEFT, color_white, SYMBOL_LOCK);
#ifdef CONFIG_MESSAGES
    if (messages_countUnread() > 0)
      gfx_drawSymbol(icon_pos, layout.top_symbol_size, TEXT_ALIGN_LEFT,
                     color_white, SYMBOL_MAIL);
#endif
}

void _ui_drawBankChannel()
{
    // Print Bank number, channel number and Channel name
    uint16_t b = (last_state.bank_enabled) ? last_state.bank : 0;
    gfx_print(layout.line1_pos, layout.line1_font, TEXT_ALIGN_CENTER,
              color_white, "%01d-%03d: %.12s", b, last_state.channel_index + 1,
              last_state.channel.name);
}

const char *_ui_getToneEnabledString(bool tone_tx_enable, bool tone_rx_enable,
                                     bool use_abbreviation)
{
    const char *strings[2][4] = { {
                                      currentLanguage->None,
                                      currentLanguage->Encode,
                                      currentLanguage->Decode,
                                      currentLanguage->Both,
                                  },
                                  { "N", "T", "R", "B" } };

    uint8_t index = (tone_rx_enable << 1) | (tone_tx_enable);
    return strings[use_abbreviation][index];
}

void _ui_drawModeInfo(ui_state_t *ui_state)
{
    char bw_str[8] = { 0 };

    switch (last_state.channel.mode) {
        case OPMODE_FM:

            // Get Bandwidth string
            if (last_state.channel.bandwidth == BW_12_5)
                sniprintf(bw_str, 8, "NFM");
            else if (last_state.channel.bandwidth == BW_25)
                sniprintf(bw_str, 8, "FM");

            // Get encdec string
            bool tone_tx_enable = last_state.channel.fm.txToneEn;
            bool tone_rx_enable = last_state.channel.fm.rxToneEn;
            // Print Bandwidth, Tone and encdec info
            if (tone_tx_enable || tone_rx_enable) {
                uint16_t tone = ctcss_tone[last_state.channel.fm.txTone];
                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%s %d.%d %s", bw_str,
                          (tone / 10), (tone % 10),
                          _ui_getToneEnabledString(tone_tx_enable,
                                                   tone_rx_enable, true));
            } else {
                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%s", bw_str);
            }
            break;

        case OPMODE_DMR:
        {
            #ifdef CONFIG_DMR_CS7000
            dmrCallInfo_t call;
            if(dmr_getCallInfo(&call))
            {
                // The talker alias (callsign) once received, else the ID
                if(call.alias[0] != '\0')
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%s",
                              call.alias);
                else
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "ID %lu",
                              (unsigned long) call.src);
                // Group call: TG <talkgroup>; private call: PC <ID>.  The
                // timeslot when known, DMO for a direct mode call.
                char where[6] = "";
                if(call.direct)
                    sniprintf(where, sizeof(where), "DMO ");
                else if(call.slot != 0)
                    sniprintf(where, sizeof(where), "TS%u ", call.slot);
                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%s%s %lu", where,
                          (call.flco == 0) ? "TG" : "PC",
                          (unsigned long) call.dst);
            }
            else
            {
                // Transmit needs the own ID (Settings > DMR > Radio ID)
                if(last_state.settings.dmr_id == 0)
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "No Radio ID");
                // PTT makes a private call (Settings > DMR > Private Call)
                else if(last_state.settings.dmr_privId != 0)
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "Private %lu",
                              (unsigned long) last_state.settings.dmr_privId);

                // Idle: colour code, timeslot and talkgroup filters
                uint8_t cc = settings_dmrColourCode(&last_state.settings);
                uint8_t ts = settings_dmrTimeslot(&last_state.settings);
                char slot[5] = "";
                if(ts != 0)
                    sniprintf(slot, sizeof(slot), "TS%u ", ts);

                if(last_state.settings.dmr_rxTg == 0)
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "DMR CC%u %sAll",
                              cc, slot);
                else
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "DMR CC%u %sTG%lu",
                              cc, slot,
                              (unsigned long) last_state.settings.dmr_rxTg);
            }

            // Voice cannot be played without an intact codec region
            switch(dmrAudio_codecStatus())
            {
                case DMR_CODEC_MISSING:
                    gfx_print(layout.line3_pos, layout.line3_font, TEXT_ALIGN_CENTER,
                              color_white, "no voice codec");
                    break;
                case DMR_CODEC_DAMAGED:
                    #ifdef CS7000_AMBE_STOCK
                    // The codec is used where it is in the stock image, which
                    // must be HOST V9.00.96
                    gfx_print(layout.line3_pos, layout.line3_font, TEXT_ALIGN_CENTER,
                              color_white, "need stock V9.00.96");
                    #else
                    gfx_print(layout.line3_pos, layout.line3_font, TEXT_ALIGN_CENTER,
                              color_white, "voice codec damaged");
                    #endif
                    break;
                default:
                    break;
            }
            #endif
            break;
        }

        #ifdef CONFIG_YSF_CS7000
        case OPMODE_YSF:
        {
            ysfCallInfo_t call;
            if(ysf_getCallInfo(&call))
            {
                // Source callsign, then destination and DG-ID
                gfx_print(layout.line1_pos, layout.line2_font, TEXT_ALIGN_CENTER,
                          color_white, "%s", (call.src[0] != '\0') ? call.src
                                                                   : "...");
                #ifndef CONFIG_P25
                if(call.dt == 3)
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "VW: no audio");
                else
                #endif
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%s DG%u%s",
                              (call.dst[0] != '\0') ? call.dst : "-",
                              (unsigned) call.dgid,
                              (call.dt == 3) ? " VW" : "");
            }
            else
            {
                // Idle: where the PTT sends (destination, DG-ID) and the
                // RX DG-ID filter when set (Settings > YSF)
                const struct settings *s = &last_state.settings;
                uint8_t rxDgid = settings_ysfDgid(s->ysf_rxDgid);
                if(rxDgid != 0)
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "RX DG%u",
                              rxDgid);
                const char *txMode = "YSF";
                #ifdef CONFIG_P25
                if(s->ysf_txVw == 1)
                    txMode = "YSF VW";
                #endif
                gfx_print(layout.line2_pos, layout.line2_font, TEXT_ALIGN_CENTER,
                          color_white, "%s %.10s DG%u", txMode,
                          (s->ysf_dest[0] != '\0') ? s->ysf_dest : "ALL",
                          settings_ysfDgid(s->ysf_txDgid));
            }

            #ifdef CONFIG_DMR_CS7000
            if(dmrAudio_codecStatus() != DMR_CODEC_OK)
                gfx_print(layout.line3_pos, layout.line3_font, TEXT_ALIGN_CENTER,
                          color_white, "no voice codec");
            #endif
            break;
        }
        #endif

        #ifdef CONFIG_NXDN_CS7000
        case OPMODE_NXDN:
        {
            nxdnCallInfo_t call;
            const struct settings *s = &last_state.settings;
            if(nxdn_getCallInfo(&call))
            {
                // Source ID, then destination (from the header, or once a
                // whole superframe of a late entry is in)
                if(call.ids)
                {
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%u", call.src);
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%s %u RAN%u",
                              call.group ? "TG" : "ID", call.dst, call.ran);
                }
                else
                {
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "...");
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "RAN%u",
                              call.ran);
                }
            }
            else
            {
                // Idle: the own ID (needed to transmit) and where the PTT
                // sends (Settings > NXDN)
                uint16_t id = settings_nxdnId(s);
                if(id == 0)
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "No NXDN ID");
                else
                    gfx_print(layout.line1_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "ID %u", id);
                uint8_t ran = settings_nxdnRan(s);
                if(ran == 0)
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "NXDN TG%u",
                              settings_nxdnTg(s));
                else
                    gfx_print(layout.line2_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "NXDN TG%u RAN%u",
                              settings_nxdnTg(s), ran);
            }

            if(dmrAudio_codecStatus() != DMR_CODEC_OK)
                gfx_print(layout.line3_pos, layout.line3_font, TEXT_ALIGN_CENTER,
                          color_white, "no voice codec");
            break;
        }
        #endif

#ifdef CONFIG_M17
        case OPMODE_M17: {
            // Print M17 Destination ID on line 3 of 3
            rtxStatus_t rtxStatus = *rtx_getStatus();

            if (rtxStatus.lsfOk) {
                // Destination address
                gfx_drawSymbol(layout.line2_pos, layout.line2_symbol_size,
                               TEXT_ALIGN_LEFT, color_white,
                               SYMBOL_CALL_RECEIVED);

                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%s",
                          rtxStatus.M17_dst);

                // Source address
                gfx_drawSymbol(layout.line1_pos, layout.line1_symbol_size,
                               TEXT_ALIGN_LEFT, color_white, SYMBOL_CALL_MADE);

                gfx_print(layout.line1_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%s",
                          rtxStatus.M17_src);

                // RF link (if present)
                if (rtxStatus.M17_link[0] != '\0') {
                    gfx_drawSymbol(layout.line4_pos, layout.line3_symbol_size,
                                   TEXT_ALIGN_LEFT, color_white,
                                   SYMBOL_ACCESS_POINT);

                    gfx_print(layout.line4_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%s",
                              rtxStatus.M17_link);
                }

                // Meta text (if present)
                if (rtxStatus.M17_meta_text[0] != '\0') {
                    char msg[14];

                    // Always display current position
                    scrollTextPeek(rtxStatus.M17_meta_text, msg, sizeof(msg),
                                   ui_state->m17_meta_text_scroll_position);
                    // Only advance scroll every 100ms
                    long long now = getTick();
                    if (now - ui_state->m17_meta_text_last_scroll_tick >= 100) {
                        scrollTextAdvance(
                            rtxStatus.M17_meta_text, sizeof(msg),
                            &ui_state->m17_meta_text_scroll_position);
                        ui_state->m17_meta_text_last_scroll_tick = now;
                    }
                    gfx_print(layout.line3_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%s", msg);
                }
                // Reflector (if present)
                else if (rtxStatus.M17_refl[0] != '\0') {
                    gfx_drawSymbol(layout.line3_pos, layout.line4_symbol_size,
                                   TEXT_ALIGN_LEFT, color_white,
                                   SYMBOL_NETWORK);

                    gfx_print(layout.line3_pos, layout.line2_font,
                              TEXT_ALIGN_CENTER, color_white, "%s",
                              rtxStatus.M17_refl);
                }

                // Reset scroll position when meta text becomes empty
                if (rtxStatus.M17_meta_text[0] == '\0') {
                    ui_state->m17_meta_text_scroll_position = 0;
                }
            } else {
                const char *dst = NULL;
                if (ui_state->edit_mode) {
                    dst = ui_state->new_callsign;
                } else {
                    if (strnlen(rtxStatus.destination_address, 10) == 0)
                        dst = currentLanguage->broadcast;
                    else
                        dst = rtxStatus.destination_address;
                }

                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "M17 #%s", dst);
            }
            break;
        }
#if defined(CONFIG_P25)
        case OPMODE_P25: {
            rtxStatus_t rtxStatus = *rtx_getStatus();

            if (rtxStatus.lsfOk) {
                // Source address, as the M17 main screen
                gfx_drawSymbol(layout.line1_pos, layout.line1_symbol_size,
                               TEXT_ALIGN_LEFT, color_white, SYMBOL_CALL_MADE);
                gfx_print(layout.line1_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%lu",
                          (unsigned long)rtxStatus.P25_SrcId);

                // Destination address, as the M17 main screen
                gfx_drawSymbol(layout.line2_pos, layout.line2_symbol_size,
                               TEXT_ALIGN_LEFT, color_white,
                               SYMBOL_CALL_RECEIVED);
                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "%lu",
                          (unsigned long)rtxStatus.P25_DstId);
            } else {
                // Our talkgroup and the NAC on the line above the frequency.
                // While the GID is being typed from the main screen, show
                // what is being typed.
                char gid[11];
                if (ui_state->edit_dstid)
                    snprintf(gid, sizeof(gid), "%s", ui_state->new_callsign);
                else
                    snprintf(gid, sizeof(gid), "%lu",
                             (unsigned long)last_state.settings.p25_dstId);
                gfx_print(layout.line2_pos, layout.line2_font,
                          TEXT_ALIGN_CENTER, color_white, "GID:%s NAC:$%03lX",
                          gid,
                          (unsigned long)(last_state.settings.p25_nac & 0xFFF));
            }
            break;
        }
#endif

#endif
    }
}

void _ui_drawFrequency()
{
    freq_t freq = platform_getPttStatus() ? last_state.channel.tx_frequency :
                                            last_state.channel.rx_frequency;

    char freq_str[16] = { 0 };
    sniprintf(freq_str, sizeof(freq_str), "%03lu.%05lu", (freq / 1000000lu),
              (freq % 1000000lu) / 10);

    size_t len = strlen(freq_str);
    char main_str[16] = { 0 };
    char small_str[3] = { 0 };
    strncpy(main_str, freq_str, len - 2);
    strncpy(small_str, freq_str + len - 2, 2);

    fontSize_t small_font = FONT_SIZE_5PT;
    if (layout.line3_large_font > FONT_SIZE_6PT) {
        small_font = (fontSize_t)(layout.line3_large_font - 2);
    }

    uint16_t main_width = gfx_getTextWidth(layout.line3_large_font, main_str);
    uint16_t small_width = gfx_getTextWidth(small_font, small_str);
    uint16_t total_width = main_width + small_width;
    int16_t start_x = (CONFIG_SCREEN_WIDTH - total_width) / 2;

    point_t main_pos = { (uint16_t)start_x, layout.line3_large_pos.y };
    gfx_print(main_pos, layout.line3_large_font, TEXT_ALIGN_LEFT, color_white,
              "%s", main_str);

    point_t small_pos = { (uint16_t)(start_x + main_width),
                          layout.line3_large_pos.y };
    gfx_print(small_pos, small_font, TEXT_ALIGN_LEFT, color_white, "%s",
              small_str);
}

void _ui_drawVFOMiddleInput(ui_state_t *ui_state)
{
    // Add inserted number to string, skipping "Rx: "/"Tx: " and "."
    uint8_t insert_pos = ui_state->input_position + 3;
    if (ui_state->input_position > 3)
        insert_pos += 1;
    char input_char = ui_state->input_number + '0';

    if (ui_state->input_set == SET_RX) {
        if (ui_state->input_position == 0) {
            gfx_print(layout.line2_pos, layout.input_font, TEXT_ALIGN_CENTER,
                      color_white, ">Rx:%03lu.%04lu",
                      (unsigned long)ui_state->new_rx_frequency / 1000000,
                      (unsigned long)(ui_state->new_rx_frequency % 1000000)
                          / 100);
        } else {
            // Replace Rx frequency with underscorses
            if (ui_state->input_position == 1)
                strcpy(ui_state->new_rx_freq_buf, ">Rx:___.____");
            ui_state->new_rx_freq_buf[insert_pos] = input_char;
            gfx_print(layout.line2_pos, layout.input_font, TEXT_ALIGN_CENTER,
                      color_white, ui_state->new_rx_freq_buf);
        }
        gfx_print(layout.line3_large_pos, layout.input_font, TEXT_ALIGN_CENTER,
                  color_white, " Tx:%03lu.%04lu",
                  (unsigned long)last_state.channel.tx_frequency / 1000000,
                  (unsigned long)(last_state.channel.tx_frequency % 1000000)
                      / 100);
    } else if (ui_state->input_set == SET_TX) {
        gfx_print(layout.line2_pos, layout.input_font, TEXT_ALIGN_CENTER,
                  color_white, " Rx:%03lu.%04lu",
                  (unsigned long)ui_state->new_rx_frequency / 1000000,
                  (unsigned long)(ui_state->new_rx_frequency % 1000000) / 100);
        // Replace Rx frequency with underscorses
        if (ui_state->input_position == 0) {
            gfx_print(layout.line3_large_pos, layout.input_font,
                      TEXT_ALIGN_CENTER, color_white, ">Tx:%03lu.%04lu",
                      (unsigned long)ui_state->new_rx_frequency / 1000000,
                      (unsigned long)(ui_state->new_rx_frequency % 1000000)
                          / 100);
        } else {
            if (ui_state->input_position == 1)
                strcpy(ui_state->new_tx_freq_buf, ">Tx:___.____");
            ui_state->new_tx_freq_buf[insert_pos] = input_char;
            gfx_print(layout.line3_large_pos, layout.input_font,
                      TEXT_ALIGN_CENTER, color_white,
                      ui_state->new_tx_freq_buf);
        }
    }
}

void _ui_drawMainBottom()
{
    // Squelch bar
    rssi_t   rssi = last_state.rssi;
    uint8_t  squelch = last_state.channel.sqlLevel;
    uint8_t  volume = last_state.volume;
    uint16_t meter_width = CONFIG_SCREEN_WIDTH - 2 * layout.horizontal_pad;
    uint16_t meter_height = layout.bottom_h;
    point_t meter_pos = { layout.horizontal_pad, CONFIG_SCREEN_HEIGHT
                                                     - meter_height
                                                     - layout.bottom_pad };
    uint8_t mic_level = platform_getMicLevel();
    switch (last_state.channel.mode) {
        case OPMODE_FM:
            gfx_drawSmeter(meter_pos, meter_width, meter_height, rssi, squelch,
                           volume, true, yellow_fab413);
            break;
        case OPMODE_DMR:
#ifdef CONFIG_YSF_CS7000
        case OPMODE_YSF:
#endif
#ifdef CONFIG_NXDN_CS7000
        case OPMODE_NXDN:
#endif
            gfx_drawSmeterLevel(meter_pos, meter_width, meter_height, rssi,
                                mic_level, volume, true);
            break;
#ifdef CONFIG_M17
        case OPMODE_M17:
            gfx_drawSmeterLevel(meter_pos, meter_width, meter_height, rssi,
                                mic_level, volume, true);
            break;
#endif
#if defined(CONFIG_P25)
        case OPMODE_P25:
            gfx_drawSmeterLevel(meter_pos, meter_width, meter_height, rssi,
                                mic_level, volume, true);
            break;
#endif
    }
}

void _ui_drawMainVFO(ui_state_t *ui_state)
{
    gfx_clearScreen();
    _ui_drawMainTop(ui_state);
    _ui_drawModeInfo(ui_state);

#ifdef CONFIG_M17
    // Show VFO frequency if the OpMode is not M17 or there is no valid LSF data
    rtxStatus_t status = *rtx_getStatus();
    if((status.opMode != OPMODE_M17) || (status.lsfOk == false))
    #endif
        _ui_drawFrequency();

    _ui_drawMainBottom();
}

void _ui_drawMainVFOInput(ui_state_t *ui_state)
{
    gfx_clearScreen();
    _ui_drawMainTop(ui_state);
    _ui_drawVFOMiddleInput(ui_state);
    _ui_drawMainBottom();
}

void _ui_drawMainMEM(ui_state_t *ui_state)
{
    gfx_clearScreen();
    _ui_drawMainTop(ui_state);
    _ui_drawModeInfo(ui_state);

#ifdef CONFIG_M17
    // Show channel data if the OpMode is not M17 or there is no valid LSF data
    rtxStatus_t status = *rtx_getStatus();
    if((status.opMode != OPMODE_M17) || (status.lsfOk == false))
    #endif
    {
        _ui_drawBankChannel();
        _ui_drawFrequency();
    }

    _ui_drawMainBottom();
}
