/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "interfaces/nvmem.h"
#include "interfaces/radio.h"
#include "interfaces/delays.h"
#include "peripherals/gpio.h"
#include "peripherals/adc.h"
#include "calibration/calibInfo_CS7000.h"
#include "drivers/SPI/spi_bitbang.h"
#include "core/ctcssDetector.hpp"
#include "radio_CS7000.h"
#include "drivers/audio/stm32_adc.h"
#include "hwconfig.h"
#include <algorithm>
#include "core/utils.h"
#include "drivers/baseband/HR_C6000.h"
#include "drivers/baseband/SKY72310.h"
#include "drivers/baseband/AK2365A.h"
#ifdef PLATFORM_CS7000P
#include "drivers/baseband/dmr_CS7000.h"
#ifdef CONFIG_SPK_GAIN
#include "core/settings.h"
#include "drivers/audio/Cx000_dac.h"
#endif
#endif

#ifdef PLATFORM_CS7000P
#define DAC     DAC1
#endif

static constexpr uint32_t CTCSS_SAMPLE_RATE = 2000;
static constexpr freq_t IF_FREQ = 49950000;    // Intermediate frequency: 49.95MHz

static const rtxStatus_t  *config;             // Pointer to data structure with radio configuration
static struct CS7000Calib calData;             // Calibration data
static uint8_t vtune_rx  = 0;                  // Tuning voltage for RX input filter
static uint8_t txpwr_lo  = 0;                  // APC voltage for TX output power control, low power
static uint8_t txpwr_hi  = 0;                  // APC voltage for TX output power control, high power
static struct rssiParams rssi;                 // RSSI curve parameters

static enum opstatus radioStatus;               // Current operating status
static bool analogTx = false;                   // HR_C6000 analog TX started
static bool fmTxLineIn = false;                 // FM TX audio from the DAC
#ifdef CONFIG_DMR_CS7000
static uint8_t dmrSlotMode = 0;                 // HR_C6000 reg 0x10 as last written
#endif

static int16_t __attribute__((section(".bss2"))) ctcssSamples[128];
static streamCtx ctcssCtx;
static int16_t *prevCtcssBuf;
static CtcssDetector ctcss(ctcssCoeffs2k, (CTCSS_SAMPLE_RATE / 4), 20.0f);

/*
 * Parameters for RSSI voltage (mV) to input power (dBm) conversion.
 * Measurements have been taked in the RX calibration points with input signal
 * going from -121dBm to -63dBm.
 * Thanks to Wojciech SP5WWP for the measurements!
 *
 * NOTE: there are seven calibration points over eight RX frequencies.
 */
static const struct rssiParams rssiCal[] =
{   //  slope        offset     rxFreq
    {0.0370f, -138.76814f, 400250000 },    // 400.250MHz
    {0.0371f, -135.07381f, 425050000 },    // 425.050MHz
    {0.0372f, -136.61596f, 449950000 },    // 449.950MHz
    {0.0375f, -136.87895f, 460050000 },    // 460.050MHz
    {0.0374f, -136.56000f, 470050000 },    // 470.050MHz
    {0.0374f, -136.34097f, 478985000 },    // 478.985MHz
    {0.0372f, -135.62165f, 479050000 }     // 479.050MHz
};

static uint8_t interpParameter(uint32_t freq, uint32_t *calFreq, uint8_t param[8])
{
    uint8_t i;
    for(i = 6; i > 0; i--)
    {
        if(freq >= calFreq[i])
            break;
    }

    /*
     * Computations taken from original firmware V8.01.05, function at address 0x08055388.
     * Code uses a kind of Q10.2 fixed point math to handle the interpolation of calibration
     * data.
     * With respect to the original function, here the difference between current
     * frequency and the calibration point and the difference between the two calibration
     * point are divided by ten to avoid 32-bit overflow when computing the Intermediate
     * "tmp" value. Original firmware passes to the interpolation function the frequencies
     * already divided by ten.
     */
    int32_t freqLo  = calFreq[i];
    int32_t freqHi  = calFreq[i + 1];
    uint8_t paramLo = param[i];
    uint8_t paramHi = param[i + 1];

    int32_t num = ((int32_t) freq - freqLo) / 10;
    int32_t den = (freqHi - freqLo) / 10;
    int32_t tmp = ((paramHi - paramLo) * num * 4) / den;
    int32_t ret = tmp + (paramLo * 4);

    // NOTE: 1020/4 = 255
    if(ret >= 1020)
        return 0xFF;

    if(ret < 0)
        return 0;

    ret /= 4;
    if((tmp << 30) < 0)
        ret += 1;

    return ret;
}

static struct rssiParams interpRssi(const uint32_t freq, const struct rssiParams cal[7])
{
    if(freq < cal[0].rxFreq)
        return cal[0];

    if(freq > cal[6].rxFreq)
        return cal[6];

    uint8_t idx;
    for(idx = 5; idx > 0; idx--)
    {
        if(freq >= cal[idx].rxFreq)
            break;
    }

    const struct rssiParams *calLo = &cal[idx];
    const struct rssiParams *calHi = &cal[idx + 1];

    float num   = ((float)(freq - calLo->rxFreq));
    float den   = ((float)(calHi->rxFreq - calLo->rxFreq));
    float offs  = calHi->offset - calLo->offset;
    float slope = calHi->slope - calLo->slope;

    struct rssiParams result;
    result.offset = calLo->offset + ((offs * num) / den);
    result.slope  = calLo->slope  + ((slope * num) / den);

    return result;
}

void radio_init(const rtxStatus_t *rtxState)
{
    config      = rtxState;
    radioStatus = OFF;

    /*
     * Configure RTX GPIOs
     */
    gpioDev_set(VCOVCC_SW);         // VCOVCC high enables RX VCO, TX VCO if low
    gpioDev_clear(AF_MUTE);         // Mute FM AF output
    gpioDev_clear(CTCSS_AMP_EN);    // Power off CTCSS amplifier and filter
    gpioDev_clear(RF_APC_SW);       // Disable TX power control
    gpioDev_clear(TX_PWR_EN);       // Disable TX power stage
    gpioDev_clear(RX_PWR_EN);       // Disable RX input stage

    gpio_setMode(APC_TV,   ANALOG);
    gpio_setMode(AIN_RTX,  ANALOG);
    gpio_setMode(AIN_RSSI, ANALOG);
    gpio_setMode(AIN_CTCSS,ANALOG);

    /*
     * Configure the ADC stream used for CTCSS detection. On the CS7000-PLUS
     * PA2 reaches only ADC1 and ADC2: CTCSS uses ADC2, already set up by
     * audio_init().
     */
    ctcssCtx.buffer = ctcssSamples;
    ctcssCtx.bufSize = ARRAY_SIZE(ctcssSamples);
    ctcssCtx.bufMode = BUF_CIRC_DOUBLE;
    ctcssCtx.sampleRate = CTCSS_SAMPLE_RATE;
    ctcssCtx.running = 0;
#ifndef PLATFORM_CS7000P
    stm32adc_init(STM32_ADC_ADC3);
#endif

    /*
     * Configure and enable DAC
     */
#ifdef PLATFORM_CS7000P
    RCC->APB1LENR |= RCC_APB1LENR_DAC12EN;
#else
    RCC->APB1ENR |= RCC_APB1ENR_DACEN;
#endif

    DAC->DHR12R1 = 0;
    DAC->CR     |= DAC_CR_EN1;

    spiBitbang_init(&det_spi);
    spiBitbang_init(&pll_spi);

    /*
     * Load calibration data
     */
    nvm_readCalibData(&calData);

    /*
     * Enable and configure PLL, wait 1ms to ensure that VCXO is stable
     */
    gpioDev_set(VCO_PWR_EN);
    SKY73210_init(&pll, 16);

    /*
     * Program the RX local oscillator right away. At power-up the SKY72310
     * divider is 0x006 and the reference is undivided (SKY72310-11 datasheet,
     * Skyworks 203639L, page 10), so the loop targets 638.4MHz, out of the VCO
     * range, until the first radio_enableRx(), about one second later. In the
     * meantime the unlocked VCO sits at its tuning rail and leaks out of the
     * antenna.
     * https://www.skyworksinc.com/-/media/SkyWorks/Documents/Products/1901-2000/SKY72310-11_203639L_discontinued.pdf
     */
    SKY73210_setFrequency(&pll, config->rxFrequency - IF_FREQ, 3);

    /*
     * Set VCTXO bias
     */
    C6000.setModOffset(calData.errorRate[0]);
}

void radio_setFmTxLineIn(const bool lineIn)
{
    fmTxLineIn = lineIn;
}

void radio_terminate()
{
    gpioDev_clear(TX_PWR_EN);       // Disable TX power stage
    gpioDev_clear(RX_PWR_EN);       // Disable RX input stage
    gpioDev_clear(RF_APC_SW);       // Disable TX power control
    gpioDev_clear(CTCSS_AMP_EN);    // Power off CTCSS amplifier and filter
    gpioDev_clear(VCO_PWR_EN);      // Power off PLL and VCO
    gpioDev_clear(DET_PDN);         // Power off FM demod chip

    SKY73210_terminate(&pll);
    AK2365A_terminate(&detector);

    DAC->DHR12R1 = 0;
#ifdef PLATFORM_CS7000P
    RCC->APB1LENR &= ~RCC_APB1LENR_DAC12EN;
#else
    RCC->APB1ENR &= ~RCC_APB1ENR_DACEN;
#endif
}

void radio_setOpmode(const enum opmode mode)
{
    switch(mode)
    {
        case OPMODE_FM:
            C6000.fmMode();             // HR_C5000 in FM mode
            C6000.setInputGain(+3);     // Input gain in dB, as per TYT firmware
            break;

        case OPMODE_M17:
        case OPMODE_YSF:                // C4FM: the same baseband path as M17
        case OPMODE_NXDN:               // 4FSK, likewise
            C6000.fmMode();             // HR_C5000 in FM mode
            C6000.setInputGain(+9);     // Input gain in dB, found experimentally
            C6000.setModFactor(0x25);
            break;

        case OPMODE_DMR:
            // TODO: entirely unverified against real hardware. See dmrMode()
            // in HR_C6000_CS7000.cpp for open questions on vocoder routing.
            // TODO: dmr_init() is idempotent-ish but is never paired with a
            // dmr_terminate() call when switching to another opmode -- fine
            // for a single-mode bring-up test, not for real mode switching.
#ifdef PLATFORM_CS7000P
            dmr_init();
            C6000.dmrMode();
#ifdef CONFIG_DMR_CS7000
            dmrSlotMode = 0x6A;         // As dmrMode() leaves it
            dmr_setSlotModeReg(0x6A);
#endif
#endif
            break;

#ifdef CONFIG_P25
        case OPMODE_P25:
            C6000.fmMode();         // HR_C5000 in FM mode
            C6000.setInputGain(+9); // Input gain in dB, as for M17
            C6000.setModFactor(0x25);    // Same deviation coefficient as M17
            break;
#endif

        default:
            break;
    }
}

bool radio_checkRxDigitalSquelch()
{
    int16_t *data;
    size_t len;

    // CTCSS sampling stream is stopped, cannot detect the tone
    if(ctcssCtx.running == 0)
        return false;

    // Update the CTCSS detector each time there is new data from the ADC
    len = stm32_adc_audio_driver.data(&ctcssCtx, &data);
    if(data != prevCtcssBuf)
    {
        prevCtcssBuf = data;
        ctcss.update(data, len);
    }

    return ctcss.toneDetected(ctcssFreqToIndex(config->rxTone));
}

void radio_enableAfOutput()
{
    // Undocumented register, bits [1:0] seem to enable/disable FM audio RX.
    // 0xFD enable FM receive.
    C6000.writeCfgRegister(0x26, 0xFD);
}

void radio_disableAfOutput()
{
    // Undocumented register, disable FM receive
    C6000.writeCfgRegister(0x26, 0xFE);
}

void radio_enableRx()
{
    gpioDev_clear(TX_PWR_EN);     // Disable TX PA
    gpioDev_clear(RF_APC_SW);     // APC/TV used for RX filter tuning
    gpioDev_set(VCOVCC_SW);       // Enable RX VCO
    // CTCSS filter/amplifier: the stock firmware switches it off on a
    // digital channel (expander line 22 = 0 in the DMR channel load).
    if(config->opMode == OPMODE_DMR)
        gpioDev_clear(CTCSS_AMP_EN);
    else
        gpioDev_set(CTCSS_AMP_EN);
    gpioDev_set(DET_PDN);         // Enable FM detector

    // Set PLL frequency
    uint32_t pllFreq = config->rxFrequency - IF_FREQ;
    SKY73210_setFrequency(&pll, pllFreq, 3);

    // Set input filter tune voltage
    DAC->DHR8R1  = vtune_rx;

    // Enable RX LNA and first IF stage
    gpioDev_set(RX_PWR_EN);

    // Configure FM detector
    AK2365A_init(&detector);
    // The stock firmware never programs the 6 kHz setting.  For a 12.5 kHz
    // channel it writes AK2365A reg 0x01 = 0xE5, i.e. the 4.5 kHz filter
    // (routine at 0x080842EA, picked by channel bandwidth bit 2 in the config);
    // use that for DMR, which is 12.5 kHz only.
    AK2365A_setFilterBandwidth(&detector,
        (config->opMode == OPMODE_DMR) ? AK2365A_BPF_4p5 : AK2365A_BPF_6);

    // HR_C6000 RX audio filters for the channel bandwidth
    if(config->opMode == OPMODE_FM)
    {
        FmConfig rxCfg = FmConfig::BPF_EN | FmConfig::PREEMPH_EN;
        if(config->bandwidth != BW_12_5)
            rxCfg = rxCfg | FmConfig::RX_BW_25kHz;

        C6000.setAnalogRxConfig(rxCfg);
    }

    // Start sampling of CTCSS signal, if enabled
    if((config->opMode == OPMODE_FM) && (config->rxToneEn == true))
    {
#ifdef PLATFORM_CS7000P
        stm32_adc_audio_driver.start(STM32_ADC_ADC2, (void *) ADC_CTCSS_CH, &ctcssCtx);
#else
        stm32_adc_audio_driver.start(STM32_ADC_ADC3, (void *) ADC_CTCSS_CH, &ctcssCtx);
#endif
    }

    /*
     * OPEN QUESTION, not resolved by the schematic alone: for FM/M17, the
     * external AK2365A chip does the actual FM demodulation and its
     * recovered audio is fed to the HR_C6000 as an analog input. The
     * MD-UV3x0 dmrMode() reference configures the HR_C6000 for "IF mode"
     * reception (reg 0x01 = 0xF0), which suggests DMR expects the raw IF
     * signal on the HR_C6000's own ADC_IVINP/QVINN pins instead, with the
     * chip doing its own digital demod -- i.e. a DIFFERENT signal path than
     * FM/M17 use, not just a different interpretation of the same recovered
     * audio. Whether that IF tap is actually wired to the HR_C6000 on this
     * board (as opposed to only to the AK2365A) needs to be confirmed by
     * continuity-checking IFOUT / ADC_IVINP against the physical board --
     * the schematic text extraction wasn't reliable enough to settle this.
     */
    if(config->opMode == OPMODE_DMR)
    {
        // TODO: AK2365A_init()/setFilterBandwidth() as-is are tuned for FM
        // channel bandwidths; DMR's 4FSK IF path likely needs different
        // filter bandwidth selection, if the AK2365A is even in the loop
        // for this mode at all (see comment above).
    }

    radioStatus = RX;
}

void radio_enableTx()
{
    if(config->txDisable == 1)
        return;

    gpioDev_clear(RX_PWR_EN);   // Disable RX LNA
    gpioDev_set(RF_APC_SW);     // APC/TV in power control mode
    gpioDev_clear(VCOVCC_SW);   // Enable TX VCO

    // Set PLL frequency.
    SKY73210_setFrequency(&pll, config->txFrequency, 3);

    // Set TX output power, constrain between 1W and 5W.
    float power = static_cast < float >(config->txPower) / 1000.0f;
          power = std::max(std::min(power, 5.0f), 1.0f);
    float pwrHi = static_cast< float >(txpwr_hi);
    float pwrLo = static_cast< float >(txpwr_lo);
    float apc   = pwrLo + (pwrHi - pwrLo)/4.0f*(power - 1.0f);
    DAC1->DHR8R1 = static_cast< uint8_t >(apc);

    switch(config->opMode)
    {
        case OPMODE_FM:
        {
            // WARNING: HR_C6000 quirk!
            // If the CTCSS tone is disabled immediately after TX stop, the IC
            // stops outputting demodulated audio until a reset. This may be
            // something related to the "tail tone elimination" function. To
            // overcome this, the CTCSS tone is enabled/disabled before starting
            // a new transmission.
            if(config->txToneEn)
                C6000.setTxCtcss(config->txTone, 0x20);
            else if(config->toneEn)
                C6000.sendTone(1750, 0x1E);
            else
                C6000.disableTones();

            FmConfig cfg = (config->bandwidth == BW_12_5) ? FmConfig::BW_12p5kHz
                                                          : FmConfig::BW_25kHz;
            TxAudioSource src = fmTxLineIn ? TxAudioSource::LINE_IN
                                           : TxAudioSource::MIC;
            C6000.startAnalogTx(src, cfg | FmConfig::PREEMPH_EN);
        }
            break;

        case OPMODE_M17:
        case OPMODE_YSF:        // C4FM: the same baseband path as M17
        case OPMODE_NXDN:       // 4FSK, likewise
            C6000.disableTones();
            C6000.startAnalogTx(TxAudioSource::LINE_IN, FmConfig::BW_25kHz);
            break;

        case OPMODE_DMR:
            // The HR_C6000 sends the DMR bursts itself: dmr_CS7000.cpp drives
            // it once the RF chain is keyed.
            break;

#ifdef CONFIG_P25
        case OPMODE_P25:
            C6000.disableTones();
            C6000.startAnalogTx(TxAudioSource::LINE_IN, FmConfig::BW_25kHz);
            break;
#endif

        default:
            break;
    }

    analogTx = (config->opMode == OPMODE_FM) || (config->opMode == OPMODE_M17)
            || (config->opMode == OPMODE_YSF)
            || (config->opMode == OPMODE_NXDN);
#ifdef CONFIG_P25
    analogTx = analogTx || (config->opMode == OPMODE_P25);
#endif
    gpioDev_set(TX_PWR_EN);     // Enable TX PA

    radioStatus = TX;
}

void radio_disableRtx()
{
    gpioDev_clear(TX_PWR_EN);   // Disable TX PA
    gpioDev_clear(RX_PWR_EN);   // Disable RX LNA

    // Stop HR_C6000 analog Tx.  Not after DMR: stopAnalogTx() rewrites
    // reg 0x34 with the FM value, and DMR needs its own (see dmrMode()).
    if((radioStatus == TX) && analogTx)
        C6000.stopAnalogTx();
    analogTx = false;

    // Shut down CTCSS ADC sampling and reset tone detector
    if(ctcssCtx.running)
    {
        stm32_adc_audio_driver.terminate(&ctcssCtx);
        ctcss.reset();
    }

    radioStatus = OFF;
}

void radio_updateConfiguration()
{
    // Tuning voltage for RX input filter
    vtune_rx = interpParameter(config->rxFrequency, calData.rxCalFreq, calData.rxSensitivity);

    // APC voltage for TX output power control
    txpwr_lo = interpParameter(config->txFrequency, calData.txCalFreq, calData.txMiddlePwr);
    txpwr_hi = interpParameter(config->txFrequency, calData.txCalFreq, calData.txHighPwr);

    // HR_C6000 modulation amplitude
    uint8_t qAmp = interpParameter(config->txFrequency, calData.txCalFreq, calData.txDigitalPathQ);
    uint8_t iAmp = interpParameter(config->txFrequency, calData.txCalFreq, calData.txAnalogPathI);

    // On a digital channel the stock firmware takes these two from the
    // calibration bytes at 0x10B4 and 0x10BC instead (fn 0x0805F0FC, called
    // from the DMR channel load at 0x0804C0BE / 0x0804C0D4).
    if(config->opMode == OPMODE_DMR)
    {
        qAmp = interpParameter(config->txFrequency, calData.txCalFreq, calData.mskFreqOffset);
        iAmp = interpParameter(config->txFrequency, calData.txCalFreq, calData.txDigitalPathI);
    }
    C6000.writeCfgRegister(0x45, qAmp);   // Adjustment of Mod2 amplitude
    C6000.writeCfgRegister(0x46, iAmp);   // Adjustment of Mod1 amplitude

#ifdef CONFIG_SPK_GAIN
    /*
     * Speaker level: the HR_C6000 audio DAC gain, reg 0x37, which drives
     * LINEOUT ahead of the volume control (LINEOUT, buffer IC610, VOL_OUT,
     * volume potentiometer, AF_PA), for FM and for the digital modes' I2S
     * audio alike.  Positive gains are 0xC0 | step, 1.5 dB per step (nominal),
     * up to 0xDF, the stock firmware's maximum (fn 0x0806BFE0 maps a level
     * 1..63 to 0x81..0x9F, 0xC1..0xDF).  fmMode() writes +1 step.  The stock firmware sets it per channel load
     * (fn 0x0802D018) from two gain bytes of its settings, through tables
     * reaching +12 steps on analog channels (0xCC, table 0x080F4FE8) and
     * +9 on digital ones (table 0x080F4FD8 plus 8 steps).
     */
    uint8_t spkGain = config->spkGain;
    if(spkGain < SPK_GAIN_MIN)
        spkGain = SPK_GAIN_MIN;
    if(spkGain > SPK_GAIN_MAX)
        spkGain = SPK_GAIN_MAX;
    C6000.writeCfgRegister(0x37, 0xC0 | spkGain);

    /*
     * Digital voice gain, applied by the DAC stream driver with a soft
     * limiter.  On air (v66) DMR and M17 stayed too quiet with reg 0x37 at
     * +12 steps.  The speaker stream here goes through the HR_C6000's sample
     * FIFO ("OpenMusic", reg 0x06), while the stock firmware plays its voice
     * through the I2S port.
     */
    static const uint16_t voiceGainQ8[VOICE_GAIN_STEPS] =
    {
        256, 362, 512, 724, 1024, 1448, 2048, 2896, 4096
    };
    uint8_t voiceGain = config->voiceGain;
    if(voiceGain >= VOICE_GAIN_STEPS)
        voiceGain = VOICE_GAIN_DEFAULT;
    Cx000dac_setStreamGain(voiceGainQ8[voiceGain]);
#endif

    // Two-point bias (VCXO trim): the stock firmware's channel load takes it
    // from calibration byte 0x1174 (fn 0x080537AC, called from 0x0804BEE6),
    // while OpenRTX used errorRate[0] (0x10DC) at boot for every mode.  4FSK
    // is far less tolerant of a reference error than FM, so on a DMR
    // channel use the stock value.
    if(config->opMode == OPMODE_DMR)
        C6000.setTwoPointBias(calData.vcxoBias);
    else
        C6000.setModOffset(calData.errorRate[0]);

#ifdef CONFIG_DMR_CS7000
    // Colour code: the stock channel load writes it to reg 0x1F, high nibble
    // (dmrMode() leaves colour code 1 there).
    if(config->opMode == OPMODE_DMR)
    {
        C6000.writeCfgRegister(0x1F, (config->dmrColourCode & 0x0F) << 4);

        /*
         * Timeslot.  The stock firmware's DMR set-up (fn 0x0802AD44 and the
         * channel load at 0x0804B614) writes reg 0x10 = 0x6C or 0x6D, with
         * bit 0 from the channel's timeslot bit (cfg+0x34 bit 4), and reg
         * 0x5F = 0xC0, on its repeater path; 0x6A (what dmrMode() writes)
         * on its other paths.  On air (v37, duplex hotspot) the chip still
         * receives both slots in 0x6C / 0x6D, but then reports the CACH TC
         * bit in reg 0x52 bit 2, and dmr_CS7000.cpp filters on it.  Either
         * timeslot keeps 0x6A, which also receives MS-sourced (simplex)
         * bursts without a CACH.  The receiver is re-armed as the stock code
         * does after the change.
         */
        uint8_t ts   = config->dmrTimeslot;
        uint8_t mode = (ts == 1) ? 0x6C : ((ts == 2) ? 0x6D : 0x6A);
        if(mode != dmrSlotMode)
        {
            C6000.writeCfgRegister(0x10, mode);
            C6000.writeCfgRegister(0x5F, (mode == 0x6A) ? 0xF0 : 0xC0);
            C6000.writeCfgRegister(0x81, 0xFF);
            C6000.writeCfgRegister(0x40, 0x03);
            C6000.writeCfgRegister(0x41, 0x20);
            C6000.writeCfgRegister(0x41, 0x00);
            C6000.writeCfgRegister(0x41, 0x40);
            C6000.writeCfgRegister(0x40, 0x43);
            dmrSlotMode = mode;
            dmr_setSlotModeReg(mode);
        }
    }
#endif

    // RSSI interpolation curve
    rssi = interpRssi(config->rxFrequency, rssiCal);

    /*
     * Update VCO frequency and tuning parameters if current operating status
     * is different from OFF.
     * This is done by calling again the corresponding functions, which is safe
     * to do and avoids code duplication.
     */
    if(radioStatus == RX) radio_enableRx();
    if(radioStatus == TX) radio_enableTx();
}

rssi_t radio_getRssi()
{
    /*
     * RSSI value is get by reading the analog RSSI output from second IF stage
     * (AK2365 IC). The corresponding power value is obtained through the linear
     * correlation existing between measured voltage in mV and power in dBm.
     */
    float rssi_mv  = ((float) adc_getVoltage(&adc1, ADC_RSSI_CH)) / 1000.0f;
    float rssi_dbm = (rssi_mv * rssi.slope) + rssi.offset;
    return static_cast< rssi_t >(rssi_dbm);
}

enum opstatus radio_getStatus()
{
    return radioStatus;
}
