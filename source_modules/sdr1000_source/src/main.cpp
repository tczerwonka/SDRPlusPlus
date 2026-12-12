#include <imgui.h>
#include <utils/flog.h>
#include <module.h>
#include <gui/gui.h>
#include <signal_path/signal_path.h>
#include <core.h>
#include <gui/style.h>
#include <config.h>
#include <gui/smgui.h>
#include <RtAudio.h>
#include <libusb.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "sdr1000_source",
    /* Description:     */ "FlexRadio SDR-1000 USB + Soundcard Source",
    /* Author:          */ "timc",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

namespace {
    constexpr uint16_t RAW_VID = 0x16C0;
    constexpr uint16_t RAW_PID = 0x06E0;
    constexpr uint16_t OZY_VID = 0xFFFE;
    constexpr uint16_t OZY_PID = 0x0007;

    constexpr uint8_t VRQ_SDR1K_CTL       = 0x0D;
    constexpr uint8_t SUBCMD_DDS_RESET    = 0x01;
    constexpr uint8_t SUBCMD_WRITE_REG    = 0x02;
    constexpr uint8_t SUBCMD_DDS_WRITE    = 0x04;
    constexpr uint8_t SUBCMD_SR_LOAD      = 0x05;
    constexpr uint8_t SUBCMD_READ_STATUS  = 0x06;
    constexpr uint8_t SUBCMD_READ_VERSION = 0x07;

    constexpr uint8_t SDR1K_LATCH_EXT = 0x01;  // PIO_IC3 (0x0A)
    constexpr uint8_t SDR1K_LATCH_BPF = 0x02;  // PIO_IC1 (0x09)

    // PIO_IC1 bitmasks (keep SCLR_NOT 0x04 and DCDR_NE 0x20 high so RFE shift registers do not reset)
    constexpr uint8_t IC1_SCLR_NOT_BIT = 0x04;
    constexpr uint8_t IC1_DCDR_NE_BIT  = 0x20;
    constexpr uint8_t IC1_IDLE_MASK    = IC1_SCLR_NOT_BIT | IC1_DCDR_NE_BIT;  // 0x24
    constexpr uint8_t IC1_TR_BIT       = 0x40;
    constexpr uint8_t IC1_MUTE_NOT_BIT = 0x80;

    // PIO_IC3 bitmasks: 0 = Preamp Off/Low (attenuated), 1 = Preamp Med/High (normal gain)
    constexpr uint8_t IC3_GAIN_HIGH_BIT = 0x80;

    // RFE 74HC595 shift register addresses
    constexpr uint8_t RFE_IC7  = 0x08;
    constexpr uint8_t RFE_IC9  = 0x18;
    constexpr uint8_t RFE_IC10 = 0x10;
    constexpr uint8_t RFE_IC11 = 0x00;

    constexpr uint8_t RFE_IC7_PA_BIAS_OFF = 0x40;
    constexpr uint8_t RFE_IC7_ATTN_BIT    = 0x10;

    constexpr double DDS_CLOCK_HZ = 200000000.0;
    constexpr const char* DEFAULT_FW_PATH = "./sdr1k_fx2.hex";

    struct BandFilter {
        double lowHz;
        double highHz;
        const char* name;
        uint8_t ic9;
        uint8_t ic10;
    };

    const BandFilter BAND_TABLE[] = {
        {  1500000.0,  2500000.0, "160m", 0x00, 0x02 | 0x80 },
        {  3000000.0,  4500000.0, "80m",  0x80, 0x00 | 0x40 },
        {  5000000.0,  6000000.0, "60m",  0x04, 0x00 | 0x40 },
        {  6500000.0,  8000000.0, "40m",  0x20, 0x00 | 0x10 },
        {  9500000.0, 11000000.0, "30m",  0x10, 0x00 | 0x20 },
        { 13500000.0, 15000000.0, "20m",  0x08, 0x00 | 0x20 },
        { 17500000.0, 19000000.0, "17m",  0x00, 0x01 | 0x08 },
        { 20500000.0, 22000000.0, "15m",  0x00, 0x01 | 0x08 },
        { 24000000.0, 26000000.0, "12m",  0x40, 0x00 | 0x08 },
        { 27000000.0, 30000000.0, "10m",  0x40, 0x00 | 0x08 },
        { 48000000.0, 56000000.0, "6m",   0x02, 0x00 | 0x04 },
    };

    const unsigned int SAMPLE_RATES[] = { 48000, 96000, 192000 };
}

class SDR1000SourceModule : public ModuleManager::Instance {
public:
    SDR1000SourceModule(std::string name) {
        this->name = name;

        libusb_init(&usbCtx);

        handler.ctx = this;
        handler.selectHandler = menuSelected;
        handler.deselectHandler = menuDeselected;
        handler.menuHandler = menuHandler;
        handler.startHandler = start;
        handler.stopHandler = stop;
        handler.tuneHandler = tune;
        handler.stream = &stream;

        refreshAudioDevices();

        config.acquire();
        if (config.conf.contains("device")) {
            selectedAudioName = config.conf["device"];
        }
        if (config.conf.contains("sampleRate")) {
            sampleRate = config.conf["sampleRate"];
        }
        if (config.conf.contains("preampHigh")) {
            preampHigh = config.conf["preampHigh"];
        }
        if (config.conf.contains("attenuator")) {
            attenuatorOn = config.conf["attenuator"];
        }
        if (config.conf.contains("swapIQ")) {
            swapIQ = config.conf["swapIQ"];
        }
        if (config.conf.contains("channelPair")) {
            channelPair = config.conf["channelPair"];
        }
        if (config.conf.contains("digitalGainDb")) {
            digitalGainDb = config.conf["digitalGainDb"];
        }
        if (config.conf.contains("dcBlock")) {
            dcBlock = config.conf["dcBlock"];
        }
        if (config.conf.contains("firmwarePath")) {
            firmwarePath = config.conf["firmwarePath"];
        }
        config.release();

        selectAudioByName(selectedAudioName);
        for (int i = 0; i < 3; i++) {
            if (SAMPLE_RATES[i] == sampleRate) {
                srId = i;
                break;
            }
        }

        sigpath::sourceManager.registerSource("SDR-1000", &handler);
    }

    ~SDR1000SourceModule() {
        stop(this);
        closeUsb();
        sigpath::sourceManager.unregisterSource("SDR-1000");
        if (usbCtx) {
            libusb_exit(usbCtx);
        }
    }

    void postInit() {}
    void enable() { enabled = true; }
    void disable() { enabled = false; }
    bool isEnabled() { return enabled; }

private:
    static void menuSelected(void* ctx) {
        SDR1000SourceModule* _this = (SDR1000SourceModule*)ctx;
        core::setInputSampleRate(_this->sampleRate);
        flog::info("SDR1000SourceModule: Selected");
    }

    static void menuDeselected(void* ctx) {
        flog::info("SDR1000SourceModule: Deselected");
    }

    static void start(void* ctx) {
        SDR1000SourceModule* _this = (SDR1000SourceModule*)ctx;
        if (_this->running) return;

        if (!_this->openUsb()) {
            flog::error("SDR1000SourceModule: Failed to open SDR-1000 USB interface");
            return;
        }

        _this->dcPrevInI = 0.0f;
        _this->dcPrevOutI = 0.0f;
        _this->dcPrevInQ = 0.0f;
        _this->dcPrevOutQ = 0.0f;

        _this->initHardwareState();
        _this->setDdsFrequency(_this->currentFreq);

        if (!_this->startAudio()) {
            flog::error("SDR1000SourceModule: Failed to start I/Q audio input");
            _this->closeUsb();
            return;
        }

        _this->running = true;
        flog::info("SDR1000SourceModule: Started (SR={0} Hz, Freq={1} Hz)", _this->sampleRate, _this->currentFreq);
    }

    static void stop(void* ctx) {
        SDR1000SourceModule* _this = (SDR1000SourceModule*)ctx;
        if (!_this->running) return;
        _this->running = false;

        _this->stopAudio();
        // Mute RX while preserving RFE idle lines (0x24)
        _this->writeLatch(SDR1K_LATCH_BPF, IC1_IDLE_MASK);
        _this->closeUsb();
        _this->peakIDb = -140.0f;
        _this->peakQDb = -140.0f;
        flog::info("SDR1000SourceModule: Stopped");
    }

    static void tune(double freq, void* ctx) {
        SDR1000SourceModule* _this = (SDR1000SourceModule*)ctx;
        _this->currentFreq = freq;
        if (_this->running && _this->devHandle) {
            _this->updateBandForFrequency(freq);
            _this->setDdsFrequency(freq);
        }
    }

    static void menuHandler(void* ctx) {
        SDR1000SourceModule* _this = (SDR1000SourceModule*)ctx;

        if (_this->running) { SmGui::BeginDisabled(); }

        if (SmGui::Combo(CONCAT("##_sdr1k_dev_", _this->name), &_this->devId, _this->devListTxt.c_str())) {
            if (_this->devId >= 0 && _this->devId < (int)_this->audioDevices.size()) {
                _this->selectedAudioName = _this->audioDevices[_this->devId].name;
                config.acquire();
                config.conf["device"] = _this->selectedAudioName;
                config.release(true);
            }
        }
        SmGui::SameLine();
        if (SmGui::Button(CONCAT("Refresh##_sdr1k_ref_", _this->name))) {
            _this->refreshAudioDevices();
            _this->selectAudioByName(_this->selectedAudioName);
        }

        if (SmGui::Combo(CONCAT("Sample Rate##_sdr1k_sr_", _this->name), &_this->srId, "48000\00096000\000192000\000")) {
            _this->sampleRate = SAMPLE_RATES[_this->srId];
            core::setInputSampleRate(_this->sampleRate);
            config.acquire();
            config.conf["sampleRate"] = _this->sampleRate;
            config.release(true);
        }

        if (_this->running) { SmGui::EndDisabled(); }

        if (SmGui::Combo(CONCAT("Input Pair##_sdr1k_pair_", _this->name), &_this->channelPair, "Ch 1/2\000Ch 3/4\000")) {
            config.acquire();
            config.conf["channelPair"] = _this->channelPair;
            config.release(true);
        }

        if (SmGui::SliderFloat(CONCAT("IQ Gain (dB)##_sdr1k_gain_", _this->name), &_this->digitalGainDb, 0.0f, 40.0f, SmGui::FMT_STR_FLOAT_ONE_DECIMAL)) {
            config.acquire();
            config.conf["digitalGainDb"] = _this->digitalGainDb;
            config.release(true);
        }

        if (SmGui::Checkbox(CONCAT("Preamp Med/High##_sdr1k_pre_", _this->name), &_this->preampHigh)) {
            if (_this->running) {
                _this->applyPreamp();
            }
            config.acquire();
            config.conf["preampHigh"] = _this->preampHigh;
            config.release(true);
        }

        if (SmGui::Checkbox(CONCAT("10 dB Attenuator##_sdr1k_att_", _this->name), &_this->attenuatorOn)) {
            if (_this->running) {
                _this->applyAttenuator();
            }
            config.acquire();
            config.conf["attenuator"] = _this->attenuatorOn;
            config.release(true);
        }

        if (SmGui::Checkbox(CONCAT("Swap I/Q##_sdr1k_iq_", _this->name), &_this->swapIQ)) {
            config.acquire();
            config.conf["swapIQ"] = _this->swapIQ;
            config.release(true);
        }

        if (SmGui::Checkbox(CONCAT("DC Blocker##_sdr1k_dc_", _this->name), &_this->dcBlock)) {
            _this->dcPrevInI = 0.0f;
            _this->dcPrevOutI = 0.0f;
            _this->dcPrevInQ = 0.0f;
            _this->dcPrevOutQ = 0.0f;
            config.acquire();
            config.conf["dcBlock"] = _this->dcBlock;
            config.release(true);
        }

        std::string bandLabel = "Active Band Filter: " + _this->activeBandName;
        SmGui::Text(bandLabel.c_str());

        char iqDiag[64];
        std::snprintf(iqDiag, sizeof(iqDiag), "Peak I: %.1f dBFS | Q: %.1f dBFS", _this->peakIDb, _this->peakQDb);
        SmGui::Text(iqDiag);
    }

    // --- USB Control & Firmware Loading ---

    libusb_device_handle* findAdapter() {
        libusb_device_handle* h = libusb_open_device_with_vid_pid(usbCtx, RAW_VID, RAW_PID);
        if (!h) {
            h = libusb_open_device_with_vid_pid(usbCtx, OZY_VID, OZY_PID);
        }
        return h;
    }

    std::string readFirmwareVersion(libusb_device_handle* h) {
        unsigned char buf[8] = { 0 };
        int rc = libusb_control_transfer(h, 0xC0, VRQ_SDR1K_CTL, SUBCMD_READ_VERSION, 0, buf, sizeof(buf), 250);
        if (rc == 8) {
            return std::string(reinterpret_cast<char*>(buf), 8);
        }
        return "";
    }

    bool loadFx2Hex(libusb_device_handle* h, const std::string& path) {
        std::ifstream file(path);
        if (!file.is_open()) {
            flog::error("SDR1000SourceModule: Cannot open firmware file {0}", path);
            return false;
        }

        unsigned char hold = 0x01;
        if (libusb_control_transfer(h, 0x40, 0xA0, 0xE600, 0, &hold, 1, 500) < 0) {
            return false;
        }

        std::string line;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] != ':') continue;
            if (!line.empty() && line.back() == '\r') line.pop_back();

            std::vector<uint8_t> rec;
            for (size_t i = 1; i + 1 < line.size(); i += 2) {
                rec.push_back(static_cast<uint8_t>(std::stoul(line.substr(i, 2), nullptr, 16)));
            }
            if (rec.size() < 5) continue;

            uint8_t len = rec[0];
            uint16_t addr = (static_cast<uint16_t>(rec[1]) << 8) | rec[2];
            uint8_t type = rec[3];
            if (type == 0x00 && len > 0 && rec.size() >= static_cast<size_t>(4 + len)) {
                if (libusb_control_transfer(h, 0x40, 0xA0, addr, 0, &rec[4], len, 500) < 0) {
                    return false;
                }
            }
        }

        unsigned char release = 0x00;
        return libusb_control_transfer(h, 0x40, 0xA0, 0xE600, 0, &release, 1, 500) >= 0;
    }

    bool openUsb() {
        devHandle = findAdapter();
        if (!devHandle) return false;

        libusb_set_auto_detach_kernel_driver(devHandle, 1);
        libusb_claim_interface(devHandle, 0);

        std::string ver = readFirmwareVersion(devHandle);
        if (ver != "2026SDR1") {
            flog::info("SDR1000SourceModule: Uploading FX2 firmware from {0}", firmwarePath);
            if (!loadFx2Hex(devHandle, firmwarePath)) {
                closeUsb();
                return false;
            }
            libusb_release_interface(devHandle, 0);
            libusb_close(devHandle);
            devHandle = nullptr;

            for (int i = 0; i < 30; i++) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                devHandle = findAdapter();
                if (devHandle) break;
            }
            if (!devHandle) return false;

            libusb_set_auto_detach_kernel_driver(devHandle, 1);
            libusb_claim_interface(devHandle, 0);
            ver = readFirmwareVersion(devHandle);
        }

        flog::info("SDR1000SourceModule: Connected firmware '{0}'", ver);
        return (ver == "2026SDR1");
    }

    void closeUsb() {
        if (devHandle) {
            libusb_release_interface(devHandle, 0);
            libusb_close(devHandle);
            devHandle = nullptr;
        }
    }

    bool ctrlOut(uint16_t wVal, uint16_t wIdx) {
        if (!devHandle) return false;
        return libusb_control_transfer(devHandle, 0x40, VRQ_SDR1K_CTL, wVal, wIdx, nullptr, 0, 500) >= 0;
    }

    bool writeLatch(uint8_t latchId, uint8_t data) {
        return ctrlOut((static_cast<uint16_t>(latchId) << 8) | SUBCMD_WRITE_REG, data);
    }

    bool srLoad(uint8_t rfeReg, uint8_t data) {
        return ctrlOut((static_cast<uint16_t>(rfeReg) << 8) | SUBCMD_SR_LOAD, data);
    }

    bool ddsWrite(uint8_t addr, uint8_t data) {
        return ctrlOut((static_cast<uint16_t>(addr & 0x3F) << 8) | SUBCMD_DDS_WRITE, data);
    }

    void initHardwareState() {
        ic1Shadow = IC1_MUTE_NOT_BIT | IC1_IDLE_MASK;  // 0xA4
        ic3Shadow = preampHigh ? IC3_GAIN_HIGH_BIT : 0x00;
        rfeIc7Shadow = RFE_IC7_PA_BIAS_OFF | (attenuatorOn ? RFE_IC7_ATTN_BIT : 0x00);
        rfeIc11Shadow = 0x20;  // ADC_CS_NOT high

        // Assert PIO_IC1 with SCLR_NOT high BEFORE loading RFE shift registers
        writeLatch(SDR1K_LATCH_EXT, ic3Shadow);
        writeLatch(SDR1K_LATCH_BPF, ic1Shadow);

        srLoad(RFE_IC7, rfeIc7Shadow);
        srLoad(RFE_IC11, rfeIc11Shadow);
        activeBandName = "";
        updateBandForFrequency(currentFreq);

        // AD9854 initialization per PowerSDR hardware_v2.cs ResetDDS() for 200 MHz oscillator
        ctrlOut(SUBCMD_DDS_RESET, 0);
        ddsWrite(0x1D, 0x10);  // COMP_PD
        ddsWrite(0x1E, 0x20);  // BYPASS_PLL (1x direct 200 MHz clock)
        ddsWrite(0x20, 0x40);  // BYPASS_SINC
    }

    void setDdsFrequency(double freqHz) {
        uint64_t ftw = static_cast<uint64_t>(std::llround((freqHz * static_cast<double>(1ULL << 48)) / DDS_CLOCK_HZ));
        for (int i = 0; i < 6; i++) {
            uint8_t b = static_cast<uint8_t>((ftw >> (40 - i * 8)) & 0xFF);
            ddsWrite(static_cast<uint8_t>(0x04 + i), b);
        }
    }

    void updateBandForFrequency(double freqHz) {
        const BandFilter* matched = nullptr;
        for (const auto& b : BAND_TABLE) {
            if (freqHz >= b.lowHz && freqHz <= b.highHz) {
                matched = &b;
                break;
            }
        }
        std::string newBand = matched ? matched->name : "AUX";
        if (newBand == activeBandName) return;

        activeBandName = newBand;
        rfeIc9Shadow = matched ? matched->ic9 : 0x01;   // LPF0 (AUX)
        rfeIc10Shadow = matched ? matched->ic10 : 0x00;
        srLoad(RFE_IC9, rfeIc9Shadow);
        srLoad(RFE_IC10, rfeIc10Shadow);
    }

    void applyPreamp() {
        if (preampHigh) {
            ic3Shadow |= IC3_GAIN_HIGH_BIT;
        } else {
            ic3Shadow &= ~IC3_GAIN_HIGH_BIT;
        }
        writeLatch(SDR1K_LATCH_EXT, ic3Shadow);
    }

    void applyAttenuator() {
        if (attenuatorOn) {
            rfeIc7Shadow |= RFE_IC7_ATTN_BIT;
        } else {
            rfeIc7Shadow &= ~RFE_IC7_ATTN_BIT;
        }
        srLoad(RFE_IC7, rfeIc7Shadow);
    }

    // --- RtAudio Stereo / Multi-Channel I/Q Capture ---

    struct AudioDev {
        unsigned int id;
        std::string name;
    };

    void refreshAudioDevices() {
        audioDevices.clear();
        devListTxt.clear();
        std::vector<unsigned int> ids = audio.getDeviceIds();
        for (unsigned int id : ids) {
            RtAudio::DeviceInfo info = audio.getDeviceInfo(id);
            if (info.ID != 0 && info.inputChannels >= 2) {
                audioDevices.push_back({ info.ID, info.name });
                devListTxt += info.name;
                devListTxt += '\0';
            }
        }
        if (devListTxt.empty()) {
            devListTxt = "No 2-ch input\0";
        }
    }

    void selectAudioByName(const std::string& target) {
        devId = 0;
        for (size_t i = 0; i < audioDevices.size(); i++) {
            if (audioDevices[i].name == target) {
                devId = static_cast<int>(i);
                return;
            }
        }
        if (!audioDevices.empty()) {
            selectedAudioName = audioDevices[0].name;
        }
    }

    static int audioCallback(void* outputBuffer, void* inputBuffer, unsigned int nBufferFrames,
                             double streamTime, RtAudioStreamStatus status, void* userData) {
        SDR1000SourceModule* _this = (SDR1000SourceModule*)userData;
        if (!_this->running || !inputBuffer) return 0;

        const unsigned int stride = _this->activeChannels;
        const unsigned int chOffset = (_this->channelPair == 1 && stride >= 4) ? 2 : 0;
        const float gain = std::pow(10.0f, _this->digitalGainDb / 20.0f);
        constexpr float dcAlpha = 0.9995f;
        float maxI = 1e-7f;
        float maxQ = 1e-7f;

        if (stride > 2) {
            const int32_t* in32 = static_cast<const int32_t*>(inputBuffer);
            constexpr float scale = 1.0f / 2147483648.0f;

            for (unsigned int i = 0; i < nBufferFrames; i++) {
                float iSample = static_cast<float>(in32[i * stride + chOffset]) * scale * gain;
                float qSample = static_cast<float>(in32[i * stride + chOffset + 1]) * scale * gain;

                if (_this->dcBlock) {
                    float cleanI = iSample - _this->dcPrevInI + dcAlpha * _this->dcPrevOutI;
                    _this->dcPrevInI = iSample;
                    _this->dcPrevOutI = cleanI;

                    float cleanQ = qSample - _this->dcPrevInQ + dcAlpha * _this->dcPrevOutQ;
                    _this->dcPrevInQ = qSample;
                    _this->dcPrevOutQ = cleanQ;

                    iSample = cleanI;
                    qSample = cleanQ;
                }

                float absI = std::fabs(iSample);
                float absQ = std::fabs(qSample);
                if (absI > maxI) maxI = absI;
                if (absQ > maxQ) maxQ = absQ;

                if (_this->swapIQ) {
                    _this->stream.writeBuf[i].re = qSample;
                    _this->stream.writeBuf[i].im = iSample;
                } else {
                    _this->stream.writeBuf[i].re = iSample;
                    _this->stream.writeBuf[i].im = qSample;
                }
            }
        } else {
            const float* in = static_cast<const float*>(inputBuffer);
            for (unsigned int i = 0; i < nBufferFrames; i++) {
                float iSample = in[i * 2] * gain;
                float qSample = in[i * 2 + 1] * gain;

                if (_this->dcBlock) {
                    float cleanI = iSample - _this->dcPrevInI + dcAlpha * _this->dcPrevOutI;
                    _this->dcPrevInI = iSample;
                    _this->dcPrevOutI = cleanI;

                    float cleanQ = qSample - _this->dcPrevInQ + dcAlpha * _this->dcPrevOutQ;
                    _this->dcPrevInQ = qSample;
                    _this->dcPrevOutQ = cleanQ;

                    iSample = cleanI;
                    qSample = cleanQ;
                }

                float absI = std::fabs(iSample);
                float absQ = std::fabs(qSample);
                if (absI > maxI) maxI = absI;
                if (absQ > maxQ) maxQ = absQ;

                if (_this->swapIQ) {
                    _this->stream.writeBuf[i].re = qSample;
                    _this->stream.writeBuf[i].im = iSample;
                } else {
                    _this->stream.writeBuf[i].re = iSample;
                    _this->stream.writeBuf[i].im = qSample;
                }
            }
        }

        _this->peakIDb = 20.0f * std::log10(maxI);
        _this->peakQDb = 20.0f * std::log10(maxQ);

        if (!_this->stream.swap(nBufferFrames)) {
            return 1;
        }
        return 0;
    }

    bool startAudio() {
        if (audioDevices.empty() || devId < 0 || devId >= (int)audioDevices.size()) {
            return false;
        }
        RtAudio::DeviceInfo info = audio.getDeviceInfo(audioDevices[devId].id);
        activeChannels = (info.inputChannels > 2) ? info.inputChannels : 2;

        RtAudio::StreamParameters params;
        params.deviceId = audioDevices[devId].id;
        params.nChannels = activeChannels;
        params.firstChannel = 0;

        unsigned int bufferFrames = 1024;
        RtAudioFormat fmt = (activeChannels > 2) ? RTAUDIO_SINT32 : RTAUDIO_FLOAT32;
        RtAudioErrorType err = audio.openStream(nullptr, &params, fmt, sampleRate, &bufferFrames, &audioCallback, this);
        if (err != RTAUDIO_NO_ERROR) {
            flog::error("SDR1000SourceModule: RtAudio openStream failed (ch={0}): {1}", activeChannels, audio.getErrorText());
            return false;
        }
        err = audio.startStream();
        if (err != RTAUDIO_NO_ERROR) {
            flog::error("SDR1000SourceModule: RtAudio startStream failed: {0}", audio.getErrorText());
            audio.closeStream();
            return false;
        }
        flog::info("SDR1000SourceModule: Opened '{0}' with {1} input channels @ {2} Hz", info.name, activeChannels, sampleRate);
        return true;
    }

    void stopAudio() {
        if (audio.isStreamOpen()) {
            if (audio.isStreamRunning()) {
                audio.stopStream();
            }
            audio.closeStream();
        }
    }

    std::string name;
    bool enabled = true;
    bool running = false;

    SourceManager::SourceHandler handler;
    dsp::stream<dsp::complex_t> stream;

    libusb_context* usbCtx = nullptr;
    libusb_device_handle* devHandle = nullptr;
    std::string firmwarePath = DEFAULT_FW_PATH;

    RtAudio audio;
    std::vector<AudioDev> audioDevices;
    std::string devListTxt;
    std::string selectedAudioName;
    int devId = 0;
    int srId = 0;
    unsigned int sampleRate = 48000;
    unsigned int activeChannels = 2;

    double currentFreq = 7050000.0;
    bool preampHigh = false;
    bool attenuatorOn = false;
    bool swapIQ = false;
    bool dcBlock = true;
    int channelPair = 0;
    float digitalGainDb = 0.0f;
    float peakIDb = -140.0f;
    float peakQDb = -140.0f;
    float dcPrevInI = 0.0f;
    float dcPrevOutI = 0.0f;
    float dcPrevInQ = 0.0f;
    float dcPrevOutQ = 0.0f;
    std::string activeBandName = "None";

    uint8_t ic1Shadow = IC1_MUTE_NOT_BIT | IC1_IDLE_MASK;
    uint8_t ic3Shadow = 0x00;
    uint8_t rfeIc7Shadow = RFE_IC7_PA_BIAS_OFF;
    uint8_t rfeIc9Shadow = 0x20;
    uint8_t rfeIc10Shadow = 0x10;
    uint8_t rfeIc11Shadow = 0x20;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    def["device"] = "";
    def["sampleRate"] = 48000;
    def["preampHigh"] = false;
    def["attenuator"] = false;
    def["swapIQ"] = false;
    def["dcBlock"] = true;
    def["channelPair"] = 0;
    def["digitalGainDb"] = 0.0f;
    def["firmwarePath"] = DEFAULT_FW_PATH;
    config.setPath(core::args["root"].s() + "/sdr1000_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new SDR1000SourceModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (SDR1000SourceModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
