#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
#include <array>
#include <functional>
#include <atomic>
#include <thread>

struct libusb_context;
struct libusb_device_handle;

namespace elads3 {

    // Full scale calibrated to the ELAD FDM-S3 FPGA DDC CIC/FIR processing gain (2^25 = 33554432.0f).
    // Aligns the thermal noise floor to approximately -95 dBFS, matching ELAD SW2.
    constexpr float FULL_SCALE_DDC = 33554432.0f;

    enum class AntennaPort {
        HF1 = 0,
        HF2 = 1,
        VHF_UHF = 2
    };

    enum class DcmGainMode {
        Preamp2 = 0,
        Preamp1 = 1,
        Bypass  = 2,
        Att5dB  = 3,
        Att10dB = 4,
        Att15dB = 5
    };

    struct PreselectorSlotConfig {
        bool enabled = false;
        double minHz = 0.0;
        double maxHz = 0.0;
    };

    struct GpsStatus {
        bool detected = false;
        bool fixValid = false;
        int fixQuality = 0;      // 0 = No fix, 1 = GPS fix, 2 = DGPS fix
        int satellites = 0;
        std::string port;        // e.g. "/dev/ttyACM0"
    };

    struct ClockStatus {
        bool valid = false;
        bool pllLocked = false;
        bool ref10MhzPresent = false;
        uint8_t rawRegDA = 0xFF;
    };

    struct DeviceInfo {
        uint8_t bus = 0;
        uint8_t address = 0;
        std::string serial;
        bool bootloaderMode = false;
    };

    using IQCallback = std::function<void(const int32_t* interleavedIQ, size_t numComplexSamples)>;
    using FloatIQCallback = std::function<void(const float* interleavedIQ, size_t numComplexSamples)>;

    class Device {
    public:
        Device();
        ~Device();

        Device(const Device&) = delete;
        Device& operator=(const Device&) = delete;

        static std::vector<DeviceInfo> enumerate();
        static std::vector<double> getSupportedSampleRates();

        bool open(const std::string& firmwareDir = "/usr/local/share/elads3", double initialSampleRateHz = 3072000.0);
        void close();
        bool isOpen() const { return _handle != nullptr; }
        std::string getSerial() const { return _serial; }

        // Clock synthesizer (Si5338) & 10 MHz reference status
        ClockStatus queryClockStatus() const;

        // Internal u-blox GNSS receiver (1546:01a9) status
        GpsStatus queryGpsStatus() const;

        bool setFrequency(double freqHz);
        double getFrequency() const { return _frequencyHz; }

        bool setSampleRate(double sampleRateHz);
        double getSampleRate() const { return _sampleRateHz; }

        bool setAntenna(AntennaPort port);
        AntennaPort getAntenna() const { return _antenna; }

        bool setAttenuator(int attDb);
        int getAttenuator() const { return _attenuatorDb; }

        bool setLna(bool enable);
        bool getLna() const { return _lnaEnabled; }

        // Bias-Tee 1 (active only when HF-2 antenna port is selected)
        bool setBiasTeeHf(bool enable);
        bool getBiasTeeHf() const { return _biasTeeHf; }

        // Bias-Tee 2 (active on VHF/UHF port or DCN module)
        bool setBiasTeeVhf(bool enable);
        bool getBiasTeeVhf() const { return _biasTeeVhf; }

        // Hardware detection of the optional internal Downconverter Module (1721:0630)
        bool hasDownconverter() const { return _hasDownconverter; }

        // Optional automatic DCM power & routing above 108 MHz
        bool setDownconverterAutoSwitch(bool enable);
        bool getDownconverterAutoSwitch() const { return _dcnAutoSwitch; }

        // Step 1: Power on/off the internal Downconverter Module (DCM), open 1721:0630, and load EEPROM tables
        bool setDownconverterPower(bool enable);
        bool getDownconverterPower() const { return _dcnPowered; }

        // Step 2: Route RF path through the powered DCM and tune via its synthesizer
        bool setDownconverterActive(bool enable);
        bool getDownconverterActive() const { return _dcnActive; }

        // DCM 6-step RF gain/attenuator control matching FDM-SW2
        bool setDcmGainMode(DcmGainMode mode);
        DcmGainMode getDcmGainMode() const { return _dcmGainMode; }

        // Factory-calibrated DCM front-end gain in dB for the active sub-band and gain stage
        double getDcmCalibratedGainDb() const { return _dcnCalibratedGainDb; }

        // Enable/disable FDM-SW2 style IQ level normalization using EEPROM gainCal tables
        void setDcmGainCalibration(bool enable);
        bool getDcmGainCalibration() const { return _dcnGainCalEnabled; }
        float getDcmGainScale() const { return _dcnGainScale.load(std::memory_order_relaxed); }

        // Backward-compatible alias for setDownconverterActive
        bool setDownconverter(bool enable) { return setDownconverterActive(enable); }
        bool getDownconverter() const { return _dcnActive; }

        // Internal fixed RF filters (HF 0-54 MHz LPF & FM 68.88-108 MHz BPF).
        bool setInternalFilterBypass(bool enable);
        bool getInternalFilterBypass() const { return _internalFilterBypass; }

        // Plug-in preselector board (8 physical slots: Slot 1..8):
        // 0 = Auto band selection based on configured slot ranges, 1..8 = Force specific slot
        bool setPreselectorSlot(int slot);
        int getPreselectorSlot() const { return _preselectorSlot; }

        // Slot containing the bypass jumper board (1..8, default 8). Set to 0 if all 8 slots contain filters.
        bool setPreselectorBypassSlot(int slot);
        int getPreselectorBypassSlot() const { return _preselectorBypassSlot; }

        // Configure frequency range (in Hz) for a specific slot (1..8)
        bool setPreselectorSlotRange(int slot, bool enabled, double minHz, double maxHz);
        PreselectorSlotConfig getPreselectorSlotRange(int slot) const;

        // Convenience parser for UI strings: "0 0" / "off" (disabled), "bypass", or "min max" in MHz
        bool setPreselectorSlotSpec(int slot, const std::string& specMhz);
        std::string getPreselectorSlotSpec(int slot) const;

        // Preselector configuration persistence (user ~/.config/elads3/preselectors.conf -> /etc/elads3/preselectors.conf)
        static std::string getUserPreselectorConfigPath();
        static std::string getSystemPreselectorConfigPath();
        std::string getActivePreselectorConfigPath() const;
        bool loadPreselectorConfig(const std::string& explicitPath = "", bool quiet = false);
        bool savePreselectorConfig(const std::string& explicitPath = "") const;

        bool startStream(IQCallback callback);
        bool startStreamFloat(FloatIQCallback callback);
        void stopStream();
        bool isStreaming() const { return _streaming.load(); }

    private:
        struct DcnBandEntry {
            uint32_t freqMin = 0xFFFFFFFF;
            uint32_t lo1Freq = 0;
            uint32_t lo2Freq = 0;
            uint32_t ddcBaseFreq = 0;
            uint8_t  flags1 = 0;
            uint8_t  flags2 = 0;
            int16_t  gainCal[4] = {0, 0, 0, 0};
            uint32_t freqMax = 0;
            uint16_t reserved = 0;
        };

        struct DcnFilterPoint {
            uint32_t freq = 0xFFFFFFFF;
            uint8_t  swFlags = 0;
            uint16_t dac1 = 0;
            uint16_t dac2 = 0;
        };

        bool ctrlWrite(uint8_t request, uint16_t value, uint16_t index, const uint8_t* data, uint16_t length);
        bool ctrlWriteEmpty(uint8_t request, uint16_t value, uint16_t index);
        bool ctrlRead(uint8_t request, uint16_t value, uint16_t index, uint8_t* data, uint16_t length) const;

        bool uploadFx3Firmware(const std::string& segmentsTxtPath);
        bool initSi5338();
        bool enableDcnClockRef();
        bool uploadFpgaBitstream(const std::string& bitstreamPath);
        std::string bitstreamPathForRate(double sampleRateHz) const;

        // DCM HID (1721:0630) low-level protocol helpers
        bool probeDownconverterHardware();
        bool openDcnHid();
        void closeDcnHid();
        bool dcnHidWrite(uint8_t cmd, const uint8_t* payload, size_t payloadLen);
        bool dcnHidTransact(uint8_t cmd, uint8_t subIdx, uint8_t outPacket[64]);
        bool loadDcnCalibrationTables();
        void interpolateDcnFilter(uint32_t freqHz, uint8_t& outSwFlags, uint16_t& outDac1, uint16_t& outDac2) const;
        void updateDcnCalibratedGain(size_t bandIdx, const DcnBandEntry& band);
        void refreshDcnGainScale();
        bool tuneDcnHardware(double freqHz, bool forceUpdate);
        bool applyDcnFrontEndControls();

        void reloadPreselectorConfigIfModified();
        int resolveActivePreselectorSlot(double freqHz) const;
        bool applyFrontEndState(bool fullUpdate = false);
        void streamLoop();

        libusb_context* _ctx = nullptr;
        libusb_device_handle* _handle = nullptr;
        libusb_device_handle* _dcnHandle = nullptr;
        uint8_t _dcnEpOut = 0x01;
        uint8_t _dcnEpIn = 0x81;

        std::string _firmwareDir = "/usr/local/share/elads3";
        std::string _serial = "Unknown";
        std::string _loadedBitstream;
        double _frequencyHz = 14200000.0;
        double _sampleRateHz = 3072000.0;
        AntennaPort _antenna = AntennaPort::HF1;
        int _attenuatorDb = 0;
        bool _lnaEnabled = true;
        bool _biasTeeHf = false;
        bool _biasTeeVhf = false;

        bool _hasDownconverter = false;
        bool _dcnAutoSwitch = false;
        bool _dcnPowered = false;
        bool _dcnActive = false;
        DcmGainMode _dcmGainMode = DcmGainMode::Preamp1;
        double _dcnCalibratedGainDb = 0.0;
        bool _dcnGainCalEnabled = false;
        std::atomic<float> _dcnGainScale{1.0f};
        size_t _dcnActiveBandIdx = 999;
        bool _dcnClockConfigured = false;
        double _dcnIfFreqHz = 41000000.0;
        std::atomic<bool> _dcnInvertSpectrum{false};
        std::array<DcnBandEntry, 48> _dcnBands{};
        std::array<DcnFilterPoint, 36> _dcnFilters{};

        // Cached DCM register state for dirtyMask computation
        uint32_t _dcnPrevSynth1 = 0xFFFFFFFF;
        uint32_t _dcnPrevSynth2 = 0xFFFFFFFF;
        uint8_t  _dcnPrevRoute0 = 0xFF;
        uint8_t  _dcnPrevRoute1 = 0xFF;
        uint8_t  _dcnPrevRoute2 = 0xFF;
        uint8_t  _dcnPrevRoute3 = 0xFF;
        uint8_t  _dcnPrevSwFlags = 0xFF;
        uint16_t _dcnPrevDac1 = 0xFFFF;
        uint16_t _dcnPrevDac2 = 0xFFFF;

        bool _internalFilterBypass = false;

        bool _preselectorAutoSave = false;
        std::string _loadedPreselectorPath;
        long long _loadedPreselectorMtime = 0;
        int _preselectorSlot = 0;       // 0 = Auto, 1..8 = Manual slot
        int _preselectorBypassSlot = 8; // 0 = None, 1..8 = Jumper slot (factory default = 8)
        int _activeSlot = 8;
        std::array<PreselectorSlotConfig, 8> _preselectorSlots{};

        IQCallback _callback;
        FloatIQCallback _floatCallback;
        std::atomic<bool> _streaming{false};
        std::thread _streamThread;
    };

} // namespace elads3
