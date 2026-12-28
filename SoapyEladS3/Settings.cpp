#include "SoapyEladS3.hpp"
#include <SoapySDR/Logger.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

SoapyEladS3::SoapyEladS3(const SoapySDR::Kwargs& args) {
    std::string firmwareDir = "/usr/local/share/elads3";
    auto it = args.find("firmware_dir");
    if (it != args.end() && !it->second.empty()) {
        firmwareDir = it->second;
    }

    if (!_dev.open(firmwareDir)) {
        throw std::runtime_error("SoapyEladS3: failed to open ELAD FDM-S3 device");
    }

    auto autoIt = args.find("dcn_auto");
    if (autoIt != args.end() &&
        (autoIt->second == "true" || autoIt->second == "1" || autoIt->second == "ON" || autoIt->second == "on")) {
        if (_dev.hasDownconverter()) {
            _dev.setDownconverterAutoSwitch(true);
        }
    }
}

SoapyEladS3::~SoapyEladS3() {
    _dev.close();
}

SoapySDR::Kwargs SoapyEladS3::getHardwareInfo() const {
    SoapySDR::Kwargs info;
    info["origin"] = "ELAD";
    info["model"] = _dev.hasDownconverter() ? "FDM-S3 + DCM" : "FDM-S3";
    info["serial"] = _dev.getSerial();
    info["dcm_detected"] = _dev.hasDownconverter() ? "true" : "false";

    auto clk = _dev.queryClockStatus();
    if (clk.valid) {
        info["clock_si5338"] = clk.pllLocked ? "running" : "init";
    }

    auto gps = _dev.queryGpsStatus();
    info["gps_detected"] = gps.detected ? "true" : "false";
    if (gps.detected) {
        if (!gps.port.empty()) {
            info["gps_port"] = gps.port;
        }
        info["gps_fix"] = gps.fixValid ? "locked" : "no_fix";
        info["gps_satellites"] = std::to_string(gps.satellites);
    }

    return info;
}

size_t SoapyEladS3::getNumChannels(const int direction) const {
    return (direction == SOAPY_SDR_RX) ? 1 : 0;
}

bool SoapyEladS3::getFullDuplex(const int direction, const size_t /*channel*/) const {
    (void)direction;
    return false;
}

std::vector<std::string> SoapyEladS3::listAntennas(const int direction, const size_t /*channel*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    return {"HF-1", "HF-2", "VHF/UHF"};
}

void SoapyEladS3::setAntenna(const int direction, const size_t /*channel*/, const std::string& name) {
    if (direction != SOAPY_SDR_RX) return;

    elads3::AntennaPort port = elads3::AntennaPort::HF1;
    if (name == "HF-2") {
        port = elads3::AntennaPort::HF2;
    } else if (name == "VHF/UHF") {
        port = elads3::AntennaPort::VHF_UHF;
    }
    _dev.setAntenna(port);
}

std::string SoapyEladS3::getAntenna(const int direction, const size_t /*channel*/) const {
    (void)direction;
    switch (_dev.getAntenna()) {
        case elads3::AntennaPort::HF2: return "HF-2";
        case elads3::AntennaPort::VHF_UHF: return "VHF/UHF";
        default: return "HF-1";
    }
}

std::vector<std::string> SoapyEladS3::listGains(const int direction, const size_t /*channel*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    return {"ATT"};
}

bool SoapyEladS3::hasGainMode(const int direction, const size_t /*channel*/) const {
    (void)direction;
    return false;
}

void SoapyEladS3::setGain(const int direction, const size_t channel, const double value) {
    setGain(direction, channel, "ATT", value);
}

void SoapyEladS3::setGain(const int direction, const size_t /*channel*/, const std::string& name, const double value) {
    if (direction != SOAPY_SDR_RX) return;

    if (name == "ATT") {
        double clamped = std::max(-18.0, std::min(0.0, value));
        int attSteps = static_cast<int>(std::llround(-clamped / 6.0));
        _attenuatorDb = attSteps * 6;
        _dev.setAttenuator(_attenuatorDb);
    }
}

double SoapyEladS3::getGain(const int direction, const size_t channel) const {
    return getGain(direction, channel, "ATT");
}

double SoapyEladS3::getGain(const int direction, const size_t /*channel*/, const std::string& name) const {
    (void)direction;
    if (name == "ATT") {
        return -static_cast<double>(_attenuatorDb);
    }
    return 0.0;
}

SoapySDR::Range SoapyEladS3::getGainRange(const int direction, const size_t channel) const {
    return getGainRange(direction, channel, "ATT");
}

SoapySDR::Range SoapyEladS3::getGainRange(const int direction, const size_t /*channel*/, const std::string& name) const {
    (void)direction;
    if (name == "ATT") {
        return SoapySDR::Range(-18.0, 0.0, 6.0);
    }
    return SoapySDR::Range(0.0, 0.0);
}

void SoapyEladS3::setFrequency(
    const int direction,
    const size_t /*channel*/,
    const std::string& name,
    const double frequency,
    const SoapySDR::Kwargs& /*args*/) {
    if (direction != SOAPY_SDR_RX) return;
    if (!name.empty() && name != "RF") return;
    _dev.setFrequency(frequency);
}

double SoapyEladS3::getFrequency(const int direction, const size_t /*channel*/, const std::string& /*name*/) const {
    (void)direction;
    return _dev.getFrequency();
}

std::vector<std::string> SoapyEladS3::listFrequencies(const int direction, const size_t /*channel*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    return {"RF"};
}

SoapySDR::RangeList SoapyEladS3::getFrequencyRange(
    const int direction,
    const size_t /*channel*/,
    const std::string& /*name*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    const double maxFreq = _dev.hasDownconverter() ? 4250000000.0 : 108000000.0;
    return {SoapySDR::Range(9000.0, maxFreq)};
}

void SoapyEladS3::setSampleRate(const int direction, const size_t /*channel*/, const double rate) {
    if (direction != SOAPY_SDR_RX) return;
    _dev.setSampleRate(rate);
}

double SoapyEladS3::getSampleRate(const int direction, const size_t /*channel*/) const {
    (void)direction;
    return _dev.getSampleRate();
}

std::vector<double> SoapyEladS3::listSampleRates(const int direction, const size_t /*channel*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    return _dev.getSupportedSampleRates();
}

void SoapyEladS3::setBandwidth(const int direction, const size_t /*channel*/, const double /*bw*/) {
    (void)direction;
}

double SoapyEladS3::getBandwidth(const int direction, const size_t /*channel*/) const {
    (void)direction;
    return _dev.getSampleRate();
}

SoapySDR::RangeList SoapyEladS3::getBandwidthRange(const int direction, const size_t /*channel*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    return {SoapySDR::Range(192000.0, 24576000.0)};
}

SoapySDR::ArgInfoList SoapyEladS3::getSettingInfo() const {
    SoapySDR::ArgInfoList settings;
    const bool hasDcm = _dev.hasDownconverter();

    SoapySDR::ArgInfo lnaArg;
    lnaArg.key = "vhf_lna";
    lnaArg.name = "VHF LNA Preamp";
    lnaArg.description = "Enable VHF/UHF low-noise preamplifier";
    lnaArg.type = SoapySDR::ArgInfo::BOOL;
    lnaArg.value = "true";
    settings.push_back(lnaArg);

    SoapySDR::ArgInfo biasHfArg;
    biasHfArg.key = "bias_tee_hf";
    biasHfArg.name = "Bias-Tee 1 (HF-2)";
    biasHfArg.description = "Enable DC Bias-Tee on HF-2 antenna port (OFF by default)";
    biasHfArg.type = SoapySDR::ArgInfo::BOOL;
    biasHfArg.value = "false";
    settings.push_back(biasHfArg);

    SoapySDR::ArgInfo biasVhfArg;
    biasVhfArg.key = "bias_tee_vhf";
    biasVhfArg.name = hasDcm ? "Bias-Tee 2 (VHF / DCN)" : "Bias-Tee 2 (VHF/UHF)";
    biasVhfArg.description = hasDcm
        ? "Enable DC Bias-Tee on VHF/UHF port or DCN module (OFF by default)"
        : "Enable DC Bias-Tee on VHF/UHF antenna port (OFF by default)";
    biasVhfArg.type = SoapySDR::ArgInfo::BOOL;
    biasVhfArg.value = "false";
    settings.push_back(biasVhfArg);

    if (hasDcm) {
        SoapySDR::ArgInfo dcnAutoArg;
        dcnAutoArg.key = "dcn_auto";
        dcnAutoArg.name = "DCM Auto-Switch (>108 MHz)";
        dcnAutoArg.description = "Automatically power on and route RF through DCM when tuning above 108 MHz";
        dcnAutoArg.type = SoapySDR::ArgInfo::BOOL;
        dcnAutoArg.value = "false";
        settings.push_back(dcnAutoArg);

        SoapySDR::ArgInfo dcnPowerArg;
        dcnPowerArg.key = "dcn_power";
        dcnPowerArg.name = "DCM Power";
        dcnPowerArg.description = "Power on internal SHF Downconverter Module (DCM) and load calibration";
        dcnPowerArg.type = SoapySDR::ArgInfo::BOOL;
        dcnPowerArg.value = "false";
        settings.push_back(dcnPowerArg);

        SoapySDR::ArgInfo dcnEnableArg;
        dcnEnableArg.key = "dcn_enable";
        dcnEnableArg.name = "Enable DCM";
        dcnEnableArg.description = "Route RF through powered DCM (108 MHz - 4.25 GHz)";
        dcnEnableArg.type = SoapySDR::ArgInfo::BOOL;
        dcnEnableArg.value = "false";
        settings.push_back(dcnEnableArg);

        SoapySDR::ArgInfo dcmGainArg;
        dcmGainArg.key = "dcm_gain";
        dcmGainArg.name = "DCM RF Gain";
        dcmGainArg.description = "DCM front-end gain/attenuator stage (matches FDM-SW2)";
        dcmGainArg.type = SoapySDR::ArgInfo::STRING;
        dcmGainArg.value = "1";
        dcmGainArg.options = {"0", "1", "2", "3", "4", "5"};
        dcmGainArg.optionNames = {
            "Preamp 2",
            "Preamp 1",
            "Bypass",
            "ATT 5dB",
            "ATT 10dB",
            "ATT 15dB"
        };
        settings.push_back(dcmGainArg);

        SoapySDR::ArgInfo dcmCalArg;
        dcmCalArg.key = "dcm_gain_cal";
        dcmCalArg.name = "DCM Gain Calibration (SW2 Level)";
        dcmCalArg.description = "Compensate IQ level using factory EEPROM gainCal tables (OFF = raw IQ)";
        dcmCalArg.type = SoapySDR::ArgInfo::BOOL;
        dcmCalArg.value = "false";
        settings.push_back(dcmCalArg);
    }

    SoapySDR::ArgInfo intFilterArg;
    intFilterArg.key = "internal_filter_bypass";
    intFilterArg.name = "Internal RF Filter Bypass";
    intFilterArg.description = "Bypass internal HF (0-54 MHz) and FM (68.88-108 MHz) filters";
    intFilterArg.type = SoapySDR::ArgInfo::BOOL;
    intFilterArg.value = "false";
    settings.push_back(intFilterArg);

    SoapySDR::ArgInfo slotArg;
    slotArg.key = "preselector_slot";
    slotArg.name = "Preselector Mode";
    slotArg.description = "0 = Auto band selection based on slot ranges, 1..8 = Force specific slot";
    slotArg.type = SoapySDR::ArgInfo::STRING;
    slotArg.value = "0";
    slotArg.options = {"0", "1", "2", "3", "4", "5", "6", "7", "8"};
    slotArg.optionNames = {
        "Auto",
        "Slot 1",
        "Slot 2",
        "Slot 3",
        "Slot 4",
        "Slot 5",
        "Slot 6",
        "Slot 7",
        "Slot 8"
    };
    settings.push_back(slotArg);

    SoapySDR::ArgInfo bypassSlotArg;
    bypassSlotArg.key = "preselector_bypass_slot";
    bypassSlotArg.name = "Preselector Bypass Slot";
    bypassSlotArg.description = "Slot containing the bypass jumper (None if all 8 slots contain filters)";
    bypassSlotArg.type = SoapySDR::ArgInfo::STRING;
    bypassSlotArg.value = "8";
    bypassSlotArg.options = {"8", "7", "6", "5", "4", "3", "2", "1", "0"};
    bypassSlotArg.optionNames = {
        "Slot 8 (Default)",
        "Slot 7",
        "Slot 6",
        "Slot 5",
        "Slot 4",
        "Slot 3",
        "Slot 2",
        "Slot 1",
        "None (8 Filters)"
    };
    settings.push_back(bypassSlotArg);

    for (int slot = 1; slot <= 8; ++slot) {
        SoapySDR::ArgInfo minArg;
        minArg.key = "preselector_slot_" + std::to_string(slot) + "_min";
        minArg.name = "Slot " + std::to_string(slot) + " Min (kHz)";
        minArg.description = "Start frequency in kHz (0 = disabled)";
        minArg.type = SoapySDR::ArgInfo::INT;
        minArg.value = "0";
        settings.push_back(minArg);

        SoapySDR::ArgInfo maxArg;
        maxArg.key = "preselector_slot_" + std::to_string(slot) + "_max";
        maxArg.name = "Slot " + std::to_string(slot) + " Max (kHz)";
        maxArg.description = "Stop frequency in kHz (0 = disabled)";
        maxArg.type = SoapySDR::ArgInfo::INT;
        maxArg.value = (slot == 8) ? "54000" : "0";
        settings.push_back(maxArg);
    }

    return settings;
}

void SoapyEladS3::writeSetting(const std::string& key, const std::string& value) {
    auto parseBool = [](const std::string& v) {
        return (v == "true" || v == "1" || v == "ON" || v == "on");
    };

    if (key == "vhf_lna") {
        _lnaEnabled = parseBool(value);
        _dev.setLna(_lnaEnabled);
    } else if (key == "bias_tee_hf") {
        _dev.setBiasTeeHf(parseBool(value));
    } else if (key == "bias_tee_vhf") {
        _dev.setBiasTeeVhf(parseBool(value));
    } else if (key == "dcn_auto") {
        if (_dev.hasDownconverter()) {
            _dev.setDownconverterAutoSwitch(parseBool(value));
        }
    } else if (key == "dcn_power") {
        if (_dev.hasDownconverter()) {
            _dev.setDownconverterPower(parseBool(value));
        }
    } else if (key == "dcn_enable") {
        if (_dev.hasDownconverter()) {
            _dev.setDownconverterActive(parseBool(value));
        }
    } else if (key == "dcm_gain") {
        if (_dev.hasDownconverter()) {
            int mode = 1;
            try {
                mode = std::stoi(value);
            } catch (...) {
                mode = 1;
            }
            if (mode < 0) mode = 0;
            if (mode > 5) mode = 5;
            _dev.setDcmGainMode(static_cast<elads3::DcmGainMode>(mode));
        }
    } else if (key == "dcm_gain_cal") {
        if (_dev.hasDownconverter()) {
            _dev.setDcmGainCalibration(parseBool(value));
        }
    } else if (key == "internal_filter_bypass") {
        _dev.setInternalFilterBypass(parseBool(value));
    } else if (key == "preselector_slot") {
        int slot = 0;
        try {
            slot = std::stoi(value);
        } catch (...) {
            slot = 0;
        }
        _dev.setPreselectorSlot(slot);
    } else if (key == "preselector_bypass_slot") {
        int slot = 8;
        try {
            slot = std::stoi(value);
        } catch (...) {
            slot = 8;
        }
        _dev.setPreselectorBypassSlot(slot);
    } else if (key.rfind("preselector_slot_", 0) == 0) {
        std::string rest = key.substr(17);
        size_t usPos = rest.find('_');
        if (usPos == std::string::npos) return;

        int slot = 0;
        try {
            slot = std::stoi(rest.substr(0, usPos));
        } catch (...) {
            return;
        }
        if (slot < 1 || slot > 8) return;

        double khz = 0.0;
        try {
            khz = std::stod(value);
        } catch (...) {
            khz = 0.0;
        }
        if (khz < 0.0) khz = 0.0;

        auto cfg = _dev.getPreselectorSlotRange(slot);
        std::string suffix = rest.substr(usPos + 1);
        if (suffix == "min") {
            cfg.minHz = khz * 1e3;
        } else if (suffix == "max") {
            cfg.maxHz = khz * 1e3;
        } else {
            return;
        }

        bool enabled = (cfg.minHz > 0.0 || cfg.maxHz > 0.0);
        _dev.setPreselectorSlotRange(slot, enabled, cfg.minHz, cfg.maxHz);
    }
}

std::string SoapyEladS3::readSetting(const std::string& key) const {
    if (key == "vhf_lna") {
        return _dev.getLna() ? "true" : "false";
    }
    if (key == "bias_tee_hf") {
        return _dev.getBiasTeeHf() ? "true" : "false";
    }
    if (key == "bias_tee_vhf") {
        return _dev.getBiasTeeVhf() ? "true" : "false";
    }
    if (key == "dcn_auto") {
        return _dev.getDownconverterAutoSwitch() ? "true" : "false";
    }
    if (key == "dcn_power") {
        return _dev.getDownconverterPower() ? "true" : "false";
    }
    if (key == "dcn_enable") {
        return _dev.getDownconverterActive() ? "true" : "false";
    }
    if (key == "dcm_gain") {
        return std::to_string(static_cast<int>(_dev.getDcmGainMode()));
    }
    if (key == "dcm_gain_cal") {
        return _dev.getDcmGainCalibration() ? "true" : "false";
    }
    if (key == "internal_filter_bypass") {
        return _dev.getInternalFilterBypass() ? "true" : "false";
    }
    if (key == "preselector_slot") {
        return std::to_string(_dev.getPreselectorSlot());
    }
    if (key == "preselector_bypass_slot") {
        return std::to_string(_dev.getPreselectorBypassSlot());
    }
    if (key.rfind("preselector_slot_", 0) == 0) {
        std::string rest = key.substr(17);
        size_t usPos = rest.find('_');
        if (usPos == std::string::npos) return "0";

        int slot = 0;
        try {
            slot = std::stoi(rest.substr(0, usPos));
        } catch (...) {
            return "0";
        }
        if (slot < 1 || slot > 8) return "0";

        auto cfg = _dev.getPreselectorSlotRange(slot);
        std::string suffix = rest.substr(usPos + 1);
        double hz = (suffix == "min") ? cfg.minHz : cfg.maxHz;
        long long khz = std::llround(hz / 1e3);
        return std::to_string(khz);
    }
    return "";
}
