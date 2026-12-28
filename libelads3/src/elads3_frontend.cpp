#include "elads3_internal.hpp"
#include <sstream>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <filesystem>
#include <cstdlib>
#include <cmath>
#include <algorithm>
#include <unistd.h>

namespace elads3 {

    std::string Device::getActivePreselectorConfigPath() const {
        return _loadedPreselectorPath.empty() ? "(built-in defaults)" : _loadedPreselectorPath;
    }

    std::string Device::getUserPreselectorConfigPath() {
        const char* xdg = std::getenv("XDG_CONFIG_HOME");
        if (xdg && xdg[0] != '\0') {
            return std::string(xdg) + "/elads3/preselectors.conf";
        }
        const char* home = std::getenv("HOME");
        if (home && home[0] != '\0') {
            return std::string(home) + "/.config/elads3/preselectors.conf";
        }
        return "";
    }

    std::string Device::getSystemPreselectorConfigPath() {
        return "/etc/elads3/preselectors.conf";
    }

    bool Device::loadPreselectorConfig(const std::string& explicitPath, bool quiet) {
        namespace fs = std::filesystem;
        std::error_code ec;

        std::vector<std::string> candidates;
        if (!explicitPath.empty()) {
            candidates.push_back(explicitPath);
        } else {
            std::string userPath = getUserPreselectorConfigPath();
            if (!userPath.empty()) candidates.push_back(userPath);
            candidates.push_back(getSystemPreselectorConfigPath());
        }

        std::string chosenPath;
        for (const auto& p : candidates) {
            if (!p.empty() && fs::exists(p, ec)) {
                chosenPath = p;
                break;
            }
        }

        if (chosenPath.empty()) {
            return false;
        }

        std::ifstream file(chosenPath);
        if (!file.is_open()) {
            return false;
        }

        std::array<PreselectorSlotConfig, 8> loadedSlots{};
        int loadedMode = _preselectorSlot;
        int loadedBypass = _preselectorBypassSlot;

        std::string line;
        while (std::getline(file, line)) {
            size_t commentPos = line.find('#');
            if (commentPos != std::string::npos) {
                line = line.substr(0, commentPos);
            }
            size_t eqPos = line.find('=');
            if (eqPos == std::string::npos) continue;

            std::string key = internal::trimAndLower(line.substr(0, eqPos));
            std::string val = internal::trimAndLower(line.substr(eqPos + 1));
            if (key.empty() || val.empty()) continue;

            try {
                if (key == "preselector_mode" || key == "preselector_slot") {
                    int m = std::stoi(val);
                    loadedMode = std::max(0, std::min(8, m));
                } else if (key == "bypass_slot" || key == "preselector_bypass_slot") {
                    int b = std::stoi(val);
                    loadedBypass = std::max(0, std::min(8, b));
                } else if (key.rfind("slot", 0) == 0 && key.size() >= 9) {
                    int slotNum = key[4] - '0';
                    if (slotNum >= 1 && slotNum <= 8) {
                        double hz = std::max(0.0, std::stod(val));
                        if (key.substr(5) == "_min") {
                            loadedSlots[slotNum - 1].minHz = hz;
                        } else if (key.substr(5) == "_max") {
                            loadedSlots[slotNum - 1].maxHz = hz;
                        }
                    }
                }
            } catch (...) {
            }
        }

        for (int i = 0; i < 8; ++i) {
            if (loadedSlots[i].minHz > loadedSlots[i].maxHz) {
                std::swap(loadedSlots[i].minHz, loadedSlots[i].maxHz);
            }
            loadedSlots[i].enabled = (loadedSlots[i].minHz > 0.0 || loadedSlots[i].maxHz > 0.0);
        }

        if (loadedBypass >= 1 && loadedBypass <= 8) {
            if (!loadedSlots[loadedBypass - 1].enabled) {
                loadedSlots[loadedBypass - 1] = {true, 0.0, 54000000.0};
            }
        }

        _preselectorSlots = loadedSlots;
        _preselectorSlot = loadedMode;
        _preselectorBypassSlot = loadedBypass;

        _loadedPreselectorPath = chosenPath;
        auto ftime = fs::last_write_time(chosenPath, ec);
        _loadedPreselectorMtime = ec ? 0 : ftime.time_since_epoch().count();
        if (!quiet) {
            std::cout << "[elads3] Loaded HF preselector configuration from " << chosenPath << std::endl;
        }
        return true;
    }

    bool Device::savePreselectorConfig(const std::string& explicitPath) const {
        namespace fs = std::filesystem;
        std::error_code ec;

        std::string targetPath = explicitPath;
        if (targetPath.empty()) {
            if (::geteuid() == 0) {
                targetPath = getSystemPreselectorConfigPath();
            } else {
                targetPath = getUserPreselectorConfigPath();
            }
        }
        if (targetPath.empty()) return false;

        fs::path p(targetPath);
        if (p.has_parent_path()) {
            fs::create_directories(p.parent_path(), ec);
        }

        std::ofstream out(targetPath, std::ios::trunc);
        if (!out.is_open()) {
            std::cerr << "[elads3] Failed to save preselector configuration to " << targetPath << std::endl;
            return false;
        }

        out << "# ELAD FDM-S3 HF Preselector Board Configuration\n"
            << "# Frequencies are specified in Hz.\n"
            << "# User override path: ~/.config/elads3/preselectors.conf\n"
            << "# System-wide path:   /etc/elads3/preselectors.conf\n\n"
            << "preselector_mode = " << _preselectorSlot << "\n"
            << "bypass_slot = " << _preselectorBypassSlot << "\n\n";

        for (int i = 0; i < 8; ++i) {
            long long minHz = _preselectorSlots[i].enabled ? std::llround(_preselectorSlots[i].minHz) : 0;
            long long maxHz = _preselectorSlots[i].enabled ? std::llround(_preselectorSlots[i].maxHz) : 0;
            out << "slot" << (i + 1) << "_min = " << minHz << "\n";
            out << "slot" << (i + 1) << "_max = " << maxHz << "\n";
        }
        out.flush();
        return out.good();
    }

    void Device::reloadPreselectorConfigIfModified() {
        namespace fs = std::filesystem;
        std::error_code ec;
        std::string activePath = getUserPreselectorConfigPath();
        if (activePath.empty() || !fs::exists(activePath, ec)) {
            activePath = getSystemPreselectorConfigPath();
        }
        if (activePath.empty() || !fs::exists(activePath, ec)) return;
        auto ftime = fs::last_write_time(activePath, ec);
        long long mtime = ec ? 0 : ftime.time_since_epoch().count();
        if (activePath != _loadedPreselectorPath || mtime != _loadedPreselectorMtime) {
            loadPreselectorConfig(activePath);
        }
    }

    int Device::resolveActivePreselectorSlot(double freqHz) const {
        if (_preselectorSlot >= 1 && _preselectorSlot <= 8) {
            return _preselectorSlot;
        }

        if (freqHz <= 54000000.0 && _antenna != AntennaPort::VHF_UHF && !_dcnActive) {
            for (int i = 0; i < 8; ++i) {
                int slotNum = i + 1;
                if (slotNum == _preselectorBypassSlot) continue;
                const auto& cfg = _preselectorSlots[i];
                if (cfg.enabled && freqHz >= cfg.minHz && freqHz <= cfg.maxHz) {
                    return slotNum;
                }
            }
        }

        if (_preselectorBypassSlot >= 1 && _preselectorBypassSlot <= 8) {
            return _preselectorBypassSlot;
        }

        int bestSlot = 8;
        double bestDist = 1e18;
        for (int i = 0; i < 8; ++i) {
            const auto& cfg = _preselectorSlots[i];
            if (!cfg.enabled) continue;
            double dist = 0.0;
            if (freqHz < cfg.minHz) dist = cfg.minHz - freqHz;
            else if (freqHz > cfg.maxHz) dist = freqHz - cfg.maxHz;
            if (dist < bestDist) {
                bestDist = dist;
                bestSlot = i + 1;
            }
        }
        return bestSlot;
    }

    bool Device::applyFrontEndState(bool fullUpdate) {
        if (!_handle) return false;

        bool ok = true;
        double ddcFreq = _frequencyHz;

        if (_dcnActive && _dcnPowered) {
            ok &= tuneDcnHardware(_frequencyHz, fullUpdate);
            ddcFreq = _dcnIfFreqHz;
        } else {
            if (ddcFreq < 9000.0) ddcFreq = 9000.0;
            if (ddcFreq > 180000000.0) ddcFreq = 180000000.0;
        }

        uint64_t ftw64 = static_cast<uint64_t>(std::llround((ddcFreq / internal::ADC_CLOCK_HZ) * 4294967296.0));
        uint32_t ftw = static_cast<uint32_t>(ftw64 & 0xFFFFFFFFULL);
        uint8_t ftwBytes[4] = {
            static_cast<uint8_t>(ftw & 0xFF),
            static_cast<uint8_t>((ftw >> 8) & 0xFF),
            static_cast<uint8_t>((ftw >> 16) & 0xFF),
            static_cast<uint8_t>((ftw >> 24) & 0xFF)
        };

        ok &= ctrlWrite(188, 0x0001, 4, ftwBytes, 4);

        if (fullUpdate) {
            if (_dcnPowered) {
                applyDcnFrontEndControls();
            }

            bool isVhfOrDcn = (_antenna == AntennaPort::VHF_UHF) || _dcnActive;
            uint8_t ctrlByte0 = 0xD4;
            uint8_t ctrlByte1 = 0x00;
            uint8_t decimByte = 0x04;

            if (isVhfOrDcn) {
                if (_dcnActive) {
                    bool sw2IfAtt = (_dcmGainMode == DcmGainMode::Att10dB ||
                                     _dcmGainMode == DcmGainMode::Att15dB ||
                                     _attenuatorDb >= 6);
                    ctrlByte0 = sw2IfAtt ? 0x34 : 0x14;
                } else {
                    if (_attenuatorDb >= 18) ctrlByte0 = 0x32;
                    else if (_attenuatorDb >= 12) ctrlByte0 = 0x12;
                    else if (_attenuatorDb >= 6) ctrlByte0 = 0x36;
                    else ctrlByte0 = 0x16;

                    if (!_internalFilterBypass && ddcFreq > 68880000.0 && ddcFreq <= 108000000.0) {
                        ctrlByte1 |= 0x40;
                    }
                }

                if (_biasTeeVhf) {
                    decimByte |= 0x10;
                    if (!_dcnActive) {
                        ctrlByte1 |= 0x01;
                    }
                }
            } else {
                ctrlByte0 = (_antenna == AntennaPort::HF2) ? 0xCC : 0xD4;
                if (_attenuatorDb >= 18) ctrlByte0 = (ctrlByte0 | 0x20) & ~0x04;
                else if (_attenuatorDb >= 12) ctrlByte0 &= ~0x04;
                else if (_attenuatorDb >= 6) ctrlByte0 |= 0x20;

                int targetSlot = resolveActivePreselectorSlot(ddcFreq);
                _activeSlot = targetSlot;

                if (targetSlot >= 1 && targetSlot <= 7) {
                    ctrlByte0 &= ~0x80;
                    ctrlByte1 = static_cast<uint8_t>(0x80 >> (targetSlot - 1));
                } else {
                    ctrlByte0 |= 0x80;
                    ctrlByte1 = 0x00;
                    if (!_internalFilterBypass && ddcFreq <= 54000000.0) {
                        ctrlByte1 |= 0x02;
                    }
                }

                if (_biasTeeHf && _antenna == AntennaPort::HF2) {
                    ctrlByte0 |= 0x01;
                    decimByte |= 0x20;
                }
            }

            uint8_t rfBytes[2] = {ctrlByte0, ctrlByte1};
            uint16_t vhfLnaVal = (!_dcnActive && _antenna == AntennaPort::VHF_UHF && _lnaEnabled) ? 0x0001 : 0x0000;
            uint16_t dcnPowerVal = _dcnPowered ? 0x0001 : 0x0000;

            ok &= ctrlWrite(188, 0x0010, 2, rfBytes, 2);
            ok &= ctrlWriteEmpty(234, vhfLnaVal, 1);
            ok &= ctrlWriteEmpty(234, dcnPowerVal, 2);
            ok &= ctrlWrite(188, 0x0020, 1, &decimByte, 1);
        }
        return ok;
    }

    bool Device::setFrequency(double freqHz) {
        reloadPreselectorConfigIfModified();
        double prevFreqHz = _frequencyHz;
        _frequencyHz = freqHz;

        if (_hasDownconverter && _dcnAutoSwitch) {
            const bool wantDcm = (freqHz > 108000000.0);
            if (wantDcm) {
                if (!_dcnPowered) {
                    if (!setDownconverterPower(true)) {
                        return false;
                    }
                }
                if (!_dcnActive) {
                    return setDownconverterActive(true);
                }
            } else {
                if (_dcnActive) {
                    return setDownconverterActive(false);
                }
            }
        }

        auto filterZone = [](double hz) -> int {
            if (hz <= 54000000.0) return 0;
            if (hz <= 68880000.0) return 1;
            if (hz <= 108000000.0) return 2;
            return 3;
        };

        int nextSlot = resolveActivePreselectorSlot(freqHz);
        bool stateChanged = (!_dcnActive) &&
                            ((nextSlot != _activeSlot) || (filterZone(prevFreqHz) != filterZone(freqHz)));
        return applyFrontEndState(stateChanged);
    }

    bool Device::setSampleRate(double sampleRateHz) {
        double normRate = internal::normalizeSampleRate(sampleRateHz);
        _sampleRateHz = normRate;

        if (!_handle) return true;

        std::string targetBitstream = bitstreamPathForRate(normRate);
        if (targetBitstream != _loadedBitstream) {
            bool wasStreaming = _streaming.load();
            IQCallback savedCb = _callback;
            FloatIQCallback savedFloatCb = _floatCallback;
            if (wasStreaming) {
                stopStream();
            }

            uint8_t idlePayload[2] = {0x54, 0x00};
            ctrlWrite(188, 0x0010, 2, idlePayload, 2);
            ctrlWriteEmpty(234, 0x0000, 1);

            if (!uploadFpgaBitstream(targetBitstream)) {
                return false;
            }
            _loadedBitstream = targetBitstream;

            uint8_t fpgaStatus = 0;
            ctrlRead(229, 0x0000, 0, &fpgaStatus, 1);
            uint8_t statusBuf[8] = {0};
            ctrlRead(188, 0x9000, 1, statusBuf, 4);

            applyFrontEndState(true);

            if (wasStreaming) {
                if (savedFloatCb) return startStreamFloat(savedFloatCb);
                if (savedCb) return startStream(savedCb);
            }
            return true;
        }

        return applyFrontEndState(true);
    }

    std::vector<double> Device::getSupportedSampleRates() {
        return {
            192000.0,
            384000.0,
            768000.0,
            1536000.0,
            3072000.0,
            6144000.0,
            12288000.0,
            24576000.0
        };
    }

    bool Device::setAntenna(AntennaPort port) {
        _antenna = port;
        return applyFrontEndState(true);
    }

    bool Device::setAttenuator(int attDb) {
        _attenuatorDb = attDb;
        return applyFrontEndState(true);
    }

    bool Device::setLna(bool enable) {
        _lnaEnabled = enable;
        return applyFrontEndState(true);
    }

    bool Device::setBiasTeeHf(bool enable) {
        _biasTeeHf = enable;
        return applyFrontEndState(true);
    }

    bool Device::setBiasTeeVhf(bool enable) {
        _biasTeeVhf = enable;
        return applyFrontEndState(true);
    }

    bool Device::setInternalFilterBypass(bool enable) {
        _internalFilterBypass = enable;
        return applyFrontEndState(true);
    }

    bool Device::setPreselectorSlot(int slot) {
        if (slot < 0) slot = 0;
        if (slot > 8) slot = 8;
        bool changed = (_preselectorSlot != slot);
        _preselectorSlot = slot;
        if (changed && _preselectorAutoSave) {
            savePreselectorConfig();
        }
        return applyFrontEndState(true);
    }

    bool Device::setPreselectorBypassSlot(int slot) {
        if (slot < 0) slot = 0;
        if (slot > 8) slot = 8;
        bool changed = (_preselectorBypassSlot != slot);
        _preselectorBypassSlot = slot;
        if (slot >= 1 && slot <= 8) {
            _preselectorSlots[slot - 1] = {true, 0.0, 54000000.0};
        }
        if (changed && _preselectorAutoSave) {
            savePreselectorConfig();
        }
        return applyFrontEndState(true);
    }

    bool Device::setPreselectorSlotRange(int slot, bool enabled, double minHz, double maxHz) {
        if (slot < 1 || slot > 8) return false;
        if (minHz > maxHz) std::swap(minHz, maxHz);
        const auto& prev = _preselectorSlots[slot - 1];
        bool changed = (prev.enabled != enabled ||
                        std::abs(prev.minHz - minHz) > 0.5 ||
                        std::abs(prev.maxHz - maxHz) > 0.5);
        _preselectorSlots[slot - 1] = {enabled, minHz, maxHz};
        if (changed && _preselectorAutoSave) {
            savePreselectorConfig();
        }
        return applyFrontEndState(true);
    }

    PreselectorSlotConfig Device::getPreselectorSlotRange(int slot) const {
        if (slot < 1 || slot > 8) return {};
        return _preselectorSlots[slot - 1];
    }

    bool Device::setPreselectorSlotSpec(int slot, const std::string& specMhz) {
        if (slot < 1 || slot > 8) return false;
        std::string s = internal::trimAndLower(specMhz);
        if (s.empty() || s == "0" || s == "0 0" || s == "0-0" || s == "off" || s == "none" || s == "disabled") {
            if (_preselectorBypassSlot == slot) _preselectorBypassSlot = 0;
            return setPreselectorSlotRange(slot, false, 0.0, 0.0);
        }
        if (s == "bypass" || s == "jumper" || s == "pont") {
            return setPreselectorBypassSlot(slot);
        }

        size_t sepPos = s.find_first_of(" -/:;");
        if (sepPos == std::string::npos) return false;

        size_t secondStart = s.find_first_not_of(" -/:;", sepPos);
        if (secondStart == std::string::npos) return false;

        try {
            double minMhz = std::stod(s.substr(0, sepPos));
            double maxMhz = std::stod(s.substr(secondStart));
            if (minMhz <= 0.0 && maxMhz <= 0.0) {
                if (_preselectorBypassSlot == slot) _preselectorBypassSlot = 0;
                return setPreselectorSlotRange(slot, false, 0.0, 0.0);
            }
            if (_preselectorBypassSlot == slot) _preselectorBypassSlot = 0;
            return setPreselectorSlotRange(slot, true, minMhz * 1e6, maxMhz * 1e6);
        } catch (...) {
            return false;
        }
    }

    std::string Device::getPreselectorSlotSpec(int slot) const {
        if (slot < 1 || slot > 8) return "0 0";
        if (_preselectorBypassSlot == slot) return "0 54";
        const auto& cfg = _preselectorSlots[slot - 1];
        if (!cfg.enabled || (cfg.minHz <= 0.0 && cfg.maxHz <= 0.0)) return "0 0";
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3) << (cfg.minHz / 1e6) << " " << (cfg.maxHz / 1e6);
        return oss.str();
    }

} // namespace elads3
