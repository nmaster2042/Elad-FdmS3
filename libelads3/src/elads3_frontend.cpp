#include "elads3_internal.hpp"
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace elads3 {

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
                    // Preserve DCM IF routing bit (0x04) and apply -6 dB IF pad (0x20) when requested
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
        ((nextSlot != _activeSlot) || (filterZone(_frequencyHz) != filterZone(freqHz)));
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
        _preselectorSlot = slot;
        return applyFrontEndState(true);
    }

    bool Device::setPreselectorBypassSlot(int slot) {
        if (slot < 0) slot = 0;
        if (slot > 8) slot = 8;
        _preselectorBypassSlot = slot;
        if (slot >= 1 && slot <= 8) {
            _preselectorSlots[slot - 1] = {true, 0.0, 54000000.0};
        }
        return applyFrontEndState(true);
    }

    bool Device::setPreselectorSlotRange(int slot, bool enabled, double minHz, double maxHz) {
        if (slot < 1 || slot > 8) return false;
        if (minHz > maxHz) std::swap(minHz, maxHz);
        _preselectorSlots[slot - 1] = {enabled, minHz, maxHz};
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
