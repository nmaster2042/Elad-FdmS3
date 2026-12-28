#include "elads3_internal.hpp"
#include <iostream>
#include <iomanip>
#include <cstring>
#include <cmath>
#include <chrono>
#include <thread>
#include <algorithm>

namespace elads3 {

    bool Device::openDcnHid() {
        if (_dcnHandle) return true;
        if (!_ctx) return false;

        for (int attempt = 0; attempt < 25; ++attempt) {
            _dcnHandle = libusb_open_device_with_vid_pid(_ctx, internal::VID_ELAD, internal::PID_DCM_HID);
            if (_dcnHandle) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        if (!_dcnHandle) {
            std::cerr << "[elads3] DCM HID device (1721:0630) not found on internal hub." << std::endl;
            return false;
        }

        if (libusb_kernel_driver_active(_dcnHandle, 0) == 1) {
            libusb_detach_kernel_driver(_dcnHandle, 0);
        }

        int rc = libusb_claim_interface(_dcnHandle, 0);
        if (rc != 0) {
            std::cerr << "[elads3] Failed to claim DCM HID interface: " << libusb_error_name(rc) << std::endl;
            libusb_close(_dcnHandle);
            _dcnHandle = nullptr;
            return false;
        }

        _dcnEpOut = 0x01;
        _dcnEpIn = 0x81;
        libusb_device* dev = libusb_get_device(_dcnHandle);
        libusb_config_descriptor* cfg = nullptr;
        if (libusb_get_active_config_descriptor(dev, &cfg) == 0 && cfg) {
            if (cfg->bNumInterfaces > 0 && cfg->interface[0].num_altsetting > 0) {
                const auto& alt = cfg->interface[0].altsetting[0];
                for (uint8_t i = 0; i < alt.bNumEndpoints; ++i) {
                    uint8_t ep = alt.endpoint[i].bEndpointAddress;
                    if ((alt.endpoint[i].bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) == LIBUSB_TRANSFER_TYPE_INTERRUPT) {
                        if (ep & LIBUSB_ENDPOINT_IN) _dcnEpIn = ep;
                        else _dcnEpOut = ep;
                    }
                }
            }
            libusb_free_config_descriptor(cfg);
        }

        return true;
    }

    void Device::closeDcnHid() {
        if (_dcnHandle) {
            libusb_release_interface(_dcnHandle, 0);
            libusb_close(_dcnHandle);
            _dcnHandle = nullptr;
        }
    }

    bool Device::dcnHidWrite(uint8_t cmd, const uint8_t* payload, size_t payloadLen) {
        if (!_dcnHandle) return false;

        uint8_t pkt[64] = {0};
        pkt[0] = 0x56;
        pkt[1] = 0xA9;
        pkt[2] = cmd;
        if (payload && payloadLen > 0) {
            size_t copyLen = std::min(payloadLen, size_t(60));
            std::memcpy(&pkt[3], payload, copyLen);
        }
        pkt[63] = internal::computeDcnChecksum(pkt);

        int transferred = 0;
        int rc = libusb_interrupt_transfer(_dcnHandle, _dcnEpOut, pkt, 64, &transferred, 1000);
        return (rc == 0 && transferred == 64);
    }

    bool Device::dcnHidTransact(uint8_t cmd, uint8_t subIdx, uint8_t outPacket[64]) {
        if (!_dcnHandle) return false;

        uint8_t tx[64] = {0};
        tx[0] = 0x56;
        tx[1] = 0xA9;
        tx[2] = cmd;
        tx[3] = subIdx;
        tx[63] = internal::computeDcnChecksum(tx);

        int transferred = 0;
        if (libusb_interrupt_transfer(_dcnHandle, _dcnEpOut, tx, 64, &transferred, 1000) != 0 || transferred != 64) {
            return false;
        }

        for (int retry = 0; retry < 10; ++retry) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            std::memset(outPacket, 0, 64);
            int recvd = 0;
            int rc = libusb_interrupt_transfer(_dcnHandle, _dcnEpIn, outPacket, 64, &recvd, 500);
            if (rc == 0 && recvd == 64) {
                if (outPacket[0] == 0x56 && outPacket[1] == 0xA9 &&
                    outPacket[2] == cmd && outPacket[3] == subIdx &&
                    internal::computeDcnChecksum(outPacket) == outPacket[63]) {
                    return true;
                    }
            }
        }
        return false;
    }

    bool Device::loadDcnCalibrationTables() {
        for (auto& b : _dcnBands) b.freqMin = 0xFFFFFFFF;
        for (auto& f : _dcnFilters) f.freq = 0xFFFFFFFF;

        uint8_t rx[64] = {0};
        size_t validBands = 0;

        // 1. Read 48 sub-band records ('M' = 0x4D)
        for (uint8_t idx = 0; idx < 48; ++idx) {
            if (!dcnHidTransact(0x4D, idx, rx)) {
                std::cerr << "[elads3] Failed reading DCM band table entry " << static_cast<int>(idx) << std::endl;
                return false;
            }
            DcnBandEntry& entry = _dcnBands[idx];
            entry.freqMin     = internal::readLe32(&rx[4]);
            entry.lo1Freq     = internal::readLe32(&rx[8]);
            entry.lo2Freq     = internal::readLe32(&rx[12]);
            entry.ddcBaseFreq = internal::readLe32(&rx[16]);
            entry.flags1      = rx[20];
            entry.flags2      = rx[21];
            entry.gainCal[0]  = static_cast<int16_t>(internal::readLe16(&rx[22]));
            entry.gainCal[1]  = static_cast<int16_t>(internal::readLe16(&rx[24]));
            entry.gainCal[2]  = static_cast<int16_t>(internal::readLe16(&rx[26]));
            entry.gainCal[3]  = static_cast<int16_t>(internal::readLe16(&rx[28]));
            entry.freqMax     = internal::readLe32(&rx[30]);
            entry.reserved    = internal::readLe16(&rx[34]);

            if (entry.freqMin != 0xFFFFFFFF) {
                ++validBands;
            }
        }

        // 2. Read 6 blocks of 6 filter interpolation points ('F' = 0x46, idx = 0, 6, 12, 18, 24, 30)
        for (uint8_t blk = 0; blk < 6; ++blk) {
            uint8_t subIdx = static_cast<uint8_t>(blk * 6);
            if (!dcnHidTransact(0x46, subIdx, rx)) {
                std::cerr << "[elads3] Failed reading DCM filter table block " << static_cast<int>(blk) << std::endl;
                return false;
            }
            for (uint8_t j = 0; j < 6; ++j) {
                uint8_t ptIdx = static_cast<uint8_t>(subIdx + j);
                if (ptIdx >= 36) break;
                const uint8_t* p = &rx[4 + j * 9];
                _dcnFilters[ptIdx].freq    = internal::readLe32(p);
                _dcnFilters[ptIdx].swFlags = p[4];
                _dcnFilters[ptIdx].dac1    = internal::readLe16(&p[5]);
                _dcnFilters[ptIdx].dac2    = internal::readLe16(&p[7]);
            }
        }

        std::cout << "[elads3] DCM calibration tables loaded successfully (" << validBands << " active sub-bands)." << std::endl;
        return true;
    }

    void Device::refreshDcnGainScale() {
        if (_dcnGainCalEnabled && _dcnPowered && _dcnActive) {
            float linearScale = static_cast<float>(std::pow(10.0, -_dcnCalibratedGainDb / 20.0));
            _dcnGainScale.store(linearScale, std::memory_order_relaxed);
        } else {
            _dcnGainScale.store(1.0f, std::memory_order_relaxed);
        }
    }

    void Device::setDcmGainCalibration(bool enable) {
        _dcnGainCalEnabled = enable;
        refreshDcnGainScale();
    }

    void Device::updateDcnCalibratedGain(size_t bandIdx, const DcnBandEntry& band) {
        int calIdx = 1; // Default Preamp 1
        switch (_dcmGainMode) {
            case DcmGainMode::Preamp2: calIdx = 0; break;
            case DcmGainMode::Preamp1: calIdx = 1; break;
            case DcmGainMode::Bypass:  calIdx = 2; break;
            case DcmGainMode::Att5dB:  calIdx = 3; break;
            case DcmGainMode::Att10dB: calIdx = 2; break; // DCM Bypass + S3 IF -6 dB
            case DcmGainMode::Att15dB: calIdx = 3; break; // DCM Att (-5 dB) + S3 IF -6 dB
        }

        // EEPROM stores S-meter correction in 0.1 dB (negative = positive RF gain)
        double rfGainDb = -static_cast<double>(band.gainCal[calIdx]) / 10.0;

        bool sw2IfAtt = (_dcmGainMode == DcmGainMode::Att10dB ||
        _dcmGainMode == DcmGainMode::Att15dB ||
        _attenuatorDb >= 6);
        double ifAttDb = sw2IfAtt ? -6.0 : 0.0;
        double totalGainDb = rfGainDb + ifAttDb;

        if (bandIdx != _dcnActiveBandIdx || std::abs(totalGainDb - _dcnCalibratedGainDb) > 0.01) {
            _dcnActiveBandIdx = bandIdx;
            _dcnCalibratedGainDb = totalGainDb;

            std::cout << std::fixed << std::setprecision(1)
            << "[elads3] DCM Band #" << bandIdx
            << " (" << (band.freqMin / 1e6) << "-" << (band.freqMax / 1e6) << " MHz)"
            << " | gainCal[" << calIdx << "]=" << band.gainCal[calIdx]
            << " -> RF gain = " << std::showpos << totalGainDb << std::noshowpos << " dB"
            << std::endl;
        }
        refreshDcnGainScale();
    }

    void Device::interpolateDcnFilter(uint32_t freqHz, uint8_t& outSwFlags, uint16_t& outDac1, uint16_t& outDac2) const {
        outSwFlags = _dcnFilters[0].swFlags;
        outDac1    = _dcnFilters[0].dac1;
        outDac2    = _dcnFilters[0].dac2;

        if (_dcnFilters[0].freq == 0xFFFFFFFF || freqHz < _dcnFilters[0].freq) {
            return;
        }

        for (size_t i = 1; i < _dcnFilters.size(); ++i) {
            const auto& prev = _dcnFilters[i - 1];
            const auto& curr = _dcnFilters[i];

            if (curr.freq == 0xFFFFFFFF) {
                outSwFlags = prev.swFlags;
                outDac1    = prev.dac1;
                outDac2    = prev.dac2;
                return;
            }

            if (freqHz <= curr.freq) {
                double span = static_cast<double>(curr.freq - prev.freq);
                double ratio = (span > 0.0) ? (static_cast<double>(freqHz - prev.freq) / span) : 0.0;
                outDac1 = static_cast<uint16_t>(prev.dac1 + ratio * (static_cast<double>(curr.dac1) - prev.dac1));
                outDac2 = static_cast<uint16_t>(prev.dac2 + ratio * (static_cast<double>(curr.dac2) - prev.dac2));
                outSwFlags = curr.swFlags;
                return;
            }
        }
    }

    bool Device::tuneDcnHardware(double freqHz, bool forceUpdate) {
        if (!_dcnHandle) return false;

        double clamped = std::max(108000000.0, std::min(4250000000.0, freqHz));
        uint32_t fHz = static_cast<uint32_t>(std::llround(clamped));

        const DcnBandEntry* band = nullptr;
        size_t bandIdx = 0;
        for (size_t i = 0; i < _dcnBands.size(); ++i) {
            if (_dcnBands[i].freqMin == 0xFFFFFFFF) break;
            if (i < 47) {
                if (fHz >= _dcnBands[i].freqMin && fHz < _dcnBands[i].freqMax) {
                    band = &_dcnBands[i];
                    bandIdx = i;
                    break;
                }
            } else if (fHz >= _dcnBands[i].freqMin) {
                band = &_dcnBands[i];
                bandIdx = i;
                break;
            }
        }

        if (!band) {
            std::cerr << "[elads3] Frequency " << fHz << " Hz outside DCM band table." << std::endl;
            return false;
        }

        updateDcnCalibratedGain(bandIdx, *band);

        uint8_t swFlags = 0;
        uint16_t dac1 = 0;
        uint16_t dac2 = 0;
        interpolateDcnFilter(fHz, swFlags, dac1, dac2);

        bool inv1 = (band->flags1 & 0xC0) != 0;
        bool inv2 = (band->flags1 & 0x30) != 0;
        bool inv3 = (band->flags1 & 0x0C) != 0;
        uint8_t mode = band->flags1 & 0x03;

        uint32_t rem = fHz % internal::DCN_STEP_HZ;
        uint32_t synth1 = 0;
        if (inv1) {
            if (band->lo1Freq >= fHz) {
                synth1 = (band->lo1Freq - fHz) + rem;
            } else {
                synth1 = (fHz - band->lo1Freq) - rem;
            }
        } else {
            synth1 = (band->lo1Freq - rem) + fHz;
        }

        uint32_t synth2 = inv2 ? (band->lo1Freq - band->lo2Freq) : (band->lo1Freq + band->lo2Freq);

        bool invert = false;
        if (mode > 1) {
            int sumInv = (inv1 ? 1 : 0) + (inv2 ? 1 : 0) + (inv3 ? 1 : 0);
            invert = ((sumInv & 1) == 0);
        } else {
            invert = (mode != 0);
        }

        uint32_t s3DdcFreq = invert ? (band->ddcBaseFreq - rem) : (band->ddcBaseFreq + rem);
        _dcnIfFreqHz = static_cast<double>(s3DdcFreq);
        _dcnInvertSpectrum.store(invert);

        uint8_t route0 = (band->flags2 >> 4) & 0x03;
        uint8_t route1 = (band->flags2 >> 6) & 0x01;
        uint8_t route2 = band->flags2 & 0x03;
        uint8_t route3 = (band->flags2 >> 2) & 0x01;

        uint16_t dirtyMask = 0;
        if (forceUpdate) {
            dirtyMask = 0xFFFF;
        } else {
            if (synth1 != _dcnPrevSynth1)   dirtyMask |= 0x0020;
            if (synth2 != _dcnPrevSynth2)   dirtyMask |= 0x0010;
            if (route0 != _dcnPrevRoute0)   dirtyMask |= 0x0008;
            if (route1 != _dcnPrevRoute1)   dirtyMask |= 0x0004;
            if (route2 != _dcnPrevRoute2)   dirtyMask |= 0x0002;
            if (route3 != _dcnPrevRoute3)   dirtyMask |= 0x0001;
            if (swFlags != _dcnPrevSwFlags) dirtyMask |= 0x0400;
            if (dac1 != _dcnPrevDac1)       dirtyMask |= 0x0200;
            if (dac2 != _dcnPrevDac2)       dirtyMask |= 0x0100;
            if (dirtyMask != 0) dirtyMask |= 0xE000;
        }

        _dcnPrevSynth1  = synth1;
        _dcnPrevSynth2  = synth2;
        _dcnPrevRoute0  = route0;
        _dcnPrevRoute1  = route1;
        _dcnPrevRoute2  = route2;
        _dcnPrevRoute3  = route3;
        _dcnPrevSwFlags = swFlags;
        _dcnPrevDac1    = dac1;
        _dcnPrevDac2    = dac2;

        if (dirtyMask == 0) return true;

        uint8_t payload[60] = {0};
        payload[0] = static_cast<uint8_t>((dirtyMask >> 8) & 0xFF);
        payload[1] = static_cast<uint8_t>(dirtyMask & 0xFF);
        payload[2] = swFlags;
        internal::writeLe16(&payload[3], dac1);
        internal::writeLe16(&payload[5], dac2);
        internal::writeLe32(&payload[7], synth1);
        internal::writeLe32(&payload[11], synth2);
        payload[15] = route0;
        payload[16] = route1;
        payload[17] = route2;
        payload[18] = route3;
        internal::writeLe32(&payload[19], fHz);
        internal::writeLe32(&payload[23], band->lo1Freq);
        internal::writeLe32(&payload[27], band->lo2Freq);

        return dcnHidWrite(0x37, payload, sizeof(payload));
    }

    bool Device::applyDcnFrontEndControls() {
        if (!_dcnHandle) return false;
        bool ok = true;

        uint8_t biasVal = _biasTeeVhf ? 0x01 : 0x00;
        ok &= dcnHidWrite(0x39, &biasVal, 1);

        uint8_t gainCmd = 0x01;
        switch (_dcmGainMode) {
            case DcmGainMode::Preamp2: gainCmd = 0x00; break; // +max gain (Preamp 2)
            case DcmGainMode::Preamp1: gainCmd = 0x01; break; // +medium gain (Preamp 1)
            case DcmGainMode::Bypass:  gainCmd = 0x02; break; // Bypass (0 dB)
            case DcmGainMode::Att5dB:  gainCmd = 0x03; break; // DCM Att (-5 dB) + S3 IF 0 dB
            case DcmGainMode::Att10dB: gainCmd = 0x02; break; // DCM Bypass + S3 IF -6 dB
            case DcmGainMode::Att15dB: gainCmd = 0x03; break; // DCM Att + S3 IF -6 dB
        }
        ok &= dcnHidWrite(0x38, &gainCmd, 1);

        uint8_t fltByp = _internalFilterBypass ? 0x01 : 0x00;
        ok &= dcnHidWrite(0x36, &fltByp, 1);

        return ok;
    }

    bool Device::setDcmGainMode(DcmGainMode mode) {
        _dcmGainMode = mode;
        if (_dcnPowered && _dcnActiveBandIdx < _dcnBands.size()) {
            updateDcnCalibratedGain(_dcnActiveBandIdx, _dcnBands[_dcnActiveBandIdx]);
        }
        return applyFrontEndState(true);
    }

    bool Device::setDownconverterAutoSwitch(bool enable) {
        _dcnAutoSwitch = enable;
        if (_dcnAutoSwitch && _hasDownconverter && _handle) {
            return setFrequency(_frequencyHz);
        }
        return true;
    }

    bool Device::setDownconverterPower(bool enable) {
        if (enable == _dcnPowered) return true;

        if (enable) {
            if (!enableDcnClockRef()) return false;
            if (!ctrlWriteEmpty(234, 0x0001, 2)) return false;

            if (!openDcnHid()) {
                ctrlWriteEmpty(234, 0x0000, 2);
                return false;
            }

            if (!loadDcnCalibrationTables()) {
                closeDcnHid();
                ctrlWriteEmpty(234, 0x0000, 2);
                return false;
            }

            if (!dcnHidWrite(0x31, nullptr, 0)) {
                closeDcnHid();
                ctrlWriteEmpty(234, 0x0000, 2);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(900));

            _dcnPowered = true;
            _dcnPrevSynth1 = 0xFFFFFFFF;
            _dcnActiveBandIdx = 999;
            applyDcnFrontEndControls();
            refreshDcnGainScale();

            if (_dcnActive) {
                return applyFrontEndState(true);
            }
            return true;
        } else {
            if (_dcnActive) {
                setDownconverterActive(false);
            }
            if (_dcnHandle) {
                dcnHidWrite(0x30, nullptr, 0);
                closeDcnHid();
            }
            ctrlWriteEmpty(234, 0x0000, 2);
            _dcnPowered = false;
            _dcnActiveBandIdx = 999;
            _dcnCalibratedGainDb = 0.0;
            _dcnInvertSpectrum.store(false);
            refreshDcnGainScale();
            return true;
        }
    }

    bool Device::setDownconverterActive(bool enable) {
        _dcnActive = enable;
        if (!enable) {
            _dcnInvertSpectrum.store(false);
            _dcnActiveBandIdx = 999;
        }
        refreshDcnGainScale();
        if (!_dcnPowered) {
            return true;
        }
        return applyFrontEndState(true);
    }

} // namespace elads3
