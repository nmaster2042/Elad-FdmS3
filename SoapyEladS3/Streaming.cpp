#include "SoapyEladS3.hpp"
#include <SoapySDR/Formats.hpp>
#include <algorithm>
#include <chrono>
#include <stdexcept>

std::vector<std::string> SoapyEladS3::getStreamFormats(const int direction, const size_t /*channel*/) const {
    if (direction != SOAPY_SDR_RX) return {};
    return {SOAPY_SDR_CF32, SOAPY_SDR_CS32};
}

std::string SoapyEladS3::getNativeStreamFormat(const int /*direction*/, const size_t /*channel*/, double& fullScale) const {
    fullScale = elads3::FULL_SCALE_DDC;
    return SOAPY_SDR_CS32;
}

SoapySDR::Stream* SoapyEladS3::setupStream(
    const int direction,
    const std::string& format,
    const std::vector<size_t>& /*channels*/,
    const SoapySDR::Kwargs& /*args*/) {
    if (direction != SOAPY_SDR_RX) {
        throw std::runtime_error("ELAD FDM-S3 only supports RX");
    }
    if (format == SOAPY_SDR_CF32) {
        _isFloatFormat = true;
    } else if (format == SOAPY_SDR_CS32) {
        _isFloatFormat = false;
    } else {
        throw std::runtime_error("Unsupported stream format: " + format);
    }
    return reinterpret_cast<SoapySDR::Stream*>(1);
}

void SoapyEladS3::closeStream(SoapySDR::Stream* /*stream*/) {
    deactivateStream(nullptr, 0, 0);
}

int SoapyEladS3::activateStream(
    SoapySDR::Stream* /*stream*/,
    const int /*flags*/,
    const long long /*timeNs*/,
    const size_t /*numElems*/) {
    {
        std::lock_guard<std::mutex> lock(_bufMutex);
        if (_ringBuffer.empty()) {
            _ringBuffer.resize(1048576 * 2, 0);
        }
        _readPos = 0;
        _writePos = 0;
        _count = 0;
    }

    bool ok = _dev.startStream([this](const int32_t* iqInterleaved, size_t numComplex) {
        std::lock_guard<std::mutex> lock(_bufMutex);
        const size_t totalInts = numComplex * 2;
        const size_t cap = _ringBuffer.size();
        for (size_t i = 0; i < totalInts; ++i) {
            if (_count < cap) {
                _ringBuffer[_writePos] = iqInterleaved[i];
                _writePos = (_writePos + 1) % cap;
                ++_count;
            }
        }
        _bufCv.notify_one();
    });

    return ok ? 0 : SOAPY_SDR_STREAM_ERROR;
}

int SoapyEladS3::deactivateStream(
    SoapySDR::Stream* /*stream*/,
    const int /*flags*/,
    const long long /*timeNs*/) {
    _dev.stopStream();
    _bufCv.notify_all();
    return 0;
}

int SoapyEladS3::readStream(
    SoapySDR::Stream* /*stream*/,
    void* const* buffs,
    const size_t numElems,
    int& flags,
    long long& /*timeNs*/,
    const long timeoutUs) {
    flags = 0;
    const size_t neededInts = numElems * 2;

    std::unique_lock<std::mutex> lock(_bufMutex);
    if (_count < neededInts && _dev.isStreaming()) {
        _bufCv.wait_for(lock, std::chrono::microseconds(timeoutUs), [&]() {
            return _count >= neededInts || !_dev.isStreaming();
        });
    }

    const size_t availComplex = _count / 2;
    if (availComplex == 0) {
        return _dev.isStreaming() ? SOAPY_SDR_TIMEOUT : SOAPY_SDR_STREAM_ERROR;
    }

    const size_t toReadComplex = std::min(numElems, availComplex);
    const size_t cap = _ringBuffer.size();

    if (_isFloatFormat) {
        auto* out = static_cast<float*>(buffs[0]);
        for (size_t i = 0; i < toReadComplex * 2; ++i) {
            out[i] = static_cast<float>(_ringBuffer[_readPos]) / elads3::FULL_SCALE_DDC;
            _readPos = (_readPos + 1) % cap;
            --_count;
        }
    } else {
        auto* out = static_cast<int32_t*>(buffs[0]);
        for (size_t i = 0; i < toReadComplex * 2; ++i) {
            out[i] = _ringBuffer[_readPos];
            _readPos = (_readPos + 1) % cap;
            --_count;
        }
    }

    return static_cast<int>(toReadComplex);
}
