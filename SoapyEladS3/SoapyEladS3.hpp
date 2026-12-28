#pragma once

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Logger.hpp>
#include <elads3.hpp>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <string>

class SoapyEladS3 : public SoapySDR::Device {
public:
    explicit SoapyEladS3(const SoapySDR::Kwargs& args);
    ~SoapyEladS3() override;

    std::string getDriverKey() const override { return "elads3"; }
    std::string getHardwareKey() const override { return "ELAD FDM-S3"; }
    SoapySDR::Kwargs getHardwareInfo() const override;

    size_t getNumChannels(const int direction) const override;
    bool getFullDuplex(const int direction, const size_t channel) const override;

    std::vector<std::string> getStreamFormats(const int direction, const size_t channel) const override;
    std::string getNativeStreamFormat(const int direction, const size_t channel, double& fullScale) const override;

    SoapySDR::Stream* setupStream(const int direction, const std::string& format,
                                  const std::vector<size_t>& channels = std::vector<size_t>(),
                                  const SoapySDR::Kwargs& args = SoapySDR::Kwargs()) override;
    void closeStream(SoapySDR::Stream* stream) override;
    int activateStream(SoapySDR::Stream* stream, const int flags = 0,
                       const long long timeNs = 0, const size_t numElems = 0) override;
    int deactivateStream(SoapySDR::Stream* stream, const int flags = 0,
                         const long long timeNs = 0) override;
    int readStream(SoapySDR::Stream* stream, void* const* buffs, const size_t numElems,
                   int& flags, long long& timeNs, const long timeoutUs = 100000) override;

    std::vector<std::string> listAntennas(const int direction, const size_t channel) const override;
    void setAntenna(const int direction, const size_t channel, const std::string& name) override;
    std::string getAntenna(const int direction, const size_t channel) const override;

    std::vector<std::string> listGains(const int direction, const size_t channel) const override;
    bool hasGainMode(const int direction, const size_t channel) const override;
    void setGain(const int direction, const size_t channel, const double value) override;
    void setGain(const int direction, const size_t channel, const std::string& name, const double value) override;
    double getGain(const int direction, const size_t channel) const override;
    double getGain(const int direction, const size_t channel, const std::string& name) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel, const std::string& name) const override;

    void setFrequency(const int direction, const size_t channel, const std::string& name,
                      const double frequency, const SoapySDR::Kwargs& args = SoapySDR::Kwargs()) override;
    double getFrequency(const int direction, const size_t channel, const std::string& name) const override;
    std::vector<std::string> listFrequencies(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel,
                                          const std::string& name) const override;

    void setSampleRate(const int direction, const size_t channel, const double rate) override;
    double getSampleRate(const int direction, const size_t channel) const override;
    std::vector<double> listSampleRates(const int direction, const size_t channel) const override;

    void setBandwidth(const int direction, const size_t channel, const double bw) override;
    double getBandwidth(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getBandwidthRange(const int direction, const size_t channel) const override;

    SoapySDR::ArgInfoList getSettingInfo() const override;
    void writeSetting(const std::string& key, const std::string& value) override;
    std::string readSetting(const std::string& key) const override;

private:
    elads3::Device _dev;
    bool _isFloatFormat = true;
    int _attenuatorDb = 0;
    bool _lnaEnabled = true;

    std::mutex _bufMutex;
    std::condition_variable _bufCv;
    std::vector<int32_t> _ringBuffer;
    size_t _readPos = 0;
    size_t _writePos = 0;
    size_t _count = 0;
};
