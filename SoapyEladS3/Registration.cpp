#include "SoapyEladS3.hpp"
#include <SoapySDR/Registry.hpp>

static SoapySDR::KwargsList findEladS3(const SoapySDR::Kwargs& args) {
    SoapySDR::KwargsList results;
    auto devices = elads3::Device::enumerate();

    auto itSerial = args.find("serial");
    for (const auto& dev : devices) {
        if (itSerial != args.end() && !itSerial->second.empty() && itSerial->second != dev.serial) {
            continue;
        }
        SoapySDR::Kwargs kw;
        kw["driver"] = "elads3";
        kw["hardware"] = "ELAD FDM-S3";
        kw["serial"] = dev.serial;
        kw["label"] = "ELAD FDM-S3 (" + dev.serial + ")";
        results.push_back(kw);
    }
    return results;
}

static SoapySDR::Device* makeEladS3(const SoapySDR::Kwargs& args) {
    return new SoapyEladS3(args);
}

static SoapySDR::Registry registerEladS3("elads3", &findEladS3, &makeEladS3, SOAPY_SDR_ABI_VERSION);
