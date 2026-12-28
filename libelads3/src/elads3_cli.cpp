#include "elads3.hpp"
#include <iostream>
#include <atomic>
#include <chrono>
#include <thread>
#include <csignal>
#include <string>

namespace {
    std::atomic<bool> gRunning{true};

    void handleSignal(int) {
        gRunning.store(false);
    }
} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::string fwDir = "/usr/local/share/elads3";
    double freqHz = 96400000.0;
    double sampleRateHz = 192000.0;
    if (argc > 1) fwDir = argv[1];
    if (argc > 2) freqHz = std::stod(argv[2]);

    auto devices = elads3::Device::enumerate();
    if (devices.empty()) {
        std::cerr << "No ELAD FDM-S3 found on USB." << std::endl;
        return 1;
    }

    elads3::Device dev;
    std::cout << "Opening ELAD FDM-S3 using firmware base directory: " << fwDir << std::endl;
    if (!dev.open(fwDir, sampleRateHz)) {
        std::cerr << "Failed to initialize ELAD FDM-S3." << std::endl;
        return 1;
    }

    dev.setAntenna(elads3::AntennaPort::HF1);
    dev.setAttenuator(0);
    dev.setFrequency(freqHz);

    std::atomic<uint64_t> totalSamples{0};
    std::cout << "Streaming live I/Q at " << (freqHz / 1e6) << " MHz (" << (sampleRateHz / 1e3) << " kSPS) for 2 seconds..." << std::endl;

    dev.startStream([&](const int32_t* /*iq*/, size_t numComplex) {
        totalSamples.fetch_add(numComplex);
    });

    for (int i = 0; i < 20 && gRunning.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    dev.stopStream();
    dev.close();

    std::cout << "Done! Captured " << totalSamples.load() << " complex I/Q samples." << std::endl;
    return 0;
}
