#include "elads3.hpp"
#include <iostream>
#include <iomanip>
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

    void printUsage(const char* prog) {
        std::cout << "Usage:\n"
                  << "  " << prog << " [firmware_dir] [freq_hz]        Run 2-second I/Q capture test\n"
                  << "  " << prog << " --show-preselectors            Display active HF preselector table\n"
                  << "  " << prog << " --set-slot <1..8> <min_MHz> <max_MHz>  Configure & save HF preselector slot\n"
                  << "  " << prog << " --disable-slot <1..8>          Disable a preselector slot\n"
                  << "  " << prog << " --set-bypass <0..8>            Set bypass jumper slot (0 = none)\n"
                  << "  " << prog << " --save-system-preselectors     Promote current config to /etc/elads3/preselectors.conf\n";
    }

    void printPreselectorTable(const elads3::Device& dev) {
        int bypass = dev.getPreselectorBypassSlot();
        std::cout << "\nHF Preselector Configuration:\n"
                  << "  User config file   : " << elads3::Device::getUserPreselectorConfigPath() << "\n"
                  << "  System config file : " << elads3::Device::getSystemPreselectorConfigPath() << "\n"
                  << "  Bypass jumper slot : " << (bypass == 0 ? "None (8 filters)" : ("Slot " + std::to_string(bypass))) << "\n\n"
                  << "  Slot | Status   | Start (MHz) | Stop (MHz)\n"
                  << "  -----+----------+-------------+-----------\n";
        for (int s = 1; s <= 8; ++s) {
            auto cfg = dev.getPreselectorSlotRange(s);
            std::cout << "    " << s << "  | "
                      << (cfg.enabled ? "ENABLED " : "disabled") << " | "
                      << std::setw(11) << std::fixed << std::setprecision(4) << (cfg.minHz / 1e6) << " | "
                      << std::setw(10) << std::fixed << std::setprecision(4) << (cfg.maxHz / 1e6)
                      << (s == bypass ? "  [BYPASS]" : "")
                      << "\n";
        }
        std::cout << std::endl;
    }
} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    if (argc > 1) {
        std::string cmd = argv[1];
        if (cmd == "-h" || cmd == "--help") {
            printUsage(argv[0]);
            return 0;
        }
        if (cmd == "--show-preselectors") {
            elads3::Device dev;
            printPreselectorTable(dev);
            return 0;
        }
        if (cmd == "--set-slot") {
            if (argc < 5) {
                std::cerr << "Error: --set-slot requires <1..8> <min_MHz> <max_MHz>\n";
                return 1;
            }
            int slot = std::stoi(argv[2]);
            double minMhz = std::stod(argv[3]);
            double maxMhz = std::stod(argv[4]);
            if (slot < 1 || slot > 8 || minMhz < 0.0 || maxMhz <= minMhz) {
                std::cerr << "Error: invalid slot or frequency range.\n";
                return 1;
            }
            elads3::Device dev;
            dev.setPreselectorSlotRange(slot, true, minMhz * 1e6, maxMhz * 1e6);
            std::cout << "Updated Slot " << slot << " -> " << minMhz << " - " << maxMhz << " MHz\n";
            printPreselectorTable(dev);
            return 0;
        }
        if (cmd == "--disable-slot") {
            if (argc < 3) {
                std::cerr << "Error: --disable-slot requires <1..8>\n";
                return 1;
            }
            int slot = std::stoi(argv[2]);
            if (slot < 1 || slot > 8) {
                std::cerr << "Error: slot must be between 1 and 8.\n";
                return 1;
            }
            elads3::Device dev;
            dev.setPreselectorSlotRange(slot, false, 0.0, 0.0);
            std::cout << "Disabled Slot " << slot << "\n";
            printPreselectorTable(dev);
            return 0;
        }
        if (cmd == "--set-bypass") {
            if (argc < 3) {
                std::cerr << "Error: --set-bypass requires <0..8>\n";
                return 1;
            }
            int slot = std::stoi(argv[2]);
            if (slot < 0 || slot > 8) {
                std::cerr << "Error: bypass slot must be between 0 and 8.\n";
                return 1;
            }
            elads3::Device dev;
            dev.setPreselectorBypassSlot(slot);
            std::cout << "Updated bypass slot -> " << slot << "\n";
            printPreselectorTable(dev);
            return 0;
        }
        if (cmd == "--save-system-preselectors") {
            elads3::Device dev;
            const std::string sysPath = elads3::Device::getSystemPreselectorConfigPath();
            if (dev.savePreselectorConfig(sysPath)) {
                std::cout << "Saved preselector configuration to " << sysPath << std::endl;
                return 0;
            }
            std::cerr << "Failed to write " << sysPath << " (try running with sudo)." << std::endl;
            return 1;
        }
    }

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
