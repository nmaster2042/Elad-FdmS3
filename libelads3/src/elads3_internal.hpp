#pragma once

#include "elads3.hpp"
#include <libusb-1.0/libusb.h>
#include <array>
#include <cstdint>
#include <cmath>
#include <cctype>
#include <string>

namespace elads3::internal {

    constexpr uint16_t VID_ELAD     = 0x1721;
    constexpr uint16_t PID_FX3_BOOT = 0x0629;
    constexpr uint16_t PID_FDMS3    = 0x0628;
    constexpr uint16_t PID_DCM_HID  = 0x0630;

    constexpr uint8_t EP_FPGA_OUT = 0x01;
    constexpr uint8_t EP_IQ_IN    = 0x81;

    constexpr double   ADC_CLOCK_HZ  = 122880000.0; // 122.88 MHz
    constexpr uint32_t DCN_STEP_HZ   = 1000000;     // 1 MHz synthesizer step
    constexpr size_t   USB_XFER_SIZE = 65536;
    constexpr size_t   NUM_USB_XFERS = 16;

    struct Si5338Entry {
        uint16_t reg;
        uint8_t val;
    };

    // 15-tap symmetric half-band FIR filter (>75 dB stopband attenuation, unity DC gain)
    struct HalfBandDecimator2 {
        static constexpr int TAPS = 15;
        static constexpr float C0 = -0.0049133f;
        static constexpr float C2 =  0.0243835f;
        static constexpr float C4 = -0.0750732f;
        static constexpr float C6 =  0.3056030f;
        static constexpr float C7 =  0.5000000f;

        std::array<float, TAPS> histI{};
        std::array<float, TAPS> histQ{};
        bool oddPhase = false;

        void reset() {
            histI.fill(0.0f);
            histQ.fill(0.0f);
            oddPhase = false;
        }

        size_t process(const int32_t* inIQ, size_t numComplexIn, int32_t* outIQ) {
            size_t outCount = 0;
            for (size_t n = 0; n < numComplexIn; ++n) {
                for (int k = TAPS - 1; k > 0; --k) {
                    histI[k] = histI[k - 1];
                    histQ[k] = histQ[k - 1];
                }
                histI[0] = static_cast<float>(inIQ[2 * n]);
                histQ[0] = static_cast<float>(inIQ[2 * n + 1]);

                if (oddPhase) {
                    float accI = C0 * (histI[0] + histI[14])
                               + C2 * (histI[2] + histI[12])
                               + C4 * (histI[4] + histI[10])
                               + C6 * (histI[6] + histI[8])
                               + C7 * histI[7];

                    float accQ = C0 * (histQ[0] + histQ[14])
                               + C2 * (histQ[2] + histQ[12])
                               + C4 * (histQ[4] + histQ[10])
                               + C6 * (histQ[6] + histQ[8])
                               + C7 * histQ[7];

                    outIQ[2 * outCount]     = static_cast<int32_t>(std::lrintf(accI));
                    outIQ[2 * outCount + 1] = static_cast<int32_t>(std::lrintf(accQ));
                    ++outCount;
                }
                oddPhase = !oddPhase;
            }
            return outCount;
        }
    };

    inline double normalizeSampleRate(double rateHz) {
        if (rateHz <= 288000.0) return 192000.0;
        if (rateHz <= 576000.0) return 384000.0;
        if (rateHz <= 1152000.0) return 768000.0;
        if (rateHz <= 2304000.0) return 1536000.0;
        if (rateHz <= 4608000.0) return 3072000.0;
        if (rateHz <= 9216000.0) return 6144000.0;
        if (rateHz <= 18432000.0) return 12288000.0;
        return 24576000.0;
    }

    inline int softwareDecimationStages(double normRateHz) {
        if (normRateHz == 384000.0) return 3;  // 3.072 MHz / 8
        if (normRateHz == 768000.0) return 2;  // 3.072 MHz / 4
        if (normRateHz == 1536000.0) return 1; // 3.072 MHz / 2
        return 0;
    }

    inline std::string trimAndLower(const std::string& s) {
        size_t start = 0;
        while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) ++start;
        size_t end = s.size();
        while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) --end;
        std::string out;
        out.reserve(end - start);
        for (size_t i = start; i < end; ++i) {
            out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(s[i]))));
        }
        return out;
    }

    inline uint8_t computeDcnChecksum(const uint8_t pkt[64]) {
        uint8_t sum = 0;
        for (size_t i = 0; i < 63; ++i) {
            sum = static_cast<uint8_t>(sum + pkt[i]);
        }
        return static_cast<uint8_t>(~sum + 1);
    }

    inline void writeLe16(uint8_t* dst, uint16_t val) {
        dst[0] = static_cast<uint8_t>(val & 0xFF);
        dst[1] = static_cast<uint8_t>((val >> 8) & 0xFF);
    }

    inline void writeLe32(uint8_t* dst, uint32_t val) {
        dst[0] = static_cast<uint8_t>(val & 0xFF);
        dst[1] = static_cast<uint8_t>((val >> 8) & 0xFF);
        dst[2] = static_cast<uint8_t>((val >> 16) & 0xFF);
        dst[3] = static_cast<uint8_t>((val >> 24) & 0xFF);
    }

    inline uint16_t readLe16(const uint8_t* src) {
        return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
    }

    inline uint32_t readLe32(const uint8_t* src) {
        return static_cast<uint32_t>(src[0]) |
               (static_cast<uint32_t>(src[1]) << 8) |
               (static_cast<uint32_t>(src[2]) << 16) |
               (static_cast<uint32_t>(src[3]) << 24);
    }

} // namespace elads3::internal
