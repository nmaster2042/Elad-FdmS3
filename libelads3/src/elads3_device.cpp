#include "elads3_internal.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <algorithm>
#include <vector>
#include <filesystem>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <poll.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

namespace elads3 {

    namespace {

        constexpr internal::Si5338Entry SI5338_STREAM_TABLE[] = {
            #include "si5338_stream.inc"
        };

        std::string findUbloxTtyPort() {
            namespace fs = std::filesystem;
            std::error_code ec;
            const fs::path usbDevices("/sys/bus/usb/devices");
            if (!fs::exists(usbDevices, ec)) return "";

            for (const auto& entry : fs::directory_iterator(usbDevices, ec)) {
                fs::path vidFile = entry.path() / "idVendor";
                fs::path pidFile = entry.path() / "idProduct";
                if (!fs::exists(vidFile, ec) || !fs::exists(pidFile, ec)) continue;

                std::ifstream vf(vidFile);
                std::ifstream pf(pidFile);
                std::string vid, pid;
                if (!(vf >> vid) || !(pf >> pid)) continue;
                if (vid != "1546" || pid != "01a9") continue;

                for (const auto& sub : fs::recursive_directory_iterator(entry.path(), ec)) {
                    std::string name = sub.path().filename().string();
                    if (name.rfind("ttyACM", 0) == 0 || name.rfind("ttyUSB", 0) == 0) {
                        std::string devPath = "/dev/" + name;
                        if (fs::exists(devPath, ec)) {
                            return devPath;
                        }
                    }
                }
            }
            return "";
        }

        void parseNmeaGga(const std::string& line, GpsStatus& status) {
            if (line.rfind("$GPGGA,", 0) != 0 && line.rfind("$GNGGA,", 0) != 0) return;

            std::vector<std::string> fields;
            std::stringstream ss(line);
            std::string item;
            while (std::getline(ss, item, ',')) {
                fields.push_back(item);
            }
            if (fields.size() > 7) {
                try {
                    if (!fields[6].empty()) {
                        status.fixQuality = std::stoi(fields[6]);
                        status.fixValid = (status.fixQuality > 0);
                    }
                    if (!fields[7].empty()) {
                        status.satellites = std::stoi(fields[7]);
                    }
                } catch (...) {
                }
            }
        }

        bool parseUbxNavPvt(const std::vector<uint8_t>& buf, GpsStatus& status) {
            for (size_t i = 0; i + 100 <= buf.size(); ++i) {
                if (buf[i] == 0xB5 && buf[i + 1] == 0x62 &&
                    buf[i + 2] == 0x01 && buf[i + 3] == 0x07 &&
                    buf[i + 4] == 0x5C && buf[i + 5] == 0x00) {
                    const uint8_t* p = &buf[i + 6];
                uint8_t ckA = 0, ckB = 0;
                for (size_t k = 2; k < 98; ++k) {
                    ckA = static_cast<uint8_t>(ckA + buf[i + k]);
                    ckB = static_cast<uint8_t>(ckB + ckA);
                }
                if (ckA != buf[i + 98] || ckB != buf[i + 99]) continue;

                uint8_t fixType = p[20];
                    uint8_t flags = p[21];
                    uint8_t numSV = p[23];
                    bool gnssFixOk = (flags & 0x01) != 0;

                    status.fixValid = gnssFixOk && (fixType >= 2);
                    if (!status.fixValid) {
                        status.fixQuality = 0;
                    } else if (flags & 0x02) {
                        status.fixQuality = 2; // Differential / SBAS
                    } else {
                        status.fixQuality = 1; // Standard GNSS fix
                    }
                    status.satellites = static_cast<int>(numSV);
                    return true;
                    }
            }
            return false;
        }

        bool extractJsonInt(const std::string& json, const std::string& key, int& outVal) {
            std::string needle = "\"" + key + "\":";
            size_t pos = json.find(needle);
            if (pos == std::string::npos) return false;
            pos += needle.size();
            while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
            if (pos >= json.size() || (!std::isdigit(static_cast<unsigned char>(json[pos])) && json[pos] != '-')) {
                return false;
            }
            try {
                size_t idx = 0;
                outVal = std::stoi(json.substr(pos), &idx);
                return idx > 0;
            } catch (...) {
                return false;
            }
        }

        bool queryGpsdDaemon(GpsStatus& st) {
            int sock = ::socket(AF_INET, SOCK_STREAM, 0);
            if (sock < 0) return false;

            int flags = ::fcntl(sock, F_GETFL, 0);
            if (flags >= 0) {
                ::fcntl(sock, F_SETFL, flags | O_NONBLOCK);
            }

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(2947);
            ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

            int rc = ::connect(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            if (rc < 0 && errno != EINPROGRESS) {
                ::close(sock);
                return false;
            }

            struct pollfd pfd{};
            pfd.fd = sock;
            pfd.events = POLLOUT;
            if (::poll(&pfd, 1, 200) <= 0) {
                ::close(sock);
                return false;
            }

            int soErr = 0;
            socklen_t len = sizeof(soErr);
            if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &soErr, &len) < 0 || soErr != 0) {
                ::close(sock);
                return false;
            }

            const std::string watchCmd = "?WATCH={\"enable\":true,\"json\":true}\n";
            if (::send(sock, watchCmd.data(), watchCmd.size(), 0) < 0) {
                ::close(sock);
                return false;
            }

            std::string accum;
            char buf[1024];
            bool gotTpv = false;
            bool gotSky = false;
            auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1200);

            while ((!gotTpv || !gotSky) && std::chrono::steady_clock::now() < deadline) {
                pfd.fd = sock;
                pfd.events = POLLIN;
                int prc = ::poll(&pfd, 1, 200);
                if (prc > 0 && (pfd.revents & POLLIN)) {
                    ssize_t n = ::recv(sock, buf, sizeof(buf), 0);
                    if (n <= 0) break;
                    accum.append(buf, static_cast<size_t>(n));
                    size_t pos = 0;
                    while ((pos = accum.find('\n')) != std::string::npos) {
                        std::string line = accum.substr(0, pos);
                        accum.erase(0, pos + 1);
                        if (!line.empty() && line.back() == '\r') line.pop_back();

                        if (line.find("\"class\":\"TPV\"") != std::string::npos) {
                            int mode = 0;
                            if (extractJsonInt(line, "mode", mode)) {
                                st.fixValid = (mode >= 2);
                                int statusVal = 0;
                                if (extractJsonInt(line, "status", statusVal) && statusVal > 0) {
                                    st.fixQuality = statusVal;
                                } else {
                                    st.fixQuality = (mode >= 2) ? 1 : 0;
                                }
                                gotTpv = true;
                            }
                        } else if (line.find("\"class\":\"SKY\"") != std::string::npos) {
                            int uSat = 0;
                            if (extractJsonInt(line, "uSat", uSat)) {
                                st.satellites = uSat;
                                gotSky = true;
                            }
                        }
                    }
                }
            }

            const std::string unwatchCmd = "?WATCH={\"enable\":false}\n";
            ::send(sock, unwatchCmd.data(), unwatchCmd.size(), 0);
            ::close(sock);
            return (gotTpv || gotSky);
        }

    } // namespace

    Device::Device() {
        for (auto& slot : _preselectorSlots) {
            slot.enabled = false;
            slot.minHz = 0.0;
            slot.maxHz = 0.0;
        }
        _preselectorBypassSlot = 8;
        _preselectorSlots[7] = {true, 0.0, 54000000.0};
    }

    Device::~Device() {
        close();
    }

    std::string Device::bitstreamPathForRate(double sampleRateHz) const {
        double norm = internal::normalizeSampleRate(sampleRateHz);
        std::string suffix = "192k";
        if (norm >= 24000000.0) suffix = "24576k";
        else if (norm >= 12000000.0) suffix = "12288k";
        else if (norm >= 6000000.0) suffix = "6144k";
        else if (norm >= 384000.0) suffix = "3072k";

        std::string path = _firmwareDir + "/firmware/fdms3_fpga_" + suffix + ".bin";
        std::ifstream test(path, std::ios::binary);
        if (test.good()) return path;

        return "/usr/local/share/elads3/firmware/fdms3_fpga_" + suffix + ".bin";
    }

    std::vector<DeviceInfo> Device::enumerate() {
        std::vector<DeviceInfo> result;
        libusb_context* ctx = nullptr;
        if (libusb_init(&ctx) != 0) return result;

        libusb_device** list = nullptr;
        ssize_t cnt = libusb_get_device_list(ctx, &list);
        for (ssize_t i = 0; i < cnt; ++i) {
            libusb_device_descriptor desc{};
            if (libusb_get_device_descriptor(list[i], &desc) == 0) {
                bool isElad = (desc.idVendor == internal::VID_ELAD && desc.idProduct == internal::PID_FDMS3);
                bool isBoot = (desc.idVendor == internal::VID_ELAD && desc.idProduct == internal::PID_FX3_BOOT);
                if (isElad || isBoot) {
                    DeviceInfo info;
                    info.bus = libusb_get_bus_number(list[i]);
                    info.address = libusb_get_device_address(list[i]);
                    info.bootloaderMode = isBoot;
                    info.serial = isBoot ? "FX3-BOOT" : "Unknown";

                    libusb_device_handle* h = nullptr;
                    if (libusb_open(list[i], &h) == 0) {
                        if (!isBoot) {
                            uint8_t serBuf[17] = {0};
                            int rc = libusb_control_transfer(
                                h,
                                LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE | LIBUSB_ENDPOINT_IN,
                                162,
                                0x4080,
                                1,
                                serBuf,
                                16,
                                200
                            );
                            if (rc > 0 && std::isalnum(serBuf[0])) {
                                serBuf[16] = '\0';
                                info.serial = reinterpret_cast<char*>(serBuf);
                            }
                        }
                        libusb_close(h);
                    }
                    result.push_back(info);
                }
            }
        }
        if (list) libusb_free_device_list(list, 1);
        libusb_exit(ctx);
        return result;
    }

    bool Device::probeDownconverterHardware() {
        if (!_ctx) return false;
        libusb_device** list = nullptr;
        ssize_t cnt = libusb_get_device_list(_ctx, &list);
        bool found = false;
        for (ssize_t i = 0; i < cnt; ++i) {
            libusb_device_descriptor desc{};
            if (libusb_get_device_descriptor(list[i], &desc) == 0) {
                if (desc.idVendor == internal::VID_ELAD && desc.idProduct == internal::PID_DCM_HID) {
                    found = true;
                    break;
                }
            }
        }
        if (list) libusb_free_device_list(list, 1);
        return found;
    }

    ClockStatus Device::queryClockStatus() const {
        ClockStatus st{};
        if (!_handle) return st;

        uint8_t fpgaStatus = 0;
        if (ctrlRead(229, 0x0000, 0, &fpgaStatus, 1)) {
            st.valid = true;
            st.rawRegDA = fpgaStatus;
            st.pllLocked = (fpgaStatus == 0x01);
        }
        return st;
    }

    GpsStatus Device::queryGpsStatus() const {
        GpsStatus st{};
        if (!_ctx) return st;

        libusb_device** list = nullptr;
        ssize_t cnt = libusb_get_device_list(_ctx, &list);
        for (ssize_t i = 0; i < cnt; ++i) {
            libusb_device_descriptor desc{};
            if (libusb_get_device_descriptor(list[i], &desc) == 0) {
                if (desc.idVendor == 0x1546 && desc.idProduct == 0x01A9) {
                    st.detected = true;
                    break;
                }
            }
        }
        if (list) libusb_free_device_list(list, 1);
        if (!st.detected) return st;

        st.port = findUbloxTtyPort();
        bool gotFixData = false;

        if (!st.port.empty()) {
            int fd = ::open(st.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            if (fd >= 0) {
                struct termios tio{};
                if (tcgetattr(fd, &tio) == 0) {
                    cfmakeraw(&tio);
                    cfsetispeed(&tio, B9600);
                    cfsetospeed(&tio, B9600);
                    tcsetattr(fd, TCSANOW, &tio);
                }

                // 1. Poll UBX-NAV-PVT immediately (works even when gpsd disabled NMEA output)
                const uint8_t ubxPollNavPvt[] = {
                    0xB5, 0x62, 0x01, 0x07, 0x00, 0x00, 0x08, 0x19
                };
                // 2. Also restore UBX+NMEA protocols and NMEA GGA 1Hz on USB port (port 3)
                const uint8_t ubxCfgPrtUsb[] = {
                    0xB5, 0x62, 0x06, 0x00, 0x14, 0x00,
                    0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                    0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x03, 0x00,
                    0x00, 0x00, 0x00, 0x00,
                    0x1F, 0x9E
                };
                const uint8_t ubxEnableGga[] = {
                    0xB5, 0x62, 0x06, 0x01, 0x08, 0x00,
                    0xF0, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
                    0xFF, 0x23
                };
                ssize_t w0 = ::write(fd, ubxPollNavPvt, sizeof(ubxPollNavPvt));
                ssize_t w1 = ::write(fd, ubxCfgPrtUsb, sizeof(ubxCfgPrtUsb));
                ssize_t w2 = ::write(fd, ubxEnableGga, sizeof(ubxEnableGga));
                (void)w0;
                (void)w1;
                (void)w2;

                std::vector<uint8_t> rawBuf;
                std::string textAccum;
                uint8_t buf[256];
                auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1300);

                while (!gotFixData && std::chrono::steady_clock::now() < deadline) {
                    struct pollfd pfd{};
                    pfd.fd = fd;
                    pfd.events = POLLIN;
                    int prc = ::poll(&pfd, 1, 200);
                    if (prc > 0 && (pfd.revents & POLLIN)) {
                        ssize_t n = ::read(fd, buf, sizeof(buf));
                        if (n > 0) {
                            rawBuf.insert(rawBuf.end(), buf, buf + n);
                            if (parseUbxNavPvt(rawBuf, st)) {
                                gotFixData = true;
                                break;
                            }

                            textAccum.append(reinterpret_cast<char*>(buf), static_cast<size_t>(n));
                            size_t pos = 0;
                            while ((pos = textAccum.find('\n')) != std::string::npos) {
                                std::string line = textAccum.substr(0, pos);
                                textAccum.erase(0, pos + 1);
                                if (!line.empty() && line.back() == '\r') line.pop_back();
                                if (line.rfind("$GPGGA,", 0) == 0 || line.rfind("$GNGGA,", 0) == 0) {
                                    parseNmeaGga(line, st);
                                    gotFixData = true;
                                    break;
                                }
                            }
                        }
                    }
                }
                ::close(fd);
            }
        }

        if (!gotFixData) {
            if (queryGpsdDaemon(st)) {
                if (st.port.empty()) {
                    st.port = "gpsd://127.0.0.1:2947";
                } else {
                    st.port += " (via gpsd)";
                }
            }
        }

        return st;
    }

    bool Device::open(const std::string& firmwareDir, double initialSampleRateHz) {
        if (_handle) return true;
        _firmwareDir = firmwareDir;
        _sampleRateHz = internal::normalizeSampleRate(initialSampleRateHz);
        _loadedBitstream.clear();
        _hasDownconverter = false;
        _dcnClockConfigured = false;
        _dcnPowered = false;
        _dcnActive = false;

        if (libusb_init(&_ctx) != 0) {
            std::cerr << "[elads3] libusb_init failed" << std::endl;
            return false;
        }

        libusb_device_handle* bootHandle = libusb_open_device_with_vid_pid(_ctx, internal::VID_ELAD, internal::PID_FX3_BOOT);
        if (bootHandle) {
            std::cout << "[elads3] FX3 bootloader detected (1721:0629), uploading firmware..." << std::endl;
            _handle = bootHandle;
            if (!uploadFx3Firmware(_firmwareDir + "/firmware/fx3_segments.txt")) {
                close();
                return false;
            }
            libusb_close(_handle);
            _handle = nullptr;

            for (int attempt = 0; attempt < 25; ++attempt) {
                _handle = libusb_open_device_with_vid_pid(_ctx, internal::VID_ELAD, internal::PID_FDMS3);
                if (_handle) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
        } else {
            _handle = libusb_open_device_with_vid_pid(_ctx, internal::VID_ELAD, internal::PID_FDMS3);
        }

        if (!_handle) {
            std::cerr << "[elads3] ELAD FDM-S3 (1721:0628) not found or permission denied." << std::endl;
            close();
            return false;
        }

        if (libusb_kernel_driver_active(_handle, 0) == 1) {
            libusb_detach_kernel_driver(_handle, 0);
        }

        int rc = libusb_claim_interface(_handle, 0);
        if (rc != 0) {
            std::cerr << "[elads3] libusb_claim_interface(0) failed: " << libusb_error_name(rc) << std::endl;
            close();
            return false;
        }

        _serial = "Unknown";
        uint8_t serBuf[17] = {0};
        if (ctrlRead(162, 0x4080, 1, serBuf, 16) && std::isalnum(serBuf[0])) {
            serBuf[16] = '\0';
            _serial = reinterpret_cast<char*>(serBuf);
        }

        _hasDownconverter = probeDownconverterHardware();
        if (_hasDownconverter) {
            std::cout << "[elads3] Internal SHF Downconverter Module (DCM 1721:0630) detected (9 kHz - 4.25 GHz)." << std::endl;
        } else {
            std::cout << "[elads3] Standard FDM-S3 detected (no DCM module, 9 kHz - 108 MHz)." << std::endl;
        }

        uint8_t fpgaStatus = 0;
        ctrlRead(229, 0x0000, 0, &fpgaStatus, 1);
        std::string targetBitstream = bitstreamPathForRate(_sampleRateHz);
        if (fpgaStatus == 0x01) {
            std::cout << "[elads3] Warm start: Si5338 already running (status=0x1)." << std::endl;
        } else {
            std::cout << "[elads3] Cold start: programming Si5338 clock synthesizer..." << std::endl;
            if (!initSi5338()) {
                close();
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        ClockStatus clk = queryClockStatus();
        if (clk.valid && clk.pllLocked) {
            std::cout << "[elads3] Clock Si5338: RUNNING (auto-switching 10 MHz EXT REF / GPSDO / Internal TCXO)." << std::endl;
        }

        GpsStatus gps = queryGpsStatus();
        if (gps.detected) {
            std::cout << "[elads3] Internal u-blox GNSS (1546:01a9): "
            << (gps.port.empty() ? "no tty" : gps.port)
            << " | Fix=" << (gps.fixValid ? "LOCKED" : "NO FIX")
            << " (quality=" << gps.fixQuality << ", sats=" << gps.satellites << ")"
            << std::endl;
        } else {
            std::cout << "[elads3] Internal u-blox GNSS: not detected." << std::endl;
        }

        if (!uploadFpgaBitstream(targetBitstream)) {
            close();
            return false;
        }
        _loadedBitstream = targetBitstream;
        ctrlRead(229, 0x0000, 0, &fpgaStatus, 1);

        ctrlWriteEmpty(233, 0x0001, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        ctrlWriteEmpty(233, 0x0000, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        uint8_t statusBuf[8] = {0};
        ctrlRead(188, 0x9000, 1, statusBuf, 4);

        uint8_t powerSteps[][2] = {{0x14, 0x00}, {0x54, 0x00}, {0xD4, 0x00}, {0xF4, 0x00}};
        for (const auto& step : powerSteps) {
            ctrlWrite(188, 0x0010, 2, step, 2);
            ctrlWriteEmpty(234, 0x0000, 1);
            ctrlWriteEmpty(234, 0x0000, 2);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        applyFrontEndState(true);
        return true;
    }

    void Device::close() {
        stopStream();
        if (_dcnPowered) {
            setDownconverterPower(false);
        }
        if (_handle) {
            uint8_t idlePayload[2] = {0x14, 0x00};
            uint8_t valPayload[1] = {0x04};
            ctrlWrite(188, 0x0010, 2, idlePayload, 2);
            ctrlWriteEmpty(234, 0x0000, 1);
            ctrlWriteEmpty(234, 0x0000, 2);
            ctrlWrite(188, 0x0020, 1, valPayload, 1);
        }
        if (_handle) {
            libusb_release_interface(_handle, 0);
            libusb_close(_handle);
            _handle = nullptr;
        }
        if (_ctx) {
            libusb_exit(_ctx);
            _ctx = nullptr;
        }
    }

    bool Device::ctrlWrite(uint8_t request, uint16_t value, uint16_t index, const uint8_t* data, uint16_t length) {
        if (!_handle) return false;
        int rc = libusb_control_transfer(
            _handle,
            LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE | LIBUSB_ENDPOINT_OUT,
            request,
            value,
            index,
            const_cast<uint8_t*>(data),
                                         length,
                                         1000
        );
        return rc == length;
    }

    bool Device::ctrlWriteEmpty(uint8_t request, uint16_t value, uint16_t index) {
        if (!_handle) return false;
        int rc = libusb_control_transfer(
            _handle,
            LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE | LIBUSB_ENDPOINT_OUT,
            request,
            value,
            index,
            nullptr,
            0,
            1000
        );
        return rc >= 0;
    }

    bool Device::ctrlRead(uint8_t request, uint16_t value, uint16_t index, uint8_t* data, uint16_t length) const {
        if (!_handle) return false;
        int rc = libusb_control_transfer(
            _handle,
            LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE | LIBUSB_ENDPOINT_IN,
            request,
            value,
            index,
            data,
            length,
            1000
        );
        return rc >= 0;
    }

    bool Device::uploadFx3Firmware(const std::string& segmentsTxtPath) {
        std::ifstream file(segmentsTxtPath);
        if (!file.is_open()) {
            std::cerr << "[elads3] Cannot open FX3 firmware segments: " << segmentsTxtPath << std::endl;
            return false;
        }

        std::string line;
        size_t segCount = 0;
        while (std::getline(file, line)) {
            std::istringstream iss(line);
            std::string wValStr, wIdxStr, hexData;
            if (!(iss >> wValStr >> wIdxStr >> hexData)) continue;

            uint16_t wValue = static_cast<uint16_t>(std::stoul(wValStr, nullptr, 16));
            uint16_t wIndex = static_cast<uint16_t>(std::stoul(wIdxStr, nullptr, 10));

            std::string cleanHex;
            cleanHex.reserve(hexData.size());
            for (char c : hexData) {
                if (c != ':') cleanHex += c;
            }

            std::vector<uint8_t> data;
            data.reserve(cleanHex.size() / 2);
            for (size_t i = 0; i + 1 < cleanHex.length(); i += 2) {
                data.push_back(static_cast<uint8_t>(std::stoul(cleanHex.substr(i, 2), nullptr, 16)));
            }

            if (!ctrlWrite(0xA0, wValue, wIndex, data.data(), static_cast<uint16_t>(data.size()))) {
                std::cerr << "[elads3] FX3 segment upload failed at segment " << segCount << std::endl;
                return false;
            }
            ++segCount;
        }

        if (segCount == 0) {
            std::cerr << "[elads3] No FX3 firmware segments found in " << segmentsTxtPath << std::endl;
            return false;
        }

        int ret = libusb_control_transfer(_handle, 0x40, 0xA0, 0xf5dc, 0x4000, nullptr, 0, 1000);
        if (ret < 0 && ret != LIBUSB_ERROR_NO_DEVICE && ret != LIBUSB_ERROR_PIPE) {
            std::cerr << "[elads3] FX3 execution trigger failed: " << libusb_error_name(ret) << std::endl;
            return false;
        }
        std::cout << "[elads3] FX3 firmware uploaded (" << segCount << " segments), waiting for USB 3.0 re-enumeration..." << std::endl;
        return true;
    }

    bool Device::initSi5338() {
        size_t count = sizeof(SI5338_STREAM_TABLE) / sizeof(SI5338_STREAM_TABLE[0]);
        std::cout << "[elads3] Programming Si5338 clock synthesizer (" << count << " registers)..." << std::endl;
        for (const auto& entry : SI5338_STREAM_TABLE) {
            if (!ctrlWrite(0xBA, entry.reg, 112, &entry.val, 1)) {
                std::cerr << "[elads3] Si5338 write failed at reg 0x" << std::hex << entry.reg << std::dec << std::endl;
                return false;
            }
        }
        return true;
    }

    bool Device::enableDcnClockRef() {
        if (!_handle || _dcnClockConfigured) return true;
        constexpr internal::Si5338Entry DCN_CLK_REGS[] = {
            {0x0020, 0xC1},
            {0x0025, 0x00},
            {0x0021, 0xC0},
            {0x0026, 0x06},
            {0x0022, 0xC0},
            {0x0027, 0x06}
        };
        for (const auto& entry : DCN_CLK_REGS) {
            if (!ctrlWrite(0xBA, entry.reg, 112, &entry.val, 1)) {
                return false;
            }
        }
        _dcnClockConfigured = true;
        return true;
    }

    bool Device::uploadFpgaBitstream(const std::string& bitstreamPath) {
        std::ifstream file(bitstreamPath, std::ios::binary);
        if (!file.is_open()) {
            std::cerr << "[elads3] Cannot open FPGA bitstream: " << bitstreamPath << std::endl;
            return false;
        }

        std::vector<uint8_t> bitstream((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        uint8_t buf[2] = {0};

        ctrlRead(235, 0x0000, 0, buf, 1);

        uint8_t trig = 0xaa;
        if (!ctrlWrite(230, 0x4050, 1, &trig, 1)) {
            std::cerr << "[elads3] FPGA 0xE6 trigger failed." << std::endl;
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        ctrlRead(255, 0x0000, 0, buf, 2);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        ctrlRead(255, 0x0000, 0, buf, 2);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        ctrlRead(227, 0x6e64, 37, buf, 1);

        if (!ctrlWriteEmpty(228, 0x0000, 0)) {
            std::cerr << "[elads3] FPGA 0xE4 start command failed." << std::endl;
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));

        const size_t chunkSize = 16384;
        size_t offset = 0;
        while (offset < bitstream.size()) {
            int len = static_cast<int>(std::min(chunkSize, bitstream.size() - offset));
            int transferred = 0;
            int ret = libusb_bulk_transfer(_handle, internal::EP_FPGA_OUT, bitstream.data() + offset, len, &transferred, 2000);
            if (ret < 0 || transferred != len) {
                std::cerr << "[elads3] FPGA Bulk OUT failed at offset " << offset << ": "
                << libusb_error_name(ret) << std::endl;
                return false;
            }
            offset += static_cast<size_t>(len);
        }

        std::cout << "[elads3] FPGA bitstream loaded (" << bitstreamPath << ", " << offset << " bytes)." << std::endl;
        return true;
    }

} // namespace elads3
