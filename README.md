# Elad-FdmS3 — Linux C++17 Driver & SoapySDR Module for ELAD FDM-S3

Native open-source Linux driver for the **ELAD FDM-S3** wideband SDR receiver (16-bit direct sampling up to 24.576 MHz instantaneous bandwidth), including full support for the internal **DCM (Downconverter Module)** extending frequency coverage from **9 kHz to 4.25 GHz**.

---

## Features

* **Complete USB 3.0 Hardware Initialization & Auto-Detection:**
  * Automatic Cypress FX3 firmware upload (`1721:0629` → `1721:0628`) on cold start.
  * Automatic hardware detection of the internal **SHF Downconverter Module (`DCM 1721:0630`)** at startup (`FDM-S3` vs `FDM-S3 + DCM`).
  * **Si5338** clock synthesizer programming and dynamic FPGA bitstream loading based on the selected sample rate.
* **Continuous Frequency Coverage from 9 kHz to 4.25 GHz:**
  * **Direct Sampling HF / Low-VHF (9 kHz – 108 MHz):** Control over `HF-1`, `HF-2`, and `VHF/UHF` antenna ports, step attenuators (`0 / -6 / -12 / -18 dB`), VHF LNA preamplifier, independent `HF-2` and `VHF/DCM` DC Bias-Tees, internal HF/FM filter bypass, and automatic or manual selection of the **8 HF preselector slots** (configured via `~/.config/elads3/preselectors.conf`, `/etc/elads3/preselectors.conf`, or `elads3_cli`).
  * **DCM Downconverter Module (108 MHz – 4.25 GHz):** Native USB HID control (`1721:0630`), factory EEPROM calibration table readout (48 sub-bands and 36 filter interpolation points), manual two-stage power & RF routing (`DCM Power`, `Enable DCM`) or optional automatic switching (`DCM Auto-Switch (>108 MHz)` / `dcn_auto`), 6-step RF gain/attenuation (`Preamp 2`, `Preamp 1`, `Bypass`, `ATT 5dB`, `ATT 10dB`, `ATT 15dB`), optional FDM-SW2 IQ level compensation (`DCM Gain Calibration`), and automatic spectrum inversion correction.
* **Clock Reference & Built-in GNSS Diagnostics (UBX / NMEA / `gpsd`):**
  * Automatic hardware switching on the **Si5338** synthesizer between **10 MHz External Reference (`10 MHz REF IN`)**, internal **GPSDO**, and internal **TCXO**.
  * Automatic detection and real-time status readout of the built-in **u-blox GNSS receiver (`1546:01a9`)** (`gps_port`, `gps_fix`, `gps_satellites`) via hybrid direct **UBX (`UBX-NAV-PVT`) / NMEA (`$GNGGA`/`$GPGGA`)** polling on `/dev/ttyACMx` with seamless TCP fallback to **`gpsd` (`127.0.0.1:2947`)** when `gpsd` or `xgps` is active.
* **Supported Sample Rates:**
  * `192 kS/s`, `384 kS/s`, `768 kS/s`, `1.536 MS/s`, `3.072 MS/s`, `6.144 MS/s`, `12.288 MS/s`, and `24.576 MS/s` (using a 15-tap high-rejection half-band FIR software decimator for intermediate rates).
* **Linux SDR Ecosystem Integration:**
  * Standalone C++17 shared library (`libelads3.so`).
  * Standard-compliant **SoapySDR** support module (`libelads3Support.so`), compatible with **SDR++**, **Gqrx**, **CubicSDR**, **GNU Radio**, etc.
  * Command-line diagnostic and preselector configuration utility (`elads3_cli`).

---

## Repository Structure

```text
Elad-FdmS3/
├── CMakeLists.txt                  # Build, install, and uninstall configuration
├── LICENSE                         # MIT License
├── README.md                       # Project documentation
├── config/
│   ├── preselectors.conf           # Default factory preselector config (installed to /etc/elads3/)
│   └── preselectors.conf.example   # Example DL2EBV + FLP-500K preselector filter table
├── scripts/
│   └── extract_elads3_firmware.py  # Standalone Python firmware extractor
├── firmware/                       # Target directory for extracted FX3 & FPGA files (not included)
├── libelads3/
│   ├── include/
│   │   └── elads3.hpp              # Public C++17 library API
│   └── src/
│       ├── elads3_internal.hpp     # Internal USB/HID constants, helpers, and FIR filter
│       ├── si5338_stream.inc       # Si5338 clock synthesizer register map
│       ├── elads3_device.cpp       # USB 3.0 lifecycle, FX3/FPGA loader, Si5338 & GNSS probe
│       ├── elads3_dcm.cpp          # DCM HID protocol, EEPROM calibration, and SHF tuning
│       ├── elads3_frontend.cpp     # RF routing, HF preselectors, hot-reload, and gain controls
│       ├── elads3_stream.cpp       # Asynchronous USB Bulk IQ streaming and decimation
│       └── elads3_cli.cpp          # Standalone CLI diagnostic and preselector config tool
├── SoapyEladS3/
│   ├── Registration.cpp            # SoapySDR device discovery and enumeration
│   ├── Settings.cpp                # RF controls, gains, antennas, GNSS info, and DCM settings
│   └── Streaming.cpp               # IQ stream format conversion (CF32, CS32)
└── udev/
    └── 99-elad-fdms3.rules         # Non-root USB/HID/TTY device permissions
```

---

## Prerequisites (Debian / Ubuntu)

Install the build toolchain, `Python 3`, and the `libusb-1.0` and `SoapySDR` development headers:

```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config python3 libusb-1.0-0-dev libsoapysdr-dev soapysdr-tools
```

---

## Step 1: Extract the Firmware Files

Due to copyright restrictions, the Cypress FX3 firmware and Xilinx FPGA bitstreams are **not distributed** in this repository. You must extract them from an official **ELAD FDM-SW2** installation directory (containing `ELAD_basic_USB_FX3.dll` and `ExtIOmc_ELAD_FDMS3.dll`) using the provided Python script:

```bash
python3 scripts/extract_elads3_firmware.py /path/to/ELAD_FDM-SW2 -o ./firmware
```

*(The script requires only the Python 3 standard library—no `pip` packages needed.)*

This will generate the 6 required firmware files inside `./firmware/`:
* `fx3_segments.txt`
* `fdms3_fpga_192k.bin`
* `fdms3_fpga_3072k.bin`
* `fdms3_fpga_6144k.bin`
* `fdms3_fpga_12288k.bin`
* `fdms3_fpga_24576k.bin`

---

## Step 2: Build and Install

Once `./firmware/` is populated, configure, compile, and install the project:

1. **Create a build directory and configure CMake:**

```bash
mkdir -p build && cd build
cmake ..
```

2. **Compile the library, CLI tool, and SoapySDR module:**

```bash
make -j$(nproc)
```

3. **Install system-wide (including the extracted firmwares, `/etc/elads3/preselectors.conf`, and udev rule):**

```bash
sudo make install
sudo ldconfig
sudo udevadm control --reload-rules && sudo udevadm trigger
```

*(Ensure `udev/99-elad-fdms3.rules` includes permissions for `1721:0628`, `1721:0629`, `1721:0630` (`usb` & `hidraw`), `0403:6015` (`usb` & `tty`), and `1546:01a9` (`usb` & `tty`) for the built-in u-blox GNSS port.)*

---

## Verification

1. **Verify that SoapySDR loads the module:**

```bash
SoapySDRUtil --info
```

Expected output:

```text
Module found: /usr/local/lib/SoapySDR/modules0.8/libelads3Support.so (0.3.0)
Available factories... ..., elads3, ...
```

2. **Probe the connected USB 3.0 receiver (preselector config, hardware, DCM, Si5338, and GNSS status):**

```bash
SoapySDRUtil --probe="driver=elads3"
```

Expected output:

```text
[elads3] Loaded HF preselector configuration from /etc/elads3/preselectors.conf
[elads3] Internal SHF Downconverter Module (DCM 1721:0630) detected (9 kHz - 4.25 GHz).
[elads3] Warm start: Si5338 already running (status=0x1).
[elads3] Clock Si5338: RUNNING (auto-switching 10 MHz EXT REF / GPSDO / Internal TCXO).
[elads3] Internal u-blox GNSS (1546:01a9): /dev/ttyACM0 (via gpsd) | Fix=LOCKED (quality=1, sats=25)
[elads3] FPGA bitstream loaded (/usr/local/share/elads3/firmware/fdms3_fpga_3072k.bin, 2453092 bytes).
```

---

## HF Preselector Configuration (`preselectors.conf` & `elads3_cli`)

Hardware preselector filter ranges are stored in plain configuration files so that any SDR client (SDR++, Gqrx, GNU Radio, etc.) stays clean (exposing only the quick **Preselector Mode** selector: `Auto` or `Slot 1..8`) and never overwrites your physical filter table. `libelads3` also automatically hot-reloads `preselectors.conf` on frequency changes if you edit the file while an SDR application is running.

* **Configuration Hierarchy:**
  1. **User configuration (highest priority):** `~/.config/elads3/preselectors.conf` (or `$XDG_CONFIG_HOME/elads3/preselectors.conf`).
  2. **System-wide configuration:** `/etc/elads3/preselectors.conf` (installed with factory defaults: Slot 8 bypass `0 - 54 MHz`).
* **CLI Management Commands (`elads3_cli`):**

```bash
# Display the active HF preselector table
elads3_cli --show-preselectors

# Configure a slot (in MHz) and save to ~/.config/elads3/preselectors.conf
elads3_cli --set-slot 1 0.009 0.500

# Disable a slot
elads3_cli --disable-slot 1

# Set the bypass jumper slot (1..8, or 0 if all 8 slots contain filters)
elads3_cli --set-bypass 8

# Promote your user configuration system-wide to /etc/elads3/preselectors.conf
sudo elads3_cli --save-system-preselectors
```

* **Example Filter Set:** Copy `/etc/elads3/preselectors.conf.example` (or `config/preselectors.conf.example`) to `~/.config/elads3/preselectors.conf` to start from a pre-configured VLF + DL2EBV bandpass set.

---

## Using with SDR++

1. Launch **SDR++**.
2. In the **Source** panel, select **SoapySDR** and choose the **ELAD FDM-S3** (or **ELAD FDM-S3 + DCM**) device.
3. Select your desired sample rate (up to **24.576 MHz**).
4. **To receive frequencies above 108 MHz (DAB+, Airband, 4G/5G, Wi-Fi, L/S-band Satellites, up to 4.25 GHz):**
   * **Automatic Mode (Recommended for scanning):** Enable **DCM Auto-Switch (>108 MHz)** (or pass `dcn_auto=1` in SoapySDR device arguments). Tuning above 108 MHz automatically powers on the DCM, loads EEPROM calibration tables, and routes RF through the downconverter; tuning at or below 108 MHz automatically switches back to direct HF/FM sampling while keeping the DCM warm.
   * **Manual Mode:** Enable **DCM Power** (powers on the module and loads factory EEPROM calibration tables), then enable **Enable DCM** (routes RF through the SHF downconverter). Disable **Enable DCM** when returning below 108 MHz.
   * Adjust **DCM RF Gain** (`Preamp 2`, `Preamp 1`, `Bypass`, or `ATT 5/10/15dB`) depending on signal strength.
   * Optionally enable **DCM Gain Calibration (SW2 Level)** to align IQ/S-meter levels with ELAD FDM-SW2.

---

## External 10 MHz Reference & Built-in GNSS

* **10 MHz External Reference (`10 MHz REF IN`):** Hardware-automatic. Connecting a 10 MHz sine or square wave (e.g., from a Leo Bodnar GPSDO at `8 mA` drive strength) automatically locks the **Si5338** synthesizer and illuminates the **`EXT REF`** and **`LOCK`** front-panel LEDs.
* **Built-in u-blox GNSS (`1546:01a9`):** When an active GPS antenna is connected to the rear `GPS ANT` SMA port, the receiver locks onto GNSS satellites (`GNSS` and `LOCK` LEDs illuminated). The driver reads lock status and satellite count directly via binary **UBX (`UBX-NAV-PVT`)** / **NMEA (`$GNGGA`)** on `/dev/ttyACMx` (9600 baud), or transparently queries **`gpsd` (`127.0.0.1:2947`)** when `gpsd` / `xgps` / `chrony` holds the serial port.

---

## Uninstalling

From the `build/` directory used during installation:

```bash
sudo make uninstall
sudo ldconfig
```

This cleanly removes `libelads3.so`, `libelads3Support.so`, `elads3_cli`, `elads3.hpp`, `/usr/local/share/elads3/`, `/etc/elads3/`, and the udev rule.

---

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.

*Note: ELAD, FDM-S3, and FDM-SW2 are trademarks of ELAD S.r.l. This driver is an independent open-source project and does not include proprietary firmware binaries.*
