#include "elads3_internal.hpp"
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <vector>
#include <array>

namespace elads3 {

    bool Device::startStream(IQCallback callback) {
        if (!_handle) return false;
        if (_streaming.load()) return true;

        _floatCallback = nullptr;
        _callback = std::move(callback);
        libusb_clear_halt(_handle, internal::EP_IQ_IN);

        std::string targetBitstream = bitstreamPathForRate(_sampleRateHz);
        if (targetBitstream != _loadedBitstream) {
            if (uploadFpgaBitstream(targetBitstream)) {
                _loadedBitstream = targetBitstream;
                uint8_t fpgaStatus = 0;
                ctrlRead(229, 0x0000, 0, &fpgaStatus, 1);
                uint8_t statusBuf[8] = {0};
                ctrlRead(188, 0x9000, 1, statusBuf, 4);
            }
        }

        applyFrontEndState(true);

        uint8_t streamEnable = 0x02;
        ctrlWrite(188, 0x2000, 1, &streamEnable, 1);
        ctrlWriteEmpty(250, 0x0000, 0);

        _streaming.store(true);
        _streamThread = std::thread(&Device::streamLoop, this);
        return true;
    }

    bool Device::startStreamFloat(FloatIQCallback callback) {
        if (!_handle) return false;
        if (_streaming.load()) return true;

        _callback = nullptr;
        _floatCallback = std::move(callback);
        libusb_clear_halt(_handle, internal::EP_IQ_IN);

        std::string targetBitstream = bitstreamPathForRate(_sampleRateHz);
        if (targetBitstream != _loadedBitstream) {
            if (uploadFpgaBitstream(targetBitstream)) {
                _loadedBitstream = targetBitstream;
                uint8_t fpgaStatus = 0;
                ctrlRead(229, 0x0000, 0, &fpgaStatus, 1);
                uint8_t statusBuf[8] = {0};
                ctrlRead(188, 0x9000, 1, statusBuf, 4);
            }
        }

        applyFrontEndState(true);

        uint8_t streamEnable = 0x02;
        ctrlWrite(188, 0x2000, 1, &streamEnable, 1);
        ctrlWriteEmpty(250, 0x0000, 0);

        _streaming.store(true);
        _streamThread = std::thread(&Device::streamLoop, this);
        return true;
    }

    void Device::stopStream() {
        if (!_streaming.exchange(false)) return;

        uint8_t streamDisable = 0x00;
        ctrlWrite(188, 0x2000, 1, &streamDisable, 1);

        if (_streamThread.joinable()) {
            _streamThread.join();
        }
    }

    void Device::streamLoop() {
        struct TransferCtx {
            Device* dev;
            bool* firstLogged;
            bool is16Bit;
            int decimStages;
            std::vector<int32_t>* unpackBuf;
            std::vector<int32_t>* decimBufA;
            std::vector<int32_t>* decimBufB;
            std::vector<float>* floatBuf;
            std::array<internal::HalfBandDecimator2, 3>* stages;
        };

        bool firstLogged = false;
        bool is16Bit = (_sampleRateHz >= 24000000.0);
        int decimStages = internal::softwareDecimationStages(_sampleRateHz);

        std::vector<int32_t> unpackBuf(internal::USB_XFER_SIZE / sizeof(int16_t));
        std::vector<int32_t> decimBufA(internal::USB_XFER_SIZE / sizeof(int32_t));
        std::vector<int32_t> decimBufB(internal::USB_XFER_SIZE / sizeof(int32_t));
        std::vector<float> floatBuf(internal::USB_XFER_SIZE / sizeof(int16_t));
        std::array<internal::HalfBandDecimator2, 3> stages{};
        for (auto& st : stages) st.reset();

        TransferCtx tctx{this, &firstLogged, is16Bit, decimStages, &unpackBuf, &decimBufA, &decimBufB, &floatBuf, &stages};

        std::vector<libusb_transfer*> transfers(internal::NUM_USB_XFERS, nullptr);
        std::vector<std::vector<uint8_t>> buffers(internal::NUM_USB_XFERS, std::vector<uint8_t>(internal::USB_XFER_SIZE));

        auto transferCb = [](libusb_transfer* xfer) {
            auto* ctx = static_cast<TransferCtx*>(xfer->user_data);
            if (!ctx || !ctx->dev || !ctx->dev->_streaming.load()) return;

            if (xfer->status == LIBUSB_TRANSFER_COMPLETED && xfer->actual_length > 0) {
                if (!(*ctx->firstLogged)) {
                    *ctx->firstLogged = true;
                    std::cout << "[elads3] First IQ packet (" << xfer->actual_length << " bytes): ";
                    int preview = std::min(xfer->actual_length, 64);
                    for (int i = 0; i < preview; ++i) {
                        std::cout << std::hex << std::setw(2) << std::setfill('0')
                        << static_cast<int>(xfer->buffer[i]) << " ";
                    }
                    std::cout << std::dec << std::endl;
                }

                if (ctx->dev->_callback || ctx->dev->_floatCallback) {
                    int32_t* iqPtr = nullptr;
                    size_t numComplex = 0;

                    if (ctx->is16Bit) {
                        size_t numInts = static_cast<size_t>(xfer->actual_length) / sizeof(int16_t);
                        const auto* src16 = reinterpret_cast<const int16_t*>(xfer->buffer);
                        for (size_t i = 0; i < numInts; ++i) {
                            (*ctx->unpackBuf)[i] = static_cast<int32_t>(src16[i]) << 14;
                        }
                        iqPtr = ctx->unpackBuf->data();
                        numComplex = numInts / 2;
                    } else {
                        iqPtr = reinterpret_cast<int32_t*>(xfer->buffer);
                        numComplex = static_cast<size_t>(xfer->actual_length) / (2 * sizeof(int32_t));
                    }

                    for (int s = 0; s < ctx->decimStages; ++s) {
                        int32_t* dst = (s % 2 == 0) ? ctx->decimBufA->data() : ctx->decimBufB->data();
                        numComplex = (*ctx->stages)[s].process(iqPtr, numComplex, dst);
                        iqPtr = dst;
                    }

                    if (numComplex > 0) {
                        if (ctx->dev->_dcnInvertSpectrum.load(std::memory_order_relaxed)) {
                            for (size_t i = 0; i < numComplex; ++i) {
                                iqPtr[2 * i + 1] = -iqPtr[2 * i + 1];
                            }
                        }

                        const float gainScale = ctx->dev->_dcnGainScale.load(std::memory_order_relaxed);
                        const size_t totalInts = numComplex * 2;

                        if (ctx->dev->_floatCallback) {
                            const float normScale = gainScale / FULL_SCALE_DDC;
                            for (size_t i = 0; i < totalInts; ++i) {
                                (*ctx->floatBuf)[i] = static_cast<float>(iqPtr[i]) * normScale;
                            }
                            ctx->dev->_floatCallback(ctx->floatBuf->data(), numComplex);
                        } else if (ctx->dev->_callback) {
                            if (std::abs(gainScale - 1.0f) > 1e-6f) {
                                for (size_t i = 0; i < totalInts; ++i) {
                                    iqPtr[i] = static_cast<int32_t>(static_cast<float>(iqPtr[i]) * gainScale);
                                }
                            }
                            ctx->dev->_callback(iqPtr, numComplex);
                        }
                    }
                }
            }

            if (ctx->dev->_streaming.load()) {
                libusb_submit_transfer(xfer);
            }
        };

        for (size_t i = 0; i < internal::NUM_USB_XFERS; ++i) {
            transfers[i] = libusb_alloc_transfer(0);
            libusb_fill_bulk_transfer(
                transfers[i],
                _handle,
                internal::EP_IQ_IN,
                buffers[i].data(),
                                      internal::USB_XFER_SIZE,
                                      transferCb,
                                      &tctx,
                                      1000
            );
            if (libusb_submit_transfer(transfers[i]) != 0) {
                _streaming.store(false);
                break;
            }
        }

        timeval tv{0, 50000};
        while (_streaming.load()) {
            libusb_handle_events_timeout_completed(_ctx, &tv, nullptr);
        }

        for (auto* xfer : transfers) {
            if (xfer) libusb_cancel_transfer(xfer);
        }
        timeval drainTv{0, 20000};
        for (int i = 0; i < 5; ++i) {
            libusb_handle_events_timeout_completed(_ctx, &drainTv, nullptr);
        }
        for (auto* xfer : transfers) {
            if (xfer) libusb_free_transfer(xfer);
        }
    }

} // namespace elads3
