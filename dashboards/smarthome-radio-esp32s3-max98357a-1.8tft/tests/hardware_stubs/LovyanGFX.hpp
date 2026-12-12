#pragma once
#include "Arduino.h"
#if RADIO_DISPLAY != 3
#error "Existing display profiles must not construct the LovyanGFX SPI adapter"
#endif

constexpr int SPI2_HOST = 1, SPI_DMA_CH_AUTO = 3;
namespace lgfx {
class Bus_SPI {
 public:
  struct Config {
    int spi_host = -1, spi_mode = -1, freq_write = 0, freq_read = 0, dma_channel = -2;
    int pin_sclk = -2, pin_mosi = -2, pin_miso = -2, pin_dc = -2;
  };
  Config config() const { return config_; }
  void config(const Config& value) {
    config_ = value;
    auto& s = FakeHardware::state();
    s.spiHost = value.spi_host; s.spiMode = value.spi_mode;
    s.writeFrequency = value.freq_write; s.readFrequency = value.freq_read;
    s.dmaChannel = value.dma_channel; s.spiClock = value.pin_sclk;
    s.spiMosi = value.pin_mosi; s.spiMiso = value.pin_miso; s.spiDc = value.pin_dc;
  }
 private:
  Config config_;
};
class Panel_ILI9341 {
 public:
  struct Config { int pin_cs = -2, pin_rst = -2, panel_width = 0, panel_height = 0; };
  Config config() const { return config_; }
  void config(const Config& value) {
    config_ = value;
    auto& s = FakeHardware::state();
    s.spiCs = value.pin_cs; s.spiReset = value.pin_rst;
    s.nativeWidth = value.panel_width; s.nativeHeight = value.panel_height;
  }
  void setBus(Bus_SPI* value) { assert(value); bus_ = value; }
  bool hasBus() const { return bus_ != nullptr; }
 private:
  Config config_;
  Bus_SPI* bus_ = nullptr;
};
class LGFX_Device {
 public:
  LGFX_Device() { ++FakeHardware::state().lovyanInstances; }
  void setPanel(Panel_ILI9341* value) { assert(value && value->hasBus()); panel_ = value; }
  bool init() {
    assert(panel_);
    ++FakeHardware::state().initCalls;
    ++FakeHardware::state().spiCalls;
    return FakeHardware::state().initOK;
  }
  void setRotation(int value) { FakeHardware::state().rotation = value; }
  int width() const {
    const auto& s = FakeHardware::state();
    return s.width ? s.width : s.rotation % 2 ? s.nativeHeight : s.nativeWidth;
  }
  int height() const {
    const auto& s = FakeHardware::state();
    return s.height ? s.height : s.rotation % 2 ? s.nativeWidth : s.nativeHeight;
  }
  void setColorDepth(int value) { FakeHardware::state().colorDepth = value; }
  void setSwapBytes(bool value) { FakeHardware::state().byteSwap = value; }
  void setTextWrap(bool) {}
  void setTextFont(int) {}
  void setTextSize(int) {}
  void setTextColor(uint16_t) {}
  void setCursor(int, int) {}
  void println(const char*) { ++FakeHardware::state().messages; }
  void fillScreen(uint16_t) { ++FakeHardware::state().fills; }
  void pushImage(int, int, int width, int height, const uint16_t* buffer) {
    assert(buffer && width > 0 && height > 0);
    auto& s = FakeHardware::state();
    ++s.bulkFrames; s.frameWidth = width; s.frameHeight = height;
    s.firstWireBytes.clear();
    // Native RGB565 words need byte swapping enabled for big-endian panel data.
    for (unsigned index = 0; index < 3; ++index) {
      s.firstWireBytes.push_back(uint8_t(buffer[index] >> (s.byteSwap ? 8 : 0)));
      s.firstWireBytes.push_back(uint8_t(buffer[index] >> (s.byteSwap ? 0 : 8)));
    }
  }
 private:
  Panel_ILI9341* panel_ = nullptr;
};
} // namespace lgfx
