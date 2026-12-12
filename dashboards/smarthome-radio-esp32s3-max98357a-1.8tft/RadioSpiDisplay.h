#ifndef GTS_RADIO_SPI_DISPLAY_H
#define GTS_RADIO_SPI_DISPLAY_H

#include "DisplayProfile.h"

#ifndef LGFX_USE_V1
#define LGFX_USE_V1
#endif
#include <LovyanGFX.hpp>

namespace RadioDisplay {

// Hardware configuration from the working V9 SPI-display sketch. Rendering
// stays in the shared FrameCanvas; this device owns no sprite/framebuffer.
class SpiDisplay : public lgfx::LGFX_Device {
 public:
  SpiDisplay() {
    auto bus = bus_.config();
    bus.spi_host = SPI2_HOST;
    bus.spi_mode = 0;
    bus.freq_write = 40000000;
    bus.freq_read = 16000000;
    bus.dma_channel = SPI_DMA_CH_AUTO;
    bus.pin_sclk = SpiClock;
    bus.pin_mosi = SpiMosi;
    bus.pin_miso = SpiMiso;
    bus.pin_dc = SpiDc;
    bus_.config(bus);
    panel_.setBus(&bus_);

    auto panel = panel_.config();
    panel.pin_cs = SpiCs;
    panel.pin_rst = SpiReset;
    panel.panel_width = 240;
    panel.panel_height = 320;
    panel_.config(panel);

    // The proven wiring has no backlight-control pin (-1). Attaching a PWM
    // light or calling setBrightness would not control a physical output.
    setPanel(&panel_);
  }

 private:
  lgfx::Panel_ILI9341 panel_;
  lgfx::Bus_SPI bus_;
};

} // namespace RadioDisplay

#endif // GTS_RADIO_SPI_DISPLAY_H
