#include <cassert>
#include <cstring>
#include <cstdio>
#include <vector>
#include "../DisplayHardware.h"

static_assert(RADIO_DISPLAY == RADIO_DISPLAY_SPI_24, "Test the shipped SPI profile without an override");
#if defined(USER_SETUP_LOADED) || defined(ILI9341_DRIVER) || defined(ST7735_DRIVER) || defined(TFT_PARALLEL_8_BIT)
#error "LovyanGFX profile must not activate a TFT_eSPI setup"
#endif

int main() {
  using namespace RadioDisplay;
  FakeHardware::reset();
  DisplayHardware display;
  auto& state = FakeHardware::state();
  assert(state.lovyanInstances == 1 && state.tftInstances == 0 && state.initCalls == 0);
  assert(state.spiHost == SPI2_HOST && state.spiMode == 0 && state.dmaChannel == SPI_DMA_CH_AUTO);
  assert(state.writeFrequency == 40000000 && state.readFrequency == 16000000);
  assert(state.spiClock == 12 && state.spiMosi == 11 && state.spiMiso == -1);
  assert(state.spiDc == 14 && state.spiCs == 10 && state.spiReset == -1);
  assert(state.nativeWidth == 240 && state.nativeHeight == 320);
  std::vector<uint16_t> frame(ScreenWidth * ScreenHeight, 0xabcd);
  frame[0] = 0xf800; frame[1] = 0x07e0; frame[2] = 0x001f;
  const auto original = frame;
  display.present(frame.data()); display.showMessage("Before", "begin");
  assert(state.bulkFrames == 0 && state.fills == 0 && state.messages == 0);
  assert(display.begin() && display.ready() && !display.error()[0]);
  assert(display.begin() && state.initCalls == 1 && state.spiCalls == 1);
  assert(state.setupCalls == 0 && state.tftInstances == 0);
  // The SPI panel stays in its known landscape mode in both configurations.
  // FrameCanvas alone rotates the pixels for the 180-degree configuration.
  assert(state.rotation == 1);
  assert(state.colorDepth == 16 && state.byteSwap && state.readBits == 0);
  display.present(frame.data()); display.present(nullptr);
  assert(state.bulkFrames == 1 && state.frameWidth == 320 && state.frameHeight == 240);
  assert(frame == original);
  const std::vector<uint8_t> rgb = {0xf8, 0x00, 0x07, 0xe0, 0x00, 0x1f};
  assert(state.firstWireBytes == rgb);
  display.showMessage("Title", "Detail");
  assert(state.messages == 2);
  assert(!std::strcmp(display.driverName(), "LovyanGFX / 2.4-inch SPI ILI9341"));

  FakeHardware::reset(); FakeHardware::state().initOK = false;
  DisplayHardware unavailable;
  assert(!unavailable.begin() && !unavailable.ready() && unavailable.error()[0]);
  unavailable.present(frame.data());
  assert(FakeHardware::state().bulkFrames == 0 && FakeHardware::state().fills == 0);
  assert(FakeHardware::state().tftInstances == 0);

  FakeHardware::reset(); FakeHardware::state().width = ScreenHeight;
  DisplayHardware dimensions;
  assert(!dimensions.begin() && !dimensions.ready() && std::strstr(dimensions.error(), "dimensions"));
  assert(FakeHardware::state().bulkFrames == 0);
  std::puts("SPI ILI9341 configuration, frame transfer and exclusivity tests passed");
}
