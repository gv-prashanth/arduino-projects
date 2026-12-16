#include <cassert>
#include <cstdio>
#include <type_traits>
#include "../FrameCanvas.h"

using RadioDisplay::FrameCanvas;
using CanvasTestMemory::state;
static_assert(!std::is_copy_constructible<FrameCanvas>::value, "A framebuffer must not duplicate ownership");
static_assert(!std::is_copy_assignable<FrameCanvas>::value, "A framebuffer must not duplicate ownership");

void checkAllocation() {
  CanvasTestMemory::reset();
  const size_t bytes = size_t(RadioDisplay::ScreenWidth) * RadioDisplay::ScreenHeight * 2;
  {
    FrameCanvas canvas(RadioDisplay::ScreenWidth, RadioDisplay::ScreenHeight);
    assert(canvas.width() == RadioDisplay::ScreenWidth && canvas.height() == RadioDisplay::ScreenHeight);
    if (RadioDisplay::LargeDisplay) {
      assert(bytes == 153600 && !canvas.getBuffer());
      assert(state().baseRequests == 0 && state().capsRequests == 0);
    } else {
      assert(bytes == 40960 && canvas.getBuffer());
      assert(state().baseRequests == 1 && state().baseBytes == bytes && state().capsRequests == 0);
    }
    assert(canvas.allocate());
    uint16_t* const buffer = canvas.getBuffer();
    assert(buffer);
    if (RadioDisplay::LargeDisplay) {
      assert(state().baseRequests == 0 && state().capsRequests == 1);
      assert(state().capsCount == 1 && state().capsSize == bytes);
      assert(state().caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
    for (size_t pixel = 0; pixel < bytes / 2; ++pixel) assert(buffer[pixel] == 0);
    buffer[0] = 0x1234; buffer[bytes / 2 - 1] = 0xabcd;
    assert(canvas.allocate() && canvas.getBuffer() == buffer);
    assert(buffer[0] == 0x1234 && buffer[bytes / 2 - 1] == 0xabcd);
    assert(state().capsRequests == (RadioDisplay::LargeDisplay ? 1U : 0U));
    assert(state().baseRequests == (RadioDisplay::LargeDisplay ? 0U : 1U));
  }
  assert(!state().capsLive && !state().baseLive);
  assert(state().baseDestructors == 1);
  assert(state().baseFrees == (RadioDisplay::LargeDisplay ? 0U : 1U));
  assert(state().capsFrees == (RadioDisplay::LargeDisplay ? 1U : 0U));
  assert(state().borrowedDestructors == (RadioDisplay::LargeDisplay ? 1U : 0U));
  assert(state().unreleasedBorrowed == 0); // Derived destructor clears its released pointer.
}
void checkFailure() {
  CanvasTestMemory::reset();
  state().failBase = true; state().failCaps = true;
  {
    FrameCanvas canvas(RadioDisplay::ScreenWidth, RadioDisplay::ScreenHeight);
    assert(!canvas.getBuffer() && !canvas.allocate());
    assert(!canvas.getBuffer() && !state().baseLive && !state().capsLive);
    if (RadioDisplay::LargeDisplay) {
      assert(state().capsRequests == 1 && state().baseRequests == 0);
      assert(state().caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      // Failure may be retried, but never spills into the internal allocator.
      state().failCaps = false;
      assert(canvas.allocate() && state().capsRequests == 2 && state().baseRequests == 0);
    } else {
      // Compact mode preserves the base library allocation/failure behavior.
      assert(state().baseRequests == 1 && state().capsRequests == 0);
      state().failBase = false;
      assert(!canvas.allocate() && state().baseRequests == 1 && state().capsRequests == 0);
    }
  }
  assert(!state().capsLive && !state().baseLive && state().unreleasedBorrowed == 0);
  assert(state().baseFrees == 0);
  assert(state().capsFrees == (RadioDisplay::LargeDisplay ? 1U : 0U));
}
void checkUnused() {
  CanvasTestMemory::reset();
  { FrameCanvas unused(RadioDisplay::ScreenWidth, RadioDisplay::ScreenHeight); }
  assert(state().capsRequests == 0 && state().capsFrees == 0);
  assert(state().baseRequests == (RadioDisplay::LargeDisplay ? 0U : 1U));
  assert(state().baseFrees == (RadioDisplay::LargeDisplay ? 0U : 1U));
  assert(state().baseDestructors == 1 && state().unreleasedBorrowed == 0);
}
void checkRawPixelOrder() {
  CanvasTestMemory::reset();
  const int width = RadioDisplay::ScreenWidth, height = RadioDisplay::ScreenHeight;
  FrameCanvas canvas(width, height);
  assert(canvas.allocate());
  assert(canvas.width() == width && canvas.height() == height);
  const bool rotated = RADIO_DISPLAY == RADIO_DISPLAY_SPI_24 && RADIO_DISPLAY_ROTATION == 180;
  canvas.drawPixel(0, 0, 0xf800);
  canvas.drawPixel(width - 1, 0, 0x07e0);
  canvas.drawPixel(0, height - 1, 0x001f);
  canvas.drawPixel(width - 1, height - 1, 0xffff);
  canvas.drawPixel(17, 11, 0xabcd);
  const uint16_t* const frame = canvas.getBuffer();
  const size_t last = size_t(width) * height - 1;
  const size_t middle = size_t(11) * width + 17;
  // Test the raw frame positions that will be streamed to the display.
  assert(frame[0] == (rotated ? 0xffff : 0xf800));
  assert(frame[width - 1] == (rotated ? 0x001f : 0x07e0));
  assert(frame[last - width + 1] == (rotated ? 0x07e0 : 0x001f));
  assert(frame[last] == (rotated ? 0xf800 : 0xffff));
  assert(frame[rotated ? last - middle : middle] == 0xabcd);
  assert(frame[rotated ? middle : last - middle] == 0);
}
int main() {
  checkAllocation(); checkFailure(); checkUnused(); checkRawPixelOrder();
  std::puts("FrameCanvas allocation, ownership and pixel order tests passed");
}
