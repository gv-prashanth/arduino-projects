#include "../DisplayProfile.h"

#include <cassert>
#include <cstdio>

int main() {
#ifndef EXPECTED_RADIO_DISPLAY
  // The unflagged build checks the configuration actually shipped by default.
#define EXPECTED_RADIO_DISPLAY RADIO_DISPLAY_SPI_24
#endif
  assert(RADIO_DISPLAY == EXPECTED_RADIO_DISPLAY);
  const bool large = RADIO_DISPLAY != RADIO_DISPLAY_ST7735_18;
  assert(RadioDisplay::LargeDisplay == large);
  assert(RadioDisplay::ScreenWidth == (large ? 320 : 160));
  assert(RadioDisplay::ScreenHeight == (large ? 240 : 128));
  assert(RadioDisplay::FirstStationTop + RadioDisplay::VisibleStationRows *
         RadioDisplay::StationRowHeight <= RadioDisplay::FooterTop);
  assert(RadioDisplay::FooterControlTop + RadioDisplay::FooterControlHeight <=
         RadioDisplay::ScreenHeight);
  assert(RadioDisplay::SpiCs == 10 && RadioDisplay::SpiMosi == 11 && RadioDisplay::SpiClock == 12);
  assert(RadioDisplay::SpiMiso == -1 && RadioDisplay::SpiDc == 14);
  assert(RadioDisplay::SpiReset == -1 && RadioDisplay::SpiBacklight == -1);
  std::puts("Exclusive display profile and geometry tests passed");
}
