#pragma once

#include "DisplayProfile.h"

// Landscape orientation in degrees. Use 180 to mount the display upside down.
#ifndef RADIO_DISPLAY_ROTATION
#define RADIO_DISPLAY_ROTATION 0
#endif

#if RADIO_DISPLAY_ROTATION != 0 && RADIO_DISPLAY_ROTATION != 180
#error "Unsupported RADIO_DISPLAY_ROTATION in DisplayRotation.h: use 0 or 180"
#endif

namespace RadioDisplay {
constexpr bool Rotate180 = RADIO_DISPLAY_ROTATION == 180;
// Keep the SPI ILI9341 in its tested panel orientation and flip its frame.
constexpr bool RotateFrame180 = RADIO_DISPLAY == RADIO_DISPLAY_SPI_24 && Rotate180;
constexpr int PanelRotation = Rotate180 && !RotateFrame180 ? 3 : 1;
} // namespace RadioDisplay
