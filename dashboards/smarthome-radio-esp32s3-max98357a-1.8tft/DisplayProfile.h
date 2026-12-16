#ifndef GTS_RADIO_DISPLAY_PROFILE_H
#define GTS_RADIO_DISPLAY_PROFILE_H

// Arduino IDE can include both the sketch's original header and its build
// copy. A shared macro guard covers both paths; #pragma once alone does not.

// Select ONE attached display before uploading. Both 2.4-inch displays use the
// same 320x240 screens; the original ST7735 retains its compact 160x128 layout.
// A build flag such as -DRADIO_DISPLAY=1 overrides the default SPI selection.
#define RADIO_DISPLAY_TFT_SHIELD_24 1
#define RADIO_DISPLAY_ST7735_18 2
#define RADIO_DISPLAY_SPI_24 3
#ifndef RADIO_DISPLAY
#define RADIO_DISPLAY RADIO_DISPLAY_SPI_24
#endif

// Landscape orientation in degrees. Use 180 to mount the display upside down.
#ifndef RADIO_DISPLAY_ROTATION
#define RADIO_DISPLAY_ROTATION 0
#endif

#if RADIO_DISPLAY != RADIO_DISPLAY_TFT_SHIELD_24 && RADIO_DISPLAY != RADIO_DISPLAY_ST7735_18 && RADIO_DISPLAY != RADIO_DISPLAY_SPI_24
#error "Unsupported RADIO_DISPLAY: select RADIO_DISPLAY_SPI_24, RADIO_DISPLAY_TFT_SHIELD_24 or RADIO_DISPLAY_ST7735_18"
#endif
#if RADIO_DISPLAY_ROTATION != 0 && RADIO_DISPLAY_ROTATION != 180
#error "Unsupported RADIO_DISPLAY_ROTATION: use 0 or 180"
#endif

#ifdef __cplusplus
namespace RadioDisplay {
constexpr bool LargeDisplay = RADIO_DISPLAY != RADIO_DISPLAY_ST7735_18;
constexpr bool Rotate180 = RADIO_DISPLAY_ROTATION == 180;
// Keep the SPI ILI9341 in its tested panel orientation and flip its frame.
constexpr bool RotateFrame180 = RADIO_DISPLAY == RADIO_DISPLAY_SPI_24 && Rotate180;
constexpr int PanelRotation = Rotate180 && !RotateFrame180 ? 3 : 1;
// Proven SPI ILI9341 wiring from the supplied working LovyanGFX sketch.
// No reset, readback or controllable backlight pin is connected.
constexpr int SpiCs = 10, SpiMosi = 11, SpiClock = 12, SpiMiso = -1;
constexpr int SpiDc = 14, SpiReset = -1, SpiBacklight = -1;
constexpr int ScreenWidth = LargeDisplay ? 320 : 160;
constexpr int ScreenHeight = LargeDisplay ? 240 : 128;
constexpr int HeaderHeight = LargeDisplay ? 32 : 18;
constexpr int ContentLeft = LargeDisplay ? 12 : 4;
constexpr int ContentWidth = ScreenWidth - ContentLeft * 2;
constexpr int FilterTop = LargeDisplay ? 41 : 21;
constexpr int FilterFocusTop = LargeDisplay ? 36 : 19;
constexpr int FilterHeight = LargeDisplay ? 26 : 14;
constexpr int FirstStationTop = LargeDisplay ? 74 : 34;
constexpr int StationRowHeight = LargeDisplay ? 26 : 15;
constexpr int VisibleStationRows = 5;
constexpr int FooterTop = LargeDisplay ? 212 : 110;
constexpr int FooterLabelTop = LargeDisplay ? 220 : 114;
constexpr int FooterControlTop = LargeDisplay ? 216 : 112;
constexpr int FooterControlHeight = LargeDisplay ? 22 : 14;
constexpr int PlayerTitleTop = LargeDisplay ? 77 : 39;
constexpr int PlayerStatusTop = LargeDisplay ? 158 : 80;
constexpr int PlayerMessageTop = LargeDisplay ? 187 : 97;
} // namespace RadioDisplay
#endif

#endif // GTS_RADIO_DISPLAY_PROFILE_H
