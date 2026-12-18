# ESP32-S3 internet radio

Internet radio for an ESP32S3-N16R8-DualUSB board, a MAX98357A I²S amplifier, one of a 2.4-inch SPI ILI9341, a 2.4-inch parallel TFT shield or a 1.8-inch ST7735 TFT, and a rotary encoder with a push button.

## Select the display

Open `DisplayProfile.h` and set the selection before compiling and uploading:

```cpp
#define RADIO_DISPLAY RADIO_DISPLAY_SPI_24 // Default: 2.4-inch SPI ILI9341
// Alternatives: RADIO_DISPLAY_TFT_SHIELD_24 or RADIO_DISPLAY_ST7735_18.
```

Select **one attached display**. Each build constructs and drives only its selected display backend; the profiles are not simultaneous displays. Both 2.4-inch displays reuse the same **320 × 240 landscape** framebuffer, fonts, colors, player, five station rows, Settings, filters and Wi-Fi screens. The ST7735 retains its **160 × 128** layout and original pins. Player Click opens Stations, Player Hold opens Settings, and Hold returns through nested screens. The selection is compiled into firmware and is not stored in NVS.

| Selection | Value | Display driver | PlatformIO environment |
| --- | --- | --- | --- |
| `RADIO_DISPLAY_SPI_24` (default) | `3` | LovyanGFX, SPI ILI9341 | `esp32s3-n16r8` |
| `RADIO_DISPLAY_TFT_SHIELD_24` | `1` | TFT_eSPI, parallel ILI9341 | `esp32s3-n16r8-parallel` |
| `RADIO_DISPLAY_ST7735_18` | `2` | TFT_eSPI, SPI ST7735 black tab | `esp32s3-n16r8-st7735` |

For **PlatformIO**, select the matching environment in the table; changing the header alone does not change an environment's library dependencies. For example, `pio run -e esp32s3-n16r8-parallel` validates the existing shield without editing the default. The existing numeric selections `1` and `2` retain their meaning. The project selects the matching library per environment; **Arduino IDE** discovers the selected backend from the header selection. For TFT_eSPI profiles, `build_opt.h` supplies the driver and pins consistently to sketch and library compilation. LovyanGFX uses the explicit project-local configuration in `RadioSpiDisplay.h`.

Set the following directive in `DisplayRotation.h` for the opposite landscape orientation, then rebuild and upload. Use `0` for the default orientation. The rotation setting is used by the sketch, so changing it lets Arduino reuse the display library, audio library and core objects from the last build.

```cpp
#define RADIO_DISPLAY_ROTATION 180
```

The SPI ILI9341 flips the rendered frame while keeping its original panel orientation. The other profiles rotate the panel, and parallel-shield touch follows the screen using its existing calibration. PlatformIO also accepts `-DRADIO_DISPLAY_ROTATION=180`. In Serial Monitor at 115200 baud, send `?` to check the compiled display and angle in the `display:` line.

## Hardware and wiring

The supplied PlatformIO environment targets **16 MB Quad SPI flash and 8 MB Octal SPI PSRAM** (`qio_opi`), with a 240 MHz CPU. This matches an N16R8 board; an N16R8V/WROOM-2 module with Octal SPI flash needs different flash settings.

| Peripheral signal | ESP32-S3 GPIO |
| --- | --- |
| MAX98357A LRC/LRCLK | 4 |
| MAX98357A BCLK | 5 |
| MAX98357A DIN | 6 |
| Encoder CLK/A | 1 |
| Encoder DT/B | 2 |
| Encoder push button | 42 |

**2.4-inch SPI ILI9341 (default):**

| Display signal | ESP32-S3 GPIO |
| --- | --- |
| CS | 10 |
| MOSI / SDA | 11 |
| SCLK / SCK | 12 |
| DC | 14 |
| MISO | Not connected (`-1`) |
| Reset | Not controlled (`-1`) |
| Backlight | Not controlled (`-1`) |

This profile follows the working display portion of the supplied V9 sketch: LovyanGFX v1, `Panel_ILI9341`, SPI2, mode 0, 40 MHz writes and 16 MHz reads. The existing native RGB565 PSRAM framebuffer is transferred directly; no second sprite or framebuffer is allocated. Its SPI input byte order is set for that framebuffer. The reference does not configure touch, so this profile uses the existing knob interaction and does not initialize a touch reader or calibration overlay.

**Amplifier and encoder wiring stays exactly as shown above for all three profiles.** The example's different I2S/encoder/SD pins, SD player, station list, credentials and UI are not imported. Only its display hardware and library configuration are used.

**2.4-inch parallel TFT shield:**

| Shield signal | ESP32-S3 GPIO |
| --- | --- |
| D0 | 8 |
| D1 | 18 |
| D2 | 14 |
| D3 | 13 |
| D4 | 12 |
| D5 | 11 |
| D6 | 10 |
| D7 | 9 |
| RST | 17 |
| CS | 16 |
| RS / DC | 15 |
| WR | 7 |
| RD | 21 |
| SD CS | 38 |
| SD D1 / MOSI | 39 |
| SD D0 / MISO | 40 |
| SD SCK | 41 |

The SD wiring is recorded for the shield; radio playback still uses internet streams and does not mount or read an SD card. The shield has a four-wire resistive panel sharing LCD connections. The rotary encoder and button work with either display.

### Touch input on the 2.4-inch parallel shield

The parallel-shield reader uses the **shared-pin four-wire resistive panel** verified by the working Arduino Uno keypad sketch (`MCUFRIEND_kbv` + `TouchScreen.h`). TFT_eSPI remains the driver for the parallel ILI9341 display; neither of those Uno libraries is needed in the radio firmware. There are no additional touch wires or a separate touch chip-select to connect for this shield.

The sketch's Uno electrode definitions translate through the existing LCD wiring as follows:

| Electrode | Working Uno pin | Shared LCD signal | ESP32-S3 GPIO |
| --- | --- | --- | --- |
| XP | D8 | LCD_D0 | 8 |
| XM | A2 | LCD_RS / DC | 15 |
| YP | A3 | LCD_CS | 16 |
| YM | D9 | LCD_D1 | 18 |

These are the defaults in `TouchConfig.h`. The earlier D6/D7/WR electrode mapping belonged to a different shield layout and explains why it could not advance calibration on this shield. An XPT2046 SPI reader also cannot read this directly connected panel. The supplied working touch sketch establishes the electrode mapping; no automatic pin scan is needed.

Touch and display transfers run in the same UI task. The reader samples **YP/GPIO16 and XM/GPIO15**, exactly as `TouchScreen.h` does in the working Uno sketch. It does not substitute the opposite LCD-data endpoints: GPIO8/18 stay out of analog mode. This avoids assuming the shield's buffered data connections can also be used as ADC inputs.

Because LCD CS is an electrode and WR is not, **WR and RD stay high throughout touch sampling**, keeping the LCD read/write strobes inactive while CS/DC and the electrode voltages change. Every sample restores shared GPIO directions and the digital mux before TFT_eSPI draws again, including ADC errors; the reader never rewrites the unshared LCD reset pin. The ESP32-S3 oneshot ADC driver provides median-filtered readings on ADC2 for GPIO15/16. ADC2 shares hardware with Wi-Fi, so a timeout cancels the contact and retries on a later poll without stopping Wi-Fi or turning an invalid reading into a tap.

On the first boot, press each of the **five calibration crosses**, hold briefly, then lift your finger. The fourth corner and centre validate the fit before touch can activate controls. Calibration is saved separately from station, volume and Wi-Fi settings. A new reader/pin signature invalidates previous calibration. The Uno sketch's 10-bit calibration constants are not copied to the ESP32's 12-bit readings. Hold the knob to skip setup and continue using the encoder; a skipped, uncalibrated panel does not issue taps. Send **`t`** at **115200 baud** to calibrate again. Cancelling recalibration retains the previous valid calibration. Send **`?`** for the configured GPIOs, touch readiness, read-error count and storage status.

| Screen | Touch action |
| --- | --- |
| Player | Tap the existing Stations or Settings footer |
| Stations | Tap a visible station to play; swipe vertically to move through the current page; tap Prev/Next for another page |
| Filters | Tap the filter bar; use its arrows to select a field/value; tap the centre or Set to accept; Back cancels a draft |
| Settings | Tap Wi-Fi setup, Retry audio, Mute/Unmute, or Back |
| Loading / failed directory | Back remains available; failed requests also offer Retry and Filters |

Volume remains on the knob. Its Click, Hold and rotation actions retain the existing workflow. Taps activate once on release; holding a finger does not repeat an action. Finger movement within the same button, text action or station row stays eligible for a tap rather than being restricted to an eight-pixel circle. Leaving the original control cancels the tap even if the finger returns; dragging never selects a neighbouring action. Station-list vertical swipes still scroll. Changing pages, a directory response, using the knob, or an invalid hardware read also cancels the contact. Calibration is a temporary overlay: audio/network service continues, and calibration touches do not reach the underlying screen.

`TouchConfig.h` contains the enable switch, backend selection and four electrode GPIO definitions. Set `RADIO_TOUCH_ENABLED` to `0` to use only the knob. The SPI ILI9341 and ST7735 profiles disable touch and initialize neither touch ADC nor touch SPI hardware. The ILI9341 display setting remains the one already proven on this hardware.

For a different board with a physically identified **XPT2046**, select `RADIO_TOUCH_BACKEND=RADIO_TOUCH_XPT2046` and explicitly configure `RADIO_TOUCH_XPT2046_CS`, `RADIO_TOUCH_SPI_SCLK`, `RADIO_TOUCH_SPI_MOSI` and `RADIO_TOUCH_SPI_MISO`. Its default pins remain `-1`; unconfigured SPI does not open calibration. IRQ is optional. This alternative is not used by the photographed shield or working Uno sketch.

**1.8-inch ST7735 SPI display:**

| Display signal | ESP32-S3 GPIO |
| --- | --- |
| CS | 10 |
| MOSI / SDA | 11 |
| SCK / SCL | 12 |
| DC / A0 | 13 |
| RESET | 14 |

The ST7735 profile uses the ESP32-S3's SPI3 host with MISO disabled.

Use a common ground. Encoder inputs use internal pull-ups and the button closes to ground. The ST7735 uses the original black-tab initialization. Match power and backlight wiring to the actual breakout modules. GPIO 19/20 remain available for native USB. OPI PSRAM must be enabled: either 2.4-inch display's RGB565 framebuffer occupies 153,600 bytes in PSRAM so that display storage does not consume the audio/network tasks' internal heap.

The encoder defaults to four quadrature transitions per detent, 25 ms button debounce, and a 700 ms long press. To match a different encoder, append `-DRADIO_INPUT_TICKS_PER_DETENT=2` (or `1`) to the existing `build_flags`. Append `-DRADIO_INPUT_REVERSE=1` if rotation runs in the opposite direction.

## Reproducible build

`platformio.ini` pins the build dependencies:

| Component | Version |
| --- | --- |
| PlatformIO Core | 6.1.18 (installation command below) |
| pioarduino Espressif platform release | 51.03.07 |
| Arduino-ESP32 | 3.0.7 |
| ESP-IDF libraries | 5.1.4, commit `632e0c2a9f` |
| ESP32-audioI2S | tag 3.0.12, commit `928c420d49fce2a09fa91f490b9fcabed6447c67` |
| ArduinoJson | 6.21.6 |
| Adafruit GFX | 1.12.6 |
| Adafruit BusIO | 1.17.4 |
| LovyanGFX (SPI ILI9341) | 1.3.1 |
| TFT_eSPI (parallel ILI9341 / ST7735) | 2.5.43 |
| SD | Arduino-ESP32's bundled 3.0.7 |

The audio library is pinned by Git commit because its release's package manifest reports an older version. This remains the default reproducible build; the callback adapter also supports the ESP32-audioI2S **4.0.0 and 4.0.1** APIs used by Arduino IDE installations. The platform release's manifest identifies itself as `51.3.6`, but downloads Arduino-ESP32 **3.0.7**; the release URL is intentional.

The explicit SD dependency selects the pinned framework's ESP32 filesystem API.

`default_16MB.csv` uses two application slots of **6,553,600 bytes each** within the 16 MB flash chip. The build checks firmware against the application slot size, rather than treating all physical flash as application space. The preliminary board label still names the generic N8 board; the environment overrides its flash and PSRAM configuration.

`scripts/patch_audioi2s.py` applies a small reviewed fix before compilation: the upstream `connecttohost()` and `httpPrint()` copy the encoded URL allocation length from the shorter unencoded path, reading past its terminating byte. The patch copies only `strlen(path) + 1`. It accepts only the exact pinned `Audio.cpp` SHA256 `ffde34db30d3fbae7a9ac45b8b9fb94d6b89cdd06192a811cd3e57138cd2afbf` or the exact already-patched SHA256 `b41dfb979766f101f39779b009c7d89248ba10cfb6a4bf5d15ac48888d0a5931`. Unexpected source changes stop the build. Reinstalling dependencies reapplies the same patch automatically; the upstream repository and system libraries are not modified.

Run from this directory:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --index-url https://pypi.org/simple platformio==6.1.18
pio run
# Alternative attached displays:
pio run -e esp32s3-n16r8-parallel
pio run -e esp32s3-n16r8-st7735
```

This downloads the pinned toolchain on the first run. It does not upload firmware. To upload deliberately and inspect logs:

```sh
pio run --target upload --upload-port YOUR_SERIAL_PORT
pio device monitor --port YOUR_SERIAL_PORT --baud 115200
```

The supplied PlatformIO build enables native USB CDC for `Serial`; use the board's native USB connector for its logs. The separate USB-to-UART connector can also upload, but it will not receive `Serial` output with these build flags. Select the appropriate port explicitly when both connectors are attached. If the native USB application port is unavailable, use the board's BOOT/RESET procedure to enter the ROM downloader.

Build outputs are in `.pio/build/esp32s3-n16r8/`: `firmware.bin` is the application image, `firmware.elf` contains debug symbols, and `bootloader.bin`/`partitions.bin` describe the boot and partition setup. `firmware.bin` is not a merged whole-flash image. The PlatformIO upload command supplies the other images and their correct offsets automatically.

## Arduino IDE build and serial monitor

Keep the `.ino`, headers, `build_opt.h`, `AudioCallbacks.cpp`, `HlsStreamResolver.cpp`, and the bundled `fonts/` directory together in the sketch folder. The listening screen's bitmap fonts require no additional library installation.

Install **LovyanGFX 1.3.1** by **lovyan03** for the new SPI ILI9341 profile. Keep **TFT_eSPI 2.5.43** by **Bodmer** installed for the parallel shield and ST7735 alternatives. **Adafruit GFX** still supplies the single offscreen framebuffer and bundled-font structures for all profiles, along with the existing radio dependencies. Select `RADIO_DISPLAY` in `DisplayProfile.h` before uploading.

ESP32 Arduino core 3.x applies the bundled `build_opt.h` to the sketch and library source files. It includes `RadioTftSetup.h`, keeping TFT_eSPI's driver, interface, and pin definitions consistent for its two profiles. For the LovyanGFX SPI profile, that header selects no TFT_eSPI driver and the explicit `RadioSpiDisplay.h` configuration is used instead. Keep both files in the sketch directory when opening it in Arduino IDE. PlatformIO applies the same project setup through its build flags.

Keep the sketch in one folder and save `DisplayProfile.h` and `DisplayRotation.h` before a normal **Upload**. A profile change can select a different display library. If the IDE is still showing the old sketch on Arduino IDE 2.3.9, update to 2.3.10 or later for the [Arduino sketch cache fix](https://github.com/arduino/arduino-cli/issues/3202). Shift-click Verify forces a clean rebuild and is useful when diagnosing a stale cache.

For a standard N16R8 board, use these Arduino IDE Tools settings:

| Setting | Value |
| --- | --- |
| Board | ESP32S3 Dev Module |
| CPU frequency | 240 MHz |
| Flash size | 16 MB (128 Mb) |
| Flash mode | QIO 80 MHz |
| PSRAM | OPI PSRAM |
| Partition scheme | 16M Flash (3MB APP/9.9MB FATFS), or another scheme with an application slot large enough for the compiled image |
| USB Mode | Hardware CDC and JTAG |
| USB CDC On Boot | Enabled |
| Upload Mode | UART0 / Hardware CDC |
| Erase All Flash Before Sketch Upload | Disabled to retain saved Wi-Fi and radio settings |
| Port | Native Espressif USB Serial/JTAG port |
| Serial Monitor speed | 115200 |

These settings select native USB logs; the route in an existing Arduino IDE build depends on its settings when last compiled. Connect a data-capable cable to the native **USB/OTG** connector. Open Serial Monitor on its Espressif port, then press **RESET** with **BOOT** released. Send **`?`** to print uptime, heap/PSRAM, Wi-Fi/playback state, the compiled serial route, and the detected audio callback API without restarting playback. The radio starts without waiting for a monitor, so the startup banner can be missed when the monitor opens later.

To use the separate **UART** connector for application logs, set **USB CDC On Boot → Disabled** and compile/upload again; `Serial` then uses UART0. Changing IDE settings does not change an already flashed PlatformIO binary. Connector labels and positions vary between DualUSB boards; identify the native ESP32 port separately from the CH340/CP210x-style UART bridge. See [Espressif's USB CDC setup](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html).

## Wi-Fi credentials

Wi-Fi can be configured on the device. An optional compile-time configuration is also supported: copy `secrets.example.h` to `secrets.h` and fill in `WIFI_SSID` and `WIFI_PASSWORD`. `secrets.h` is ignored by Git; the example contains placeholders only.

Without saved or compile-time credentials, the display shows a `GTS-Radio-XXXX` setup network, its randomly generated key, and its local setup address. Join that network from a phone or computer and open **the displayed address using HTTP**. Enter a 2.4 GHz network name and password, then select **Save and connect**. An empty password selects an open network; secured networks accept 8–63 characters or a 64-digit hexadecimal key.

A connection attempt has a 20-second deadline. Failed attempts leave setup available and retry with backoff; the setup AP closes 20 seconds after a successful submitted connection. From the player, **Hold → Settings → Wi-Fi setup** to change networks later. Saved credentials take precedence over the optional compiled defaults.

## Controls and playback

| Screen | Turn | Short press | Hold for 700 ms |
| --- | --- | --- | --- |
| Player | Change volume; an actual volume change also unmutes | Open Stations | Open Settings |
| Settings | Select a setting | Open Wi-Fi setup, retry audio, or mute/unmute | Return to player |
| Stations | Focus Filters, a station, or an enabled page button | Edit filters, play a station, or change page | Return to player |
| Inline filter fields | Select Source/Location/Genre/Codec/Bitrate | Edit the selected field | Return to station browsing |
| Inline filter value | Preview a value without searching | Set the value and load matching stations immediately | Cancel the unconfirmed value; return to fields |
| Loading or failed station request | No action during loading; choose Filters/Retry after failure | Retry or edit filters after failure | Cancel and return to the request's origin |
| Wi-Fi setup | — | — | Return to Settings |

The player has two direct entry points: **Click → Stations** and **Hold → Settings**. Settings contains only **Wi-Fi setup, Retry audio, and Mute/Unmute audio**. Stations and filters are not duplicated there. A long press fires once while held; releasing it does not also produce a short press. Stations, Settings, and filter editing remain open until an explicit action; there is no inactivity timeout that returns them to the player.

The Stations screen shows a selectable filter strip, up to **five station names at once**, and compact **Prev/Next** buttons at the bottom. Pages contain up to 20 stations. The number of visible rows is smaller only when fewer stations match. All three main screens have **GTS RADIO** at the top left and **Vol** at the top right. A compact header caption shows the page (`p2`, or `p2/14` when the total is known), filter-edit context, or Settings. Akashvani can report exact filtered page totals because its complete catalog is available; Radio Browser does not report an invented total. Unavailable page buttons are dimmed and skipped by encoder focus. There is no Refresh entry on the Stations screen.

Opening Stations from the player highlights the station after the currently selected station when it is on the current results page. At the page boundary, the next page loads automatically and its first station is highlighted. **Nothing retunes until the next Click.** At the final result, the current station remains focused. If the selected station is absent from the current source/filter/page, the first available station is focused. Matching uses the provider and station identity, so a name or URL shared by another provider does not advance the wrong list. Ordinary paging and a newly accepted filter start at the first result.

Turn left from the first station to focus the filter strip, then Click to choose a field. **Source** offers **Radio Browser** and **Akashvani**. Akashvani exposes Source and Location; Radio Browser also exposes Genre, Codec, and Max bitrate. Click a field, turn to preview a value, and Click **Set** to apply it immediately. There is no separate Apply button. Selecting an unchanged value closes the editor without an unnecessary search. Radio Browser choices remain remembered while Akashvani is selected. Station names stay visible but inactive while editing, and page buttons are disabled until editing ends.

**Location** means country for Radio Browser and the official state/group for Akashvani, including **All locations** and **NATIONAL**. To find Raagam, open **Stations → Filters → Source**, choose **Akashvani**, and Click Set. Then set **Location → NATIONAL** through the same strip and select Raagam. Every Akashvani name and stream URL comes dynamically from the [official live player](https://akashvani.gov.in/radio/live.php); its numeric channel ID identifies the station across URL changes. Official ordering and distinct channel IDs are retained even when URLs are shared. No manually configured station list is injected.

Akashvani publishes no genre, codec or bitrate fields in its catalog, so those restrictions do not apply to it. The current streams use HLS; codec/bitrate appear after the audio decoder identifies them. Some official URLs can be unavailable, and Waves streams may carry video alongside audio. These entries remain visible and use the normal bounded playback retry/fallback behavior. The listing itself does not certify stream availability.

Changing a filter searches without retuning the current station. Starting a request **clears the displayed list and old counts immediately**, then shows an indeterminate spinner with the requested source, filters, and page. The previous accepted list remains private rollback data. Clicks begun during loading cannot select an old station or play one after the response arrives. Holding Back cancels that request and restores its originating player, station page, or unconfirmed value picker; late responses and retries cannot commit it afterward. Playback, volume, and Wi-Fi state are never rolled back with the catalog.

The new filter/list becomes active only after a valid response. A successful empty response commits the new filters and shows no matches; Back then returns normally instead of undoing them. Radio Browser can return a page with no supported rows while still advertising another page; **Next** remains available in that case. A failed request keeps old rows hidden and offers **Retry**, **Filters**, and Hold Back. Switching Source preserves current audio and commits the new source/list together only after success. Radio Browser defaults to all supported codecs without a bitrate cap; its fields offer AAC/MP3 and 64–320 kbps caps.

The player shows the actual station's source/location below the branded header, followed by a larger fitted station name and one codec/status row. The displayed location and audio format belong to that station, independently of the current browse filters. A green play icon indicates confirmed decoded audio; mute and zero volume use a yellow indicator and keep **Vol** visible. Connecting, buffering, retries, failure, and Wi-Fi loss have their own icons and messages rather than showing a stale play icon or codec as confirmation. A separate message row is used for a useful programme title, warning, or recovery detail; healthy playback does not repeat static “Playing” or “Decoded audio ready” text. The footer remains fixed at **Click Stations / Hold Settings**, with no volume hint or footer scrolling. Settings and Stations use Hold Back to return through their respective branches.

A working station is restored directly after Wi-Fi connects while directory refresh runs separately. Failed streams receive bounded retries and can fall back to the previous confirmed station; **Settings → Retry audio** starts another attempt. Up to eight stations from the last successful first page are cached for startup browsing, with the source and exact filters recorded. There is one persistent cache slot, replaced by a successful first-page result from either source. Cached startup lists are explicitly partial; entering them online loads a complete first page before normal pagination. The complete Akashvani catalog lives in PSRAM for the session; paging and Location changes reuse it, including offline when that snapshot is available. First use after boot and Wi-Fi reconnection download a fresh official catalog. A failed refresh preserves the previous valid list and session snapshot. After restart, the full catalog needs to download again; cached browsing does not make internet audio available offline.

On upgrade, the former injected entries with IDs `curated-air-0` and `curated-air-1` are removed from the restored station list and saved startup selection. Other settings and directory stations are preserved; AIR stations returned normally by Radio Browser remain available. The 831-byte version-3 record in `state_v4` migrates the earlier 767-byte `state_v3` and 701-byte `state_v2` records, preserving settings and the last working station while adding that station's location metadata. Earlier records have no location field, so the player falls back to the saved station's own country code until fresh catalog data supplies its location. The 6,080-byte `cache_v4` can restore valid earlier `cache_v3` records; obsolete cache blobs are retired before new writes to preserve space in the 20 KiB NVS partition. Cache writes are nonfatal and identical blobs are not rewritten.

Volume defaults to 10 on a fresh device, with a 0–21 range. Mute preserves the desired listening volume across restarts. A station becomes the saved working station after four seconds continuously in the Playing state; this exceeds the three-second audio freshness window so a single decoded frame cannot replace the previous working station. Settings save after a further 1.5 seconds of inactivity, so allow about six seconds after a station starts before removing power. Old-format settings are migrated when possible; the original firmware never saved pre-mute volume, so that lost value cannot be recovered.

UTF-8 is decoded before fitting text, but the display fonts cover printable ASCII: common Latin letters are transliterated and other unsupported characters use `?`. All main screens use bundled proportional RadioSans fonts, with compact header/footer captions and larger station/setting rows. Long player names use a fitted two-line title; useful overflowing messages can scroll after an initial pause. Font sources, licensing, and reproduction instructions are in [`fonts/README.md`](fonts/README.md).

## Source structure

| File | Responsibility |
| --- | --- |
| `smarthome-radio-esp32s3-max98357a-1.8tft.ino` | Arduino entry points |
| `RadioApp.h` | UI, navigation, worker coordination, deferred settings saves |
| `DisplayProfile.h` | Compile-time display selection and native screen geometry |
| `DisplayHardware.h`, `RadioSpiDisplay.h` | Exclusive display initialization and RGB565 framebuffer transfer; SPI ILI9341 bus/panel configuration |
| `RadioTftSetup.h` | Project-local TFT_eSPI driver and pin configuration |
| `TouchConfig.h`, `TouchHardware.h`, `TouchResistive.h`, `TouchXpt2046.h` | Verified shared-electrode touch setup, bounded ADC sampling and optional explicit SPI backend |
| `TouchCalibration.h`, `TouchSession.h`, `TouchStorage.h` | Validated five-point calibration, contact state and independent NVS storage |
| `TouchInteraction.h` | Debounced tap/swipe events shared with the existing navigation actions |
| `FrameCanvas.h` | Native RGB565 framebuffer with PSRAM allocation for the shield |
| `NavigationState.h` | Hardware-independent screen/focus rules and request origins |
| `RadioChrome.h` | Shared branded header, footer, icons, and display typography |
| `ListeningScreen.h` / `ListeningUi.h` | Listening layout, message priority, and visible warning lifetimes |
| `ProportionalText.h` / `RadioFonts.h` / `fonts/` | Clipped proportional text, overflow scrolling, and bundled bitmap fonts |
| `AudioService.h` | One task owns public Audio calls; callbacks pass copied metadata/frame signals |
| `AudioState.h` | Hardware-independent playback snapshot shared by audio and display |
| `AudioCallbacks.h` / `AudioCallbacks.cpp` | Callback bridge declarations and separately compiled strong PCM/legacy metadata hooks |
| `HlsStreamResolver.h` / `HlsStreamResolver.cpp` / `HlsRedirect.h` | Resolve HLS HTTP redirects before connection while retaining official station identity |
| `CatalogService.h` / `CatalogTypes.h` | Catalog worker dispatch, provider-neutral requests/results and ownership |
| `RadioBrowserProvider.h` | Radio Browser HTTPS searches, codec validation and mirror failover |
| `AkashvaniProvider.h` / `AkashvaniPage.h` | PSRAM snapshot refresh, official locations and local pagination |
| `AkashvaniCatalog.h` | Bounded hardware-independent HTML/JavaScript data extraction without executing scripts |
| `CatalogTransport.h` | Shared verified HTTPS configuration and network clock |
| `CatalogState.h` | Hardware-independent catalog request generations, transaction state, timeout, and retry scheduling |
| `NetworkJsonReader.h` | Buffered JSON transport with idle/total deadlines, byte limits, and tolerance for gaps between TLS packets |
| `SettingsService.h` | NVS worker, checked records, legacy migration, first-page cache |
| `SettingsRestore.h` | Hardware-independent saved-state/cache decoding and cleanup of retired injected station IDs |
| `WifiPortal.h` | Wi-Fi attempts/retries and the local setup form |
| `RotaryInput.h` | Polled quadrature/button state machine and bounded input queue |
| `RadioModel.h` | Hardware-independent state, validation, identity, and persistence encoding |
| `RadioConfig.h` | Pin map, timing, available filters |

Directory requests, stream connections, and NVS writes execute outside the UI loop. Public Audio operations stay in the audio-owner task; the library's own decoder/output task is separate. Directory HTTPS waits for a usable SNTP clock and uses the pinned ESP32 core's certificate bundle.

Directory JSON uses a custom buffered reader instead of `deserializeJson(http.getStream())`. In the pinned ESP32 core, the secure client's inherited `readBytes()` can return early when the next TLS packet is temporarily unavailable, producing `IncompleteInput` on a valid response. The custom reader waits and yields across those gaps, with a five-second inactivity timeout, a 15-second body deadline, and a 128 KiB body limit. It verifies the complete HTTP body and allows only whitespace after the JSON array before committing results. Failures include the received byte count on the display; USB serial logs also show the server, expected Content-Length, JSON error, and transport failure reason. HTTP/1.0 requests avoid raw chunked framing.

Akashvani uses the same TLS-gap-tolerant transport with a **45-second body deadline**, a **1 MiB HTML limit**, and bounded extraction of at most **512 stations / 64 locations**. HTTP/1.0 permits connection-delimited responses without Content-Length; unexpected chunked framing is rejected. HTML and the complete replacement catalog are explicitly allocated in PSRAM. The parser joins HTML locations to active JavaScript player fields by channel ID, handles comments/escapes/entities, and validates complete documents and ID coverage before replacing the session snapshot. Downloaded JavaScript is never evaluated. Superseded downloads stop cooperatively during transport reads, and the UI starts the execution deadline when the worker takes the latest request. A refreshed catalog that has shrunk clamps its page to the new last page. Website format changes produce an error and keep the previous valid results; serial logs report catalog counts and free heap/PSRAM after successful refreshes. OPI PSRAM must be enabled for this source.

## Library contracts

The pinned [ESP32-audioI2S header](https://github.com/schreibfaul1/ESP32-audioI2S/blob/928c420d49fce2a09fa91f490b9fcabed6447c67/src/Audio.h) supplies legacy global metadata callbacks. Newer APIs, including 4.0.0, require registration through `Audio::audio_info_callback`; the adapter detects that member and routes its title, bitrate, and information events. Legacy `audio_bitrate` reports bits per second, which the application converts to kbps.

ESP32-audioI2S 3.0.12 uses a five-argument PCM hook with `int16_t*` samples. The [4.0.0 header](https://github.com/schreibfaul1/ESP32-audioI2S/blob/4.0.0/src/Audio.h) uses `audio_process_i2s(int32_t*, int16_t, bool*)`; the adapter supplies both forms plus the intermediate three-argument variants. Unsupported signatures fail at compile time. Without the matching hook, audible playback can remain unconfirmed and trigger buffering/retries.

Keep the hook definitions in the separate `AudioCallbacks.cpp` translation unit, which deliberately excludes `Audio.h`. That library header declares weak callbacks, and 4.0.0 also supplies a weak default implementation. Inheriting a weak declaration in the application's definition can leave the library's no-op hook selected at link time. The separate strong definitions override it reliably.

HLS URLs are probed in the audio-owner task before each connection attempt. The probe follows at most three HTTP redirects using bounded requests and the system CA bundle for HTTPS, then passes the final URL to audioI2S. This works around audioI2S 4.0.0 retaining the initial playlist URL as the base for relative segment paths after an HTTP redirect. Official Akashvani Waves URLs redirect to CloudFront; using the original Waves directory for a `.ts` segment can return another playlist instead of audio. Resolving the current CDN address first preserves the correct base. The catalog, saved station, and playback identity retain the original official URL; retries resolve it again rather than storing a temporary CDN address. Redirect failures use the existing bounded retry/fallback behavior, and the first-PCM timeout begins after resolution and connection acceptance. The probe runs outside the display/input loop and does not download playlist or segment bodies.

The codec label such as `AAC` identifies the library's selected decoder; it does not establish that audio has decoded. `connecttohost()` and `isRunning()` can report a successful TCP connection before valid audio has been decoded. The application uses the PCM callback to establish that decoded samples are ready. The callback runs before the driver's I²S write, so this does not prove that the amplifier, speaker, or wiring produced sound.

The library starts its own decoder/output task. Callbacks may run from that task, so they must copy metadata or signal flags without drawing, writing preferences, or calling public Audio methods. Every supported `audio_process_i2s` hook sets `*continueI2S = true` to allow audio output; only positive sample counts confirm decoded audio.

The pinned audio library disables certificate verification internally for HTTPS audio streams and has no public CA setter. Directory HTTPS verification is configured independently by the application. Provider streams can also use plain HTTP. Updating stream TLS verification requires a compatible library change; this firmware does not claim authenticated audio delivery.

## Investigating audio gaps

The radio disables Wi-Fi modem sleep after each station/AP mode change to reduce receive latency during continuous streaming. This increases average power use. Connection, setup, and reconnect behavior stay the same; a failure to apply the setting is logged. Serial diagnostics query the actual driver power-save mode rather than assuming the request succeeded.

At **115200 baud**, send **`?`** after hearing a gap. The report includes Wi-Fi RSSI and modem-sleep mode, input-buffer fill/capacity/minimum, sample rate/channels, largest observed PCM/pump gaps, and counts of library `slow stream` / `Stream lost` events. Minimum fill starts after real PCM begins, so an expected empty startup buffer does not poison that measurement. Peaks reset when selecting a station and survive automatic retries. Only the audio-owner task queries the Audio library; telemetry changes do not trigger full-screen redraws.

Without the optional reserve patch below, the display can remain Playing through a short audible dropout: it switches to Buffering after three seconds without PCM. With the patch, an intentional reserve refill also shows Buffering immediately. At 128 kbps, a stream consumes about 16,000 compressed bytes/second; at 256 kbps, about 32,000. The bitrate shown by a directory entry is not a guarantee of the live stream's format.

In audioI2S **4.0.0 and 4.0.1**, the input buffer already has 655,350 bytes of main capacity. Direct MP3 starts just above an 18,000-byte decode floor and stops decoding below that same floor. Allocated capacity therefore does not imply a filled jitter reserve. Increasing the allocation alone cannot fix slow or bursty delivery. For example, Different Drumz supplies 192 kbps MP3 (24,000 bytes/second); a fill of 18,746 bytes leaves only 31 ms above that floor. Near-floor readings alongside a 247 ms maximum PCM gap are consistent with repeated starvation, even with strong Wi-Fi.

### MP3 startup and refill reserve (Arduino IDE / audioI2S 4.0.0 or 4.0.1)

The repository includes an optional, exact-version library patch. Live direct MP3 streams build approximately two seconds of compressed audio **above** the decode floor before starting; after depletion they refill that reserve before decoding continues. The network pump keeps running and queued PCM can drain. The patch preserves decoder state and does not mute, discard audio, or reconnect to refill. A 192 kbps stream targets about **66,000 bytes** including the 18,000-byte floor. AAC, HLS, TTS, finite files and terminated streams bypass this reserve gate.

The reserve follows compressed bitrate, with a 32 KiB fallback when unknown, an 8 KiB minimum, a 128 KiB maximum, and a buffer-capacity limit. Added waiting is capped at two seconds once the decode floor is reached; startup may therefore take a little longer. The patched application allows at most 17 seconds for first PCM rather than 15, and retains its 12-second stalled-audio watchdog. Buffering is reported while the gate waits; `?` also reports whether the patch is enabled, its target and refill count. Updating the sketch alone leaves this feature **unavailable** until the installed library is patched.

Close Arduino IDE, then run this from this project's directory in Windows PowerShell (the command uses the supplied library path):

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\patch_audioi2s_v4.ps1 -LibraryPath "C:\Users\rajag\Documents\Arduino\libraries\ESP32-audioI2S-master"
```

The installer selects the exact reviewed patch using `library.properties`, then checks **both** source hashes before writing. Supported upstream revisions are:

| Version | Reviewed upstream commit |
| --- | --- |
| 4.0.0 | [490ff729eca344f06581f3e9bda9cfba948fd5a1](https://github.com/schreibfaul1/ESP32-audioI2S/commit/490ff729eca344f06581f3e9bda9cfba948fd5a1) |
| 4.0.1 | [5bf339285bf681d8be2cc84a5f7529a12f2f7514](https://github.com/schreibfaul1/ESP32-audioI2S/commit/5bf339285bf681d8be2cc84a5f7529a12f2f7514) |

The original files are saved as `src/Audio.h.gts-radio-original` and `src/Audio.cpp.gts-radio-original`. Unknown versions, mismatched source revisions or partial installations fail before writing. Add `-Check` to validate without installing. It is safe to run again on the exact patched installation, including an existing 4.0.0 patch. Restart Arduino IDE, rebuild/upload, and check Serial for **`MP3 reserve enabled (up to 2 s)`**.

In 4.0.1, upstream no longer uses the advertised `icy-br` value for public bitrate accounting. Its patch captures that value in a separate atomic field for startup reserve sizing, then prefers the decoder's bitrate after decoding starts. The field resets on stop/new connection and survives first-play initialization. This preserves upstream's bitrate reporting while letting a 192 kbps stream prime toward 66,000 bytes.

If the installer rejects the version, its error reports the value found and the full `library.properties` path. Share that value and the SHA-256 hashes of `src/Audio.h` and `src/Audio.cpp` to identify the installed revision. Windows line endings, a UTF-8 BOM and whitespace around the version property are accepted; the exact version and reviewed source hashes are still required.

On macOS/Linux, or Windows with Python installed, the equivalent is:

```sh
python3 scripts/patch_audioi2s_v4.py --library /path/to/ESP32-audioI2S
```

Library Manager updates can replace this patch; recheck Serial afterward. To restore the original library, close Arduino IDE, copy the two `.gts-radio-original` backups over their matching source files, then remove the backups and `src/RadioStreamReserve.h`. The pinned legacy PlatformIO dependency remains compatible and retains its existing behavior; the reserve patch targets the two reviewed 4.0.x revisions above.

A reserve absorbs delivery jitter; it cannot sustain a stream whose average arrival rate stays below its encoded bitrate. Frequent refill counts after patching warrant a different stream endpoint/network route or further transport investigation. No manually configured station entries or station-specific URL substitutions are added.

These diagnostics identify likely causes but do not certify a fix on the assembled radio. A healthy input reserve with continued PCM gaps calls for investigating decoder/I2S scheduling or sample-rate behavior instead of assuming a network fault. Reserve waits themselves contribute to the recorded maximum PCM gap; compare that value with refill counts and current fill.

## Validation on the physical radio

A successful build and host tests cannot verify wiring, amplifier output, exact encoder detents, TFT panel offsets, real stream decoder compatibility, or recovery timing. These checks require the assembled radio:

| Check | Expected result |
| --- | --- |
| Compile/upload the selected display profile with its matching wiring | Both ILI9341 profiles render the same native 320 × 240 layout; ST7735 keeps 160 × 128; landscape orientation, colors, margins, encoder response, and audio remain correct during redraws |
| First boot with the parallel shield wiring; press/release all five calibration targets; restart | Crosses advance once per stable press/release; accepted calibration is saved; restart goes directly to the radio; no calibration tap activates a station |
| Hold to skip calibration, then navigate with the knob; send `t` to try again | Normal knob navigation remains available; only validated calibration enables touch |
| Tap visible stations, Settings, filters and page controls; swipe the station list while playing | Each tap acts once on release; the exact visible station plays; swipes scroll the current page without starting audio or paging; volume and Click/Hold still work on the encoder |
| Start a touch, then rotate the knob or let a new directory page arrive before releasing | The stale touch is cancelled and cannot activate the new row/control |
| Boot without credentials; complete the displayed setup form | TFT/input work before connection; setup AP appears; valid credentials connect and survive a restart |
| Set a quiet player volume, open Settings to mute, wait a few seconds, restart, then unmute | Device remains muted after restart and returns to the chosen volume; an actual volume change also unmutes |
| Browse stations and edit/cancel a filter while listening | Current audio continues until a station is explicitly selected; cancelled drafts do not change filters |
| Hold the button and rotate quickly | Hold progress updates; one long action occurs; release does not also click; normal turns match physical detents |
| Select Prev/Next; set a filter with no matches | Pages and cursor remain valid; old rows disappear immediately during loading; accepted empty results preserve their filters |
| While the last station on a page plays, Click Stations | The next page loads automatically with its first station focused; audio changes only on a further Click |
| Make the directory unavailable while a station plays, then Hold Back | Playback/controls remain available; error rows stay hidden; Back restores the request origin and late responses do not overwrite it |
| Switch Radio Browser ↔ Akashvani while playing; return to the previous source | Audio continues; the new list/provider commit together; Radio Browser filter choices return |
| Select Akashvani → NATIONAL → Raagam, then a Waves station such as Vividh Bharati | Both establish decoded audio without spurious connection retries; test mixed audio/video HLS on the real board |
| Change Akashvani locations, traverse its final page, reconnect Wi-Fi and restart | Exact filtered totals/page boundaries remain valid; source/location survive; startup cache is marked partial until loaded online |
| Disconnect/reconnect home Wi-Fi | Offline/reconnect state appears; setup remains reachable after failed attempts; the requested station resumes after recovery |
| Select a broken stream, then Retry audio | Connecting/failure states and bounded retries occur; previous confirmed station is available as fallback |
| Read a long or non-ASCII station/title | A long player name fits its two-line area; messages remain clipped to their rows; unsupported glyphs use a safe replacement |
| Listen for a minute, mute, open/close Settings and Stations, and interrupt a long warning | Branded headers and footers stay fixed; Vol and mute remain clear; state/errors override titles; no inactivity timeout closes browsing |

The USB serial startup log and `?` command report detected heap and PSRAM. Confirm the expected 8 MB PSRAM on the actual N16R8 board; with audioI2S 4.0.0/4.0.1, also confirm `32-bit PCM (3-argument)` and `event metadata callbacks`.

## Host tests

Run every host regression suite with one command:

```sh
python3 tests/run_host_tests.py --sanitize
```

This requires a C++17-capable compiler. Omit `--sanitize` if the compiler does not provide AddressSanitizer and UndefinedBehaviorSanitizer. Set `CXX` to select another compiler. The network JSON and dependency-patch tests run when the pinned libraries have been installed by `pio run`; otherwise the runner explicitly reports those skips.

Reserve-policy tests include a 192 kbps / 48 kHz jitter simulation, startup/refill deadlines, bitrate/capacity limits and rollover. Set `AUDIOI2S_V4_LIBRARY` to a supported exact 4.0.0 or 4.0.1 library (pristine or patched with verified backups) to run installer/source integration tests too. Run each fixture separately to cover both profiles. Native PowerShell installer tests additionally need `pwsh`/`powershell` on PATH, or `POWERSHELL` set to that executable. Installers are exercised only in temporary copies, including metadata/source mismatches, unknown-source rejection, read-only checks, idempotence and byte equivalence. Missing optional fixtures/runtimes are explicitly reported as skips.

The application integration suite runs the real `RadioApp.h` input handlers and drawing code against simulated service boundaries for **all three display selections**. It covers filter rollback, cancellation and late results, held gestures across loading, automatic next-page entry, and reconnects while editing. Rendering checks exercise five station rows, Settings, filter values, Wi-Fi setup/restart, startup failure, empty results, and every playback state without drawing outside the selected display. SPI and parallel 2.4-inch renders are compared byte-for-byte across player states and 22 full-application screen cases. Unsupported display selections must fail compilation. To export actual screen renders for visual review:

```sh
c++ -std=c++17 -Wall -Wextra -Werror -DRADIO_DISPLAY=3 -I tests/display_stubs tests/radio_app_test.cpp -o /tmp/radio-app-spi-test
/tmp/radio-app-spi-test /tmp/radio-app-spi-
c++ -std=c++17 -Wall -Wextra -Werror -DRADIO_DISPLAY=1 -I tests/display_stubs tests/radio_app_test.cpp -o /tmp/radio-app-shield-test
/tmp/radio-app-shield-test /tmp/radio-app-shield-
c++ -std=c++17 -Wall -Wextra -Werror -DRADIO_DISPLAY=2 -I tests/display_stubs tests/radio_app_test.cpp -o /tmp/radio-app-st7735-test
/tmp/radio-app-st7735-test /tmp/radio-app-st7735-
```

This writes PPM images for Player, Stations, Settings, filter editing, loading, and failures.

Display-driver host cases compile the production `DisplayHardware.h` against simulated GPIO, LovyanGFX and TFT_eSPI boundaries. These checks validate exclusive driver selection, reference SPI configuration, RGB565 byte order, initialization failure and transfer dimensions; they do not prove electrical behavior on the attached display.

The C++ tests exercise platform-independent state/persistence helpers, saved-station/cache cleanup, encoder/button behavior, catalog request ordering/retry state, source-qualified identity/cache and legacy migration, official catalog parsing and local pagination, HLS redirect URL handling and playback identity/retry integration, Wi-Fi form validation, network JSON parsing with delayed packets and the real pinned ArduinoJson, and the audio service using deterministic Arduino/Audio stubs. Listening-screen tests cover message priority, warning expiry/interruption, proportional glyph clipping, actual-font layout bounds, station-provider identity, and the fixed footer across playback states and marquee frames. The callback contract matrix separately links the production `AudioCallbacks.cpp` against four PCM APIs, including 4.0.0's weak default hook, and checks legacy/event metadata registration. These tests require no ESP32; they do not simulate true concurrent execution or validate upstream mutexes, I²S output, or speaker sound.

```sh
c++ -std=c++11 -Wall -Wextra -Werror tests/model_test.cpp -o /tmp/radio-model-test
/tmp/radio-model-test
c++ -std=c++11 -Wall -Wextra -Werror tests/settings_restore_test.cpp -o /tmp/radio-settings-restore-test
/tmp/radio-settings-restore-test
c++ -std=c++11 -Wall -Wextra -Werror tests/input_test.cpp -o /tmp/radio-input-test
/tmp/radio-input-test
c++ -std=c++11 -Wall -Wextra -Werror tests/catalog_state_test.cpp -o /tmp/radio-catalog-state-test
/tmp/radio-catalog-state-test
c++ -std=c++11 -Wall -Wextra -Werror tests/wifi_portal_test.cpp -o /tmp/radio-wifi-test
/tmp/radio-wifi-test
c++ -std=c++17 -Wall -Wextra -Werror -I tests/audio_stubs tests/audio_service_test.cpp AudioCallbacks.cpp tests/audio_stubs/Audio.cpp -o /tmp/radio-audio-service-test.bin
/tmp/radio-audio-service-test.bin
c++ -std=c++11 -Wall -Wextra -Werror -I .pio/libdeps/esp32s3-n16r8/ArduinoJson/src tests/network_json_test.cpp -o /tmp/radio-network-json-test
/tmp/radio-network-json-test
python3 tests/audio_patch_test.py
```

The dependency-patch tests require a prior `pio run` to install the pinned source. They verify exact changes, repeat-build idempotence, and refusal to modify an unexpected library revision.
