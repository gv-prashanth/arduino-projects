#!/usr/bin/env python3
"""Build and run firmware logic regressions without an ESP32 or Arduino runtime."""

import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sanitize", action="store_true", help="Enable AddressSanitizer and UndefinedBehaviorSanitizer")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    tests = [
        ("model", "c++11", []),
        ("input", "c++11", []),
        ("touch_calibration", "c++11", []),
        ("touch_session", "c++11", []),
        ("touch_resistive", "c++11", ["-DRADIO_DISPLAY=1", "-I", str(root / "tests" / "touch_resistive_stubs")]),
        ("touch_resistive_spi", "c++11", ["-I", str(root / "tests" / "touch_resistive_stubs")]),
        ("touch_resistive_compact", "c++11", ["-DRADIO_DISPLAY=2", "-I", str(root / "tests" / "touch_resistive_stubs")]),
        ("touch_resistive_disabled", "c++11", ["-DRADIO_DISPLAY=1", "-DRADIO_TOUCH_ENABLED=0", "-I", str(root / "tests" / "touch_resistive_stubs")]),
        ("touch_hardware", "c++11", ["-DRADIO_DISPLAY=1", "-DRADIO_TOUCH_BACKEND=2", "-I", str(root / "tests" / "touch_hardware_stubs")]),
        ("touch_hardware_configured", "c++11", ["-DRADIO_DISPLAY=1", "-DRADIO_TOUCH_BACKEND=2", "-DRADIO_TOUCH_XPT2046_CS=47",
            "-DRADIO_TOUCH_SPI_SCLK=41", "-DRADIO_TOUCH_SPI_MOSI=39", "-DRADIO_TOUCH_SPI_MISO=40",
            "-I", str(root / "tests" / "touch_hardware_stubs")]),
        ("touch_hardware_compact", "c++11", ["-DRADIO_DISPLAY=2", "-I", str(root / "tests" / "touch_hardware_stubs")]),
        ("touch_hardware_spi", "c++11", ["-I", str(root / "tests" / "touch_hardware_stubs")]),
        ("touch_hardware_disabled", "c++11", ["-DRADIO_DISPLAY=1", "-DRADIO_TOUCH_ENABLED=0", "-I", str(root / "tests" / "touch_hardware_stubs")]),
        ("wifi_portal", "c++11", []),
        ("catalog_state", "c++11", []),
        ("navigation_state", "c++11", []),
        ("settings_restore", "c++11", []),
        ("stream_reserve", "c++11", []),
        ("akashvani_catalog", "c++11", []),
        ("akashvani_page", "c++11", []),
        ("hls_redirect", "c++11", []),
        ("listening_ui", "c++11", []),
        ("proportional_text", "c++11", ["-I", str(root / "tests" / "display_stubs")]),
        ("display_profile", "c++11", []),
        ("display_profile_parallel", "c++11", ["-DRADIO_DISPLAY=1", "-DEXPECTED_RADIO_DISPLAY=1"]),
        ("display_profile_compact", "c++11", ["-DRADIO_DISPLAY=2", "-DEXPECTED_RADIO_DISPLAY=2"]),
        ("display_spi_hardware", "c++11", ["-I", str(root / "tests" / "hardware_stubs")]),
        ("display_spi_hardware_rotated", "c++11", ["-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "hardware_stubs")]),
        ("display_hardware", "c++11", ["-DRADIO_DISPLAY=1", "-I", str(root / "tests" / "hardware_stubs")]),
        ("display_hardware_rotated", "c++11", ["-DRADIO_DISPLAY=1", "-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "hardware_stubs")]),
        ("display_hardware_compact", "c++11", ["-DRADIO_DISPLAY=2", "-I", str(root / "tests" / "hardware_stubs")]),
        ("display_hardware_compact_rotated", "c++11", ["-DRADIO_DISPLAY=2", "-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "hardware_stubs")]),
        ("frame_canvas", "c++11", ["-I", str(root / "tests" / "canvas_stubs")]),
        ("frame_canvas_rotated", "c++11", ["-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "canvas_stubs")]),
        ("frame_canvas_parallel", "c++11", ["-DRADIO_DISPLAY=1", "-I", str(root / "tests" / "canvas_stubs")]),
        ("frame_canvas_parallel_rotated", "c++11", ["-DRADIO_DISPLAY=1", "-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "canvas_stubs")]),
        ("frame_canvas_compact", "c++11", ["-DRADIO_DISPLAY=2", "-I", str(root / "tests" / "canvas_stubs")]),
        ("frame_canvas_compact_rotated", "c++11", ["-DRADIO_DISPLAY=2", "-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "canvas_stubs")]),
        ("listening_screen", "c++11", ["-DRADIO_DISPLAY=2", "-I", str(root / "tests" / "display_stubs")]),
        ("large_listening_screen", "c++11", ["-DRADIO_DISPLAY=1", "-I", str(root / "tests" / "display_stubs")]),
        ("large_listening_screen_spi", "c++11", ["-DRADIO_DISPLAY=3", "-I", str(root / "tests" / "display_stubs")]),
        ("radio_app", "c++17", ["-DRADIO_DISPLAY=2", "-I", str(root / "tests" / "display_stubs")]),
        ("radio_app_large", "c++17", ["-DRADIO_DISPLAY=1", "-I", str(root / "tests" / "display_stubs")]),
        ("radio_app_large_rotated", "c++17", ["-DRADIO_DISPLAY=1", "-DRADIO_DISPLAY_ROTATION=180", "-I", str(root / "tests" / "display_stubs")]),
        ("radio_app_spi", "c++17", ["-DRADIO_DISPLAY=3", "-I", str(root / "tests" / "display_stubs")]),
    ]
    for api in range(4):
        tests.append(("audio_service_api" + str(api), "c++17", [
            "-I", str(root / "tests" / "audio_stubs"),
            "-DRADIO_TEST_AUDIO_API=" + str(api),
            # Put the library weak default first: an accidentally weak app
            # override must fail instead of passing because it linked first.
            str(root / "tests" / "audio_stubs" / "Audio.cpp"),
            str(root / "AudioCallbacks.cpp"),
        ]))
    tests.append(("audio_service_reserve", "c++17", [
        "-I", str(root / "tests" / "audio_stubs"),
        "-DRADIO_TEST_AUDIO_API=3", "-DRADIO_TEST_STREAM_RESERVE=1",
        str(root / "tests" / "audio_stubs" / "Audio.cpp"),
        str(root / "AudioCallbacks.cpp"),
    ]))
    json_headers = root / ".pio" / "libdeps" / "esp32s3-n16r8" / "ArduinoJson" / "src"
    if (json_headers / "ArduinoJson.h").exists():
        tests.append(("network_json", "c++11", ["-I", str(json_headers)]))
    else:
        print("Network JSON tests skipped: run 'pio run' once to install pinned ArduinoJson.")
    with tempfile.TemporaryDirectory(prefix="gts-radio-tests-") as temporary:
        large_frames = {}
        for name, standard, extra in tests:
            print("Checking " + name, flush=True)
            executable = str(Path(temporary) / name)
            command = compiler + ["-std=" + standard, "-Wall", "-Wextra", "-Werror", "-pedantic"]
            if args.sanitize:
                command += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
            if name.startswith("audio_service_"):
                source_name = "audio_service"
            elif name.startswith("display_hardware"):
                source_name = "display_hardware"
            elif name.startswith("display_spi_hardware"):
                source_name = "display_spi_hardware"
            elif name.startswith("display_profile"):
                source_name = "display_profile"
            elif name.startswith("touch_hardware"):
                source_name = "touch_hardware"
            elif name.startswith("touch_resistive"):
                source_name = "touch_resistive"
            elif name.startswith("frame_canvas"):
                source_name = "frame_canvas"
            elif name.startswith("large_listening_screen"):
                source_name = "large_listening_screen"
            else:
                source_name = "radio_app" if name.startswith("radio_app") else name
            command += extra + [str(root / "tests" / (source_name + "_test.cpp")), "-o", executable]
            subprocess.run(command, check=True, cwd=root)
            run_args = [executable]
            if name.startswith("large_listening_screen") or name in ("radio_app_large", "radio_app_spi"):
                frames = Path(temporary) / (name + "-frames")
                frames.mkdir()
                large_frames[name] = frames
                run_args.append(str(frames) + os.sep)
            subprocess.run(run_args, check=True, cwd=root)
        print("Comparing SPI and parallel 2.4-inch screen pixels", flush=True)
        for parallel_name, spi_name in (("large_listening_screen", "large_listening_screen_spi"),
                                       ("radio_app_large", "radio_app_spi")):
            parallel_frames = large_frames[parallel_name]
            spi_frames = large_frames[spi_name]
            names = sorted(path.name for path in parallel_frames.glob("*.ppm"))
            if not names or names != sorted(path.name for path in spi_frames.glob("*.ppm")):
                raise RuntimeError("Large display pixel comparison did not render matching cases")
            for name in names:
                if (parallel_frames / name).read_bytes() != (spi_frames / name).read_bytes():
                    raise RuntimeError("SPI/parallel layout differs in " + name)
            print("Matched " + str(len(names)) + " screen renders for " + parallel_name, flush=True)
        print("Checking unsupported display profile fails explicitly", flush=True)
        unsupported_display = compiler + ["-std=c++11", "-DRADIO_DISPLAY=99", "-x", "c++", "-c", "-",
                                          "-I", str(root), "-o", str(Path(temporary) / "unsupported-display.o")]
        result = subprocess.run(unsupported_display, input='#include "DisplayProfile.h"\n',
                                text=True, capture_output=True, cwd=root)
        if result.returncode == 0 or "RADIO_DISPLAY" not in result.stderr:
            raise RuntimeError("Unsupported display profile did not fail with the intended diagnostic:\n" + result.stderr)
        print("Checking unsupported PCM callback API fails explicitly", flush=True)
        unsupported = compiler + ["-std=c++17", "-DRADIO_TEST_AUDIO_API=99", "-I",
                                  str(root / "tests" / "audio_stubs"), "-c",
                                  str(root / "tests" / "audio_service_test.cpp"),
                                  "-o", str(Path(temporary) / "unsupported.o")]
        result = subprocess.run(unsupported, text=True, capture_output=True, cwd=root)
        if result.returncode == 0 or "Unsupported ESP32-audioI2S PCM callback API" not in result.stderr:
            raise RuntimeError("Unsupported PCM API did not fail with the intended diagnostic:\n" + result.stderr)
    print("Checking Arduino IDE copied headers and library configuration", flush=True)
    subprocess.run([sys.executable, str(root / "tests" / "header_include_test.py")], check=True, cwd=root)
    print("Checking audioI2S 4.0.x reserve patch manifests/installers", flush=True)
    subprocess.run([sys.executable, str(root / "tests" / "audio_v4_patch_test.py")], check=True, cwd=root)
    subprocess.run([sys.executable, str(root / "tests" / "audio_v4_powershell_test.py")], check=True, cwd=root)
    audio_source = root / ".pio" / "libdeps" / "esp32s3-n16r8" / "ESP32-audioI2S" / "src" / "Audio.cpp"
    if audio_source.exists():
        subprocess.run([sys.executable, str(root / "tests" / "audio_patch_test.py")], check=True, cwd=root)
    else:
        print("Audio dependency patch tests skipped: run 'pio run' once to install the pinned source.")
    print("Host regression tests passed.")


if __name__ == "__main__":
    main()
