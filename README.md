# EXOSYS OS — Tactical Real-Time Operating System & Spatial Ecosystem

![Target Hardware](https://img.shields.io/badge/Target%20Device-LilyGo%20T--Watch%20Ultra%20(ESP32--S3)-FF005C?style=for-the-badge&logo=espressif)
![Platform](https://img.shields.io/badge/SoC-ESP32--S3%20Dual--Core%20240MHz-00E5FF?style=for-the-badge)
![Memory](https://img.shields.io/badge/Memory-8MB%20Quad%20PSRAM%20(4MB%20Net)%20%7C%2016MB%20Flash-00FF41?style=for-the-badge)
![Kernel](https://img.shields.io/badge/Kernel-FreeRTOS%20SMP%20%7C%20LVGL%209-FFB300?style=for-the-badge)
![Simulator](https://img.shields.io/badge/Desktop%20Sim-Native%20SDL2%20(pc__sim)-9D00FF?style=for-the-badge)
![License](https://img.shields.io/badge/License-GNU%20AGPLv3%20%2F%20Commercial-FF003C?style=for-the-badge)

> [!IMPORTANT]
> **HARDWARE TARGET NOTICE (READ BEFORE FLASHING):**  
> This master repository (**Exosys-OS**) is a full-stack firmware **strictly pin-mapped and tuned for the LilyGo T-Watch Ultra (ESP32-S3)**. It directly drives its onboard peripherals at the register/bus level: 410x502 QSPI AMOLED CO5300 display, U-Blox MIA-M10Q GNSS, Bosch BMI270 6-DoF IMU, AXP2101 PMU, PCF85063A RTC, DRV2605L Haptic Driver, SX1262 LoRa transceiver, and **8 MB Quad PSRAM (4-bit bus, 4 MB net usable runtime space)**.  
> * **Do NOT flash `env:twatch_ultra` onto generic ESP32 boards or Cheap Yellow Displays (CYD) without rewriting the HAL.**  
> * Want to run or audit the OS without owning the watch? Build and run the included **`env:pc_sim`** native SDL2 desktop simulator (Section 6.5).  
> * Looking for standalone, hardware-agnostic versions of **`.EXND` Video Engine**, **CartoEngine**, or **Remote Touch Link** for generic ESP32/STM32 targets? Check the satellite repositories in [@TheExoned](https://github.com/TheExoned).

**Exosys OS** is a deterministic, bare-metal Real-Time Operating System and distributed pre-compilation ecosystem engineered to push dual-core microcontrollers (ESP32-S3) beyond conventional embedded limits.

Autonomous wearables capable of multi-constellation GNSS telemetry, offline raster topological mapping, heuristic A* road pathfinding over tens of thousands of nodes, 60 FPS GPU-less motion physics, differential video playback, and real-time IMU instrumentation normally require ARM Cortex-A Application Processors (MPUs) backed by MMUs, dedicated GPUs, and gigabytes of DRAM. Exosys OS achieves equivalent spatial, kinetic, and graphical throughput on a bare MCU with no GPU, no MMU, and a hard **4 MB net Quad PSRAM** ceiling.

---

## 1. Architectural Paradigm: Compute Asymmetry & Memory Multiplexing

Running heavy spatial, RF, and graphical workloads concurrently on an MCU hits three hard physical walls:
1. **SPI Bus Contention:** Streaming map clusters and animated wallpapers from a MicroSD card while pushing DMA display frames causes bus stalls and tearing.
2. **Quad PSRAM Bandwidth & Heap Fragmentation:** External Quad SPI PSRAM (8 MB physical over a 4-bit bus, operating within a **4 MB net usable runtime space**) is significantly slower and tighter than desktop DRAM. Dynamic allocations (`malloc`/`new`) during real-time pan/zoom or UI transitions quickly fragment the heap and trigger Guru Meditation panics.
3. **FAT32 File-System Overhead:** Storing high-zoom maps (Z15–Z20) as loose tile files produces millions of directory entries, driving `SdFat` `open()` latencies past **15 ms** per tile.

Exosys OS eliminates these constraints through **Three-Tier Compute Asymmetry** (PC JIT Forge + Android Tactical Hub + ESP32-S3 SMP Kernel) and **Static Monolithic Memory Arenas**.

```text
+-----------------------------------------------------------------------------------+
|                        TIER 1 & 2: EXTERNAL PRE-COMPILATION                       |
|  [PC Forge JIT (Python + Numba)]          [Android Tactical Link (Kotlin)]        |
|  - OSM Urban Pruning (-89% dead weight)   - Hardware MediaCodec .EXND V32 Forge   |
|  - 32x32 Column-Major .QOI Clustering     - QOI-565 Static Placeholder Regulator  |
|  - Multi-Sector .HWY Road Graph Builder   - BLE/UDP GNSS Injection & Remote Cast  |
+-----------------------------------------+-----------------------------------------+
                                          |
                     TCP (:8892) / UDP (:8888-:8889) / BLE / SD
                                          |
+-----------------------------------------v-----------------------------------------+
|              TIER 3: EXOSYS RTOS (LILYGO T-WATCH ULTRA / ESP32-S3)                |
|                                                                                   |
|  +----------------------------------+       +----------------------------------+  |
|  |       CORE 0 (PRO_CPU)           |       |       CORE 1 (APP_CPU)           |  |
|  |  - GhostMiner Predictive I/O     |       |  - LVGL 9 + UiMorph Z-Axis Engine|  |
|  |  - IRAM QOI-565 Fast Decoder     |       |  - ExoBoy 50 Hz Control Room HUD |  |
|  |  - VisionRX UDP/JPEG Task        |       |  - CartoEngine + Multi-Sector A* |  |
|  |  - LwIP TCP/UDP & NimBLE Stack   |       |  - BackgroundEngine (.EXND V32)  |  |
|  |  - GPIO 0 IRAM Hardware ISR      |       |  - ToolsEngine & KinEngine (IMU) |  |
|  +----------------+-----------------+       +-----------------+----------------+  |
|                   |                                           |                   |
|                   +-------------+---------------+-------------+                   |
|                                 | Recursive Mutexes & Spinlocks                   |
|                                 v                                                 |
|  +-----------------------------------------------------------------------------+  |
|  |        8 MB QUAD PSRAM (4-BIT BUS // 4 MB NET USABLE ARENA BUDGET)          |  |
|  |  - global_arena (2.09 MB): L1 Map Tiles (16x 256x256) <-> A* Graph Overlay  |  |
|  |  - vault_arena  (819 KB) : L2 Lock-Free QOI Cache (20 slots) <-> .EXND VRAM |  |
|  |  - shadow_buffer (128 KB): Zero-Copy Pointer Swap Staging Bank              |  |
|  +-----------------------------------------------------------------------------+  |
+-----------------------------------------------------------------------------------+
                                          |
                 Hardware HAL Abstraction (src/sim/stubs/ + SDL2)
                                          v
+-----------------------------------------------------------------------------------+
|                 NATIVE DESKTOP SIMULATOR (env:pc_sim / SDL2)                      |
|  - Full C++ OS compilation on Windows/Linux/macOS with zero ESP32 silicon         |
|  - Local sd_mirror/ and ffat_mirror/ virtual storage + simulated Wi-Fi scanner    |
+-----------------------------------------------------------------------------------+
```

---

## 2. Core Synchronization & Symmetric Multiprocessing (SMP)

Exosys OS isolates blocking I/O, RF interrupts, and deterministic frame rendering across both Xtensa LX7 cores via FreeRTOS task pinning, recursive mutexes (`lvgl_mutex`, `i2c_mutex`), bus parking (`pausa_lectura_sd` / `ghost_miner_parked`), and spinlocks (`tile_spinlock`).

| Execution Unit | Assigned Subsystem | Technical Operation | Architectural Justification | GUI / System Impact |
| :--- | :--- | :--- | :--- | :--- |
| **Core 0 (`PRO_CPU`)** | **GhostMiner** (`raw_reader_task`) | Tracks map pan velocity vectors, fetches `C_x_y.QOI` clusters from MicroSD, and decodes tiles into the L2 vault. | FAT32 I/O and SPI transactions are blocking; isolating them prevents UI thread starvation. | Stutter-free kinetic panning; map tiles hydrate ahead of the viewport. |
| **Core 0 (`PRO_CPU`)** | **VisionRX** (`vision_rx_task`) & **RF Stack** | Runs 802.11 Wi-Fi MAC/PHY, LwIP TCP/UDP (`:8888`, `:8889`, `:8892`), chunked UDP JPEG reassembly (`0xEA`), and NimBLE passive scanning. | RF interrupts and packet reassembly require microsecond-level servicing without starving LVGL. | Live phone screen casting, remote touch injection, and background 7.4 MB `.EXND` transfers without watchdog resets. |
| **Core 1 (`APP_CPU`)** | **LVGL 9 & UiMorph** | Drives the 50 Hz master UI loop, Z-Axis radial transitions, hardware AMOLED brightness shutter, elastic press feel, and Wear OS drum scroll. | Deterministic frame pacing requires uninterrupted CPU cycles and zero SD bus wait states. | Responsive GPU-less motion physics and clean QSPI display updates. |
| **Core 1 (`APP_CPU`)** | **ExoBoyEngine & Hub** | Renders the panoramic `372x200` control-room framebuffer at 50 Hz, live radio status strip (`BLE`/`WIFI`/`LORA`/`AP`), and thermal/PMU HUD. | Keeps real-time status feedback decoupled from blocking radio or storage operations. | Instant tap-to-inspect telemetry (`AUTO`, `ODO`, `PMU`, `RF`) and one-tap radio switching. |
| **Core 1 (`APP_CPU`)** | **CartoEngine & A* Router** | Executes sub-pixel inertia physics, multitouch pinch-to-zoom, bare-metal UBX GNSS injection, and multi-sector A* routing. | Requires exclusive, high-bandwidth access to `global_arena` during destructive VRAM overlay. | Computes routes across 38,000 nodes and projects Mercator polylines in milliseconds. |
| **Core 1 (`APP_CPU`)** | **BackgroundEngine** | Streams `.EXND` V32 differential video from internal `FFat` flash using Delta RLE and 2x spatial upscaling. | Synchronizes with `lvgl_mutex` to invalidate strictly modified bounding boxes. | Smooth animated wallpapers under a customizable drag-and-drop clock HUD. |
| **Core 1 (`APP_CPU`)** | **ToolsEngine & KinEngine** | Runs Bosch BMI270 kinematic filters (TTW, ZUPT, step/shock latches, 2x/6x shakes, auto Touch Shield) and field instruments (Optics, Clinometer, Peak-G, Metronome). | Deterministic 25–50 Hz sensor polling with haptic feedback suppression prevents false triggers. | Instant shake-to-torch, pocket-touch immunity, and high-rate impact measurement. |
| **IRAM ISR** | **GPIO 0 Hardware Button** | `gpio0_isr()` latches clicks in IRAM with a 250 ms FreeRTOS tick debounce. | Polling fails during heavy SPI/flash transfers or display-off states. | Zero missed clicks for global Back routing, alarm abort, and instant screen wake. |

---

## 3. Core Subsystems & Technical Innovations

### 3.1. CartoEngine, GhostMiner & Modified QOI-565 Codec
* **1024:1 File Reduction via Monolithic Clustering:** Maps are packed into 32x32 sector clusters (`/MAP/Z#/C_x_y.QOI`) indexed by an 8,192-byte Column-Major header table (`uint32_t offset`, `uint32_t length`). Four header cache slots in PSRAM enable O(1) tile lookups without repeated FAT32 seeks.
* **IRAM-Accelerated QOI-565:** Instead of standard 24/32-bit QOI, Exosys OS uses a custom **QOI-565** format compressing pre-swapped 16-bit RGB565 pixels directly with three opcodes (`RUN 0x00`, `INDEX 0x40` with a 64-entry hash LUT, and `LITERAL 0x80`). `decode_qoi565_fast()` runs from `IRAM_ATTR` into a 2 KB internal SRAM strip (`sram_strip[1024]`) before bursting to PSRAM.
* **Zero-Copy Pointer Swapping:** Once GhostMiner decodes a tile into `shadow_buffer`, it swaps the 32-bit pointer inside a critical spinlock (`tiles[best_idx].buffer = shadow_buffer`) instead of copying 131,072 bytes. Cost: **1 CPU clock cycle**.

### 3.2. Destructive VRAM Overlay for Heuristic A* Pathfinding
* **The Overlay Protocol:** Running city-scale A* while keeping 16 map tiles alive exceeds the 4 MB net Quad PSRAM budget. On route calculation, CartoEngine parks GhostMiner (`pausa_lectura_sd = true`), redirects all 16 LVGL tile descriptors to a single 128 KB `static_placeholder`, and **destructively repurposes the 2,097,152-byte `global_arena`** as a contiguous routing workspace.
* **Multi-Sector Stitching:** `run_astar_multi_hwy_files()` stitches up to 24 `.HWY` sector files plus `/ARTERIAL.HWY` using a 32,768-bucket spatial hash table to weld boundary nodes—allocating up to **38,000 nodes** and **75,000 bidirectional edges** in `global_arena` while using `vault_arena` (819 KB) as a binary min-heap.
* **Sub-Millisecond Recovery:** After projecting the path into normalized Mercator coordinates (`route_norm_pool`), the engine invalidates L2 cache flags and resumes GhostMiner, hydrating live map tiles directly beneath the rendered route polyline.

### 3.3. `.EXND` V32 Differential Video Engine & Clock Editor HUD
* **SPI-to-FFat Asynchronous Offloading:** Selecting a wallpaper parks GhostMiner (`secure_spi_lock()`) and copies the `.EXND` file in 8 KB non-blocking slices from MicroSD to internal 8 MB `FFat` flash. Playback runs 100% off internal flash with zero SD bus contention, plus boot-time magic-byte purging removes corrupted flash files automatically.
* **Zero-Math Delta RLE + 2x Upscaling:** Frames are encoded at half logical resolution (`205x251`) with ordered 4x4 Bayer dithering. Delta frames store only changed pixels (`skip` + `write_len` pairs), expanding each 16-bit pixel into a 2x2 physical block (`410x502`) inside `vault_arena` and invalidating only dirty scanlines (`lv_obj_invalidate_area`).
* **Per-Wallpaper Interactive Clock HUD:** Long-pressing the screensaver clock (3 s) pauses video decoding and opens a floating editor to drag the clock freely across the screen, pick from a 37-color palette, and scale across 8 font sizes—persisted per wallpaper slot in NVS (`exoned_clk`).

### 3.4. UiMorph — GPU-Less Motion Physics Engine
Software scaling/alpha-blending full screens on an ESP32-S3 collapses frame rates to single digits and introduces horizontal QSPI tearing. `UiMorph` sidesteps this entirely:
* **Z-Axis Radial Convergence:** Animates child widgets radially toward/away from screen center `(205, 251)` via pure coordinate translation (`translate_x/y`) with bezel clamping, automatically skipping heavy full-screen canvases (`ExoBoy`, map tiles, video screensaver).
* **Hardware AMOLED Brightness Shutter:** Modulates the CO5300 panel backlight (`instance.setBrightness()`) during screen swaps for a zero-CPU analog crossfade (automatically emulated via a `lv_layer_top()` opacity veil on `pc_sim`).
* **Elastic Press Feel:** Shared LVGL style transitions (`ui_attach_press_feel`) apply `TRANSFORM_WIDTH/HEIGHT` micro-compression on press (`65 ms`) with `lv_anim_path_overshoot` rebound on release (`140 ms`).
* **Wear OS Drum Scroll (`ui_attach_wear_scroll`):** Applies a hybrid linear/quadratic distance curve on `LV_EVENT_SCROLL` to compress width/height and attenuate opacity toward list edges with center-snap (`LV_SCROLL_SNAP_CENTER`) across Wi-Fi scan results, Wallpaper Vault, and Waypoint databases.

### 3.5. ExoBoyEngine, ToolsEngine & KinEngine
* **ExoBoy Panoramic Control Room (`ExoBoyEngine`):** A `372x200` 50 Hz tactical viewport embedded directly in the Hub. Tapping distinct regions switches telemetry inspection contexts (`AUTO`, `ODO`, `PMU`, `RF`) or triggers the optical flashlight; long-pressing opens `ToolsEngine`. Dynamically reflects walking/running cadence, thermal throttling (`>= 55 °C`), charging state, and table-rest mode.
* **Field Instrumentation Suite (`ToolsEngine`):**
  * **Tactical Optics:** Full-screen high-output torch with White, Red (night-vision preservation), and Strobe modes, intensity slider, and thermal warnings.
  * **2-Axis Digital Clinometer:** Live pitch/roll inclination readout from the BMI270.
  * **Peak-G Impact Analyzer:** High-rate IMU sampling mode (`kin_high_rate_mode`) with real-time waveform scope and saturation/clipping badge.
  * **Tactile/Audio Metronome:** Precision BPM pacing engine.
* **Kinematics & Gesture Engine (`KinEngine`):**
  * **Tilt-to-Wake (TTW) & Display Sleep Control:** Combines Bosch tilt interrupts with gyro delta validation and reading-pose geometry. Supports Tactical Off (4 s screensaver cutoff) and Passive Always-On modes, plus configurable 30 s Hub auto-saver and 1:45 dim / 2:00 off timeouts with an active-task whitelist.
  * **Automatic Touch Shield:** Detects out-of-pose carrying to reject accidental skin/fabric touches.
  * **Vector-Inversion Shake Gestures:** 6x strong shake launches the optical torch from any screen; 2x–4x shake cycles torch modes or unlocks screensaver to Hub.
  * **DRV2605 Haptic Suppression:** Masks IMU shock/step triggers during haptic motor firing (`kin_notify_haptic()`).

### 3.6. Tri-State GNSS Fusion, RF Stack & Native QR Pairing
* **Bare-Metal UBX Injection:** Sends raw binary UBX (`0xB5 0x62`) configuration frames over UART to the U-Blox MIA-M10Q for dynamic constellation switching (`GPS + Galileo + GLONASS` vs. `GPS + Galileo + BeiDou`) and live SNR/HDOP parsing.
* **Dual-Source Weighted Fusion:** Arbitrates watch GNSS vs. Android BLE/UDP GNSS across a 30-second watchdog (Autonomous Watch Fix, Mobile Tactical Fallback, or HDOP-Weighted Dual Fusion within a 150 m coherence radius).
* **Remote Vision & Touch Casting (`NetworkEngine`):** Receives chunked UDP JPEG streams (`:8888`, Core 0 `VisionRX`), supports segmented scroll-rail mode and full-frame mode, and forwards touch/drag gestures back to the phone (`:8889`).
* **Native ISO/IEC 18004 QR v2-L Generator:** Computes Reed-Solomon error correction (`GF(256)`) and renders a live pairing QR code (`EXOSYS_IP:<ip>`) directly to PSRAM on the watch without external libraries.

### 3.7. Android Tactical Hub & PC JIT Forge
* **Android Companion (`ExndWallpaperStudio` / `BleCoreService`):** Hardware `MediaCodec` YUV420 frame extraction, 324-step perceptual compression ladder targeting `< 7.4 MB`, 256x256 QOI-565 placeholder compilation (`< 38 KB`), TCP `:8892` injection, and accessibility-based remote screen/touch bridge.
* **PC Forge JIT (`Numba @njit(nogil=True)`):** Two-pass OSM urban pruning (**-89% rural/ocean tile weight**), token-bucket multi-provider tile harvesting, and cluster compilation at **0.18 ms/sector**.

---

## 4. Benchmark Comparison

| Metric / Subsystem | Commercial Smartwatch (MPU) | Standard Embedded MCU | Exosys OS Architecture (ESP32-S3) |
| :--- | :--- | :--- | :--- |
| **Memory Footprint** | 1–2 GB LPDDR DRAM + MMU | 320–512 KB SRAM | **4 MB Net Quad PSRAM (Static Multiplexed Arenas)** |
| **Map Storage Strategy** | Cloud-dependent / SQLite | Millions of loose PNG/BIN files | **OSM Urban Pruning (-89%) + 32x32 `.QOI` Clusters** |
| **SD File Open Overhead** | N/A (eMMC ext4) | > 15 ms per tile (FAT32 degradation) | **1024:1 File Reduction + 8 KB Column-Major Header Cache** |
| **UI Motion & Transitions** | Dedicated GPU Compositor | Static hard-cuts / tearing | **UiMorph Z-Axis + Hardware AMOLED Shutter + Drum Scroll** |
| **Video Playback Engine** | Hardware GPU H.264 | Unfeasible / SPI bus lockup | **`.EXND` V32 in `FFat` + Delta RLE + 2x Upscaling** |
| **Autonomous A* Routing** | Offloaded to smartphone API | Out-of-Memory (RAM exhaustion) | **Destructive 2 MB VRAM Overlay (38k nodes / 75k edges)** |
| **Development Workflow** | Heavy emulator / Android SDK | Flash-wait-debug on hardware | **Dual-target PlatformIO (`twatch_ultra` + native SDL2 `pc_sim`)** |
| **Hardware BOM Cost** | > $400–$600 USD | $15–$30 USD | **< $60 USD (Full Tactical Instrument)** |

---

## 5. Target Applications & Use Cases

1. **Off-Grid Search and Rescue (SAR) & Tactical Navigation:** Zero-dependency offline cartography, multi-constellation GNSS telemetry, autonomous A* routing, and field optics/kinematics in zero-infrastructure environments.
2. **MCU-Class Edge Instrumentation:** High-refresh-rate HMI, IMU telemetry logging, and long-range RF/LoRa node control on compact dual-core microcontrollers.
3. **Next-Generation Wearable Frameworks:** Proven architectural reference (`.EXND`, `CartoEngine`, `UiMorph`) for delivering fluid 60 FPS interfaces and spatial computing on ESP32-S3, RP2350, or STM32 hardware without adding an MPU or GPU.

---

## 6. Hardware Requirements, Setup & PC Simulator Guide

### 6.1. Required Hardware (For Physical Deployment)
1. **LilyGo T-Watch Ultra (ESP32-S3):** 16 MB Flash, 8 MB Quad PSRAM (4-bit bus, 4 MB net usable), 410x502 AMOLED Touch Display, U-Blox MIA-M10Q GNSS, Bosch BMI270 IMU, AXP2101 PMU, PCF85063A RTC, DRV2605L Haptics, and SX1262 LoRa.
2. **MicroSD Card (8 GB – 32 GB):** Formatted strictly as **FAT32**.
3. **USB-C Data Cable** (not charge-only).

*(Why won't this boot on a generic $5 ESP32? `init_carto_engine()` allocates over **3.2 MB of contiguous PSRAM** at startup for map/video arenas. Any board lacking at least 4 MB of usable PSRAM will immediately panic).*

### 6.2. Step 1: Prepare the MicroSD Card
Create the following directory layout at the root of the FAT32 MicroSD card:
```text
SD_CARD_ROOT/
├── MAP/                    # Compiled Z# folders containing C_x_y.QOI clusters
├── SECTORS/                # Compiled S_x_y.HWY road graph files (+ ARTERIAL.HWY)
├── WALLPAPERS/
│   └── ANIMATED/           # AW1.exnd, AW2.exnd... differential video files
└── UI/                     # Optional: custom 256x256 placeholder.qoi
```

### 6.3. Step 2: Install VS Code & PlatformIO
You do **not** need to install libraries manually. PlatformIO resolves the ESP32-S3 toolchain and all dependencies (`lvgl`, `RadioLib`, `SdFat`, `XPowersLib`, `NimBLE`, `TJpg_Decoder`, etc.) directly from `platformio.ini`.

1. Install **[Visual Studio Code](https://code.visualstudio.com/)**.
2. Open Extensions (`Ctrl+Shift+X`), install **PlatformIO IDE**, and restart VS Code.
3. Clone and open the repository:
   ```bash
   git clone [https://github.com/TheExoned/Exosys-OS.git](https://github.com/TheExoned/Exosys-OS.git)
   ```

### 6.4. Step 3A: Flash the LilyGo T-Watch Ultra (`env:twatch_ultra`)
1. Connect the watch via USB-C.
   * *Download Mode tip:* If the port does not enumerate or flashing stalls, hold the **Crown/Boot button**, press **Reset** (or power cycle), and release the Crown button.
2. Build and upload from the PlatformIO toolbar or terminal:
   ```bash
   pio run -e twatch_ultra -t upload
   ```

### 6.5. Step 3B: Run the Native PC Simulator (`env:pc_sim`)
Exosys OS compiles natively for desktop via SDL2 + LVGL 9 using hardware HAL stubs (`src/sim/stubs/`), allowing full UI, `CartoEngine`, `ToolsEngine`, `ExoBoyEngine`, and `UiMorph` testing without flashing hardware.

1. Ensure MinGW/GCC and **SDL2** are installed and available on your `PATH` (e.g., `C:\msys64\ucrt64\bin` or `mingw64\bin` on Windows).
2. *(Optional)* Create `sd_mirror/` and `ffat_mirror/` folders at the repository root (ignored by Git) mirroring the MicroSD layout above to test real offline maps and `.EXND` wallpapers on desktop.
3. Compile and launch:
   ```bash
   pio run -e pc_sim
   ./.pio/build/pc_sim/program.exe
   ```
   * **Controls:** Mouse drag/click = Touch | `Right-Click` or `ESC` = Hardware `GPIO 0` Back button | `Trackpad / Alt + Drag` = Map Pinch-to-Zoom | `Ctrl + 0` = Reset 1:1 scale.

---

## 7. Repository Structure

```text
Exosys-OS/
├── boards/                     # Custom ESP32-S3 board definitions (LilyGo T-Watch Ultra)
├── lib/                        # Hardware-specific audio & peripheral libraries (libhelix-mp3)
├── src/
│   ├── main.cpp                # FreeRTOS SMP kernel, Hub UI, GPIO 0 ISR & display state machine
│   ├── CartoEngine.cpp/.h      # GhostMiner, QOI-565 IRAM codec, L2 Vault & Multi-Sector A*
│   ├── BackgroundEngine.cpp/.h # .EXND V32 decoder, FFat async copy, Clock HUD & TCP (:8892)
│   ├── NetworkEngine.cpp/.h    # Wi-Fi, VisionRX UDP (:8888/:8889), NimBLE radar & QR v2-L gen
│   ├── ExoBoyEngine.cpp/.h     # 50 Hz panoramic control-room framebuffer & interactive contexts
│   ├── ToolsEngine.cpp/.h      # Tactical Optics, 2-axis Clinometer, Peak-G scope & Metronome
│   ├── UiMorph.cpp/.h          # Z-Axis transitions, AMOLED brightness shutter, press feel & drum scroll
│   ├── KinEngine.cpp/.h        # BMI270 TTW, Touch Shield, 2x/6x shakes, ZUPT & haptic masking
│   ├── PowerEngine.cpp/.h      # AXP2101 PMU telemetry & thermal throttling
│   ├── TimeEngine.cpp/.h       # PCF85063A RTC sync, GNSS time lock & math-dismiss alarms
│   ├── Settings.cpp/.h         # NVS persistence & system configuration UI
│   └── sim/                    # Native desktop simulator (SDL2 + LVGL 9)
│       ├── lv_conf.h           # Simulator LVGL configuration
│       ├── sim_main.cpp        # SDL2 display/input loop & GPIO 0 emulation
│       ├── sim_wifi.cpp        # Simulated 2.4 GHz Wi-Fi scanner backend
│       └── stubs/              # Mock HAL headers (Arduino, FreeRTOS, SdFat, FFat, NimBLE, etc.)
├── support/                    # Build scripts & factory emulator hooks
├── variants/                   # Pinout & hardware variant definitions
├── .gitignore                  # Excludes .pio/, build artifacts, sd_mirror/ and ffat_mirror/
└── platformio.ini              # Dual-environment build config (twatch_ultra & pc_sim)
```

---

## 8. Licensing (Dual-License Model)

**Copyright (C) 2026 Axel Daniel Luna Carmona (TheExoned). All Rights Reserved.**

Exosys OS and its proprietary engines (`CartoEngine`, `BackgroundEngine .EXND`, `GhostMiner`, `ExoBoyEngine`, `UiMorph`) are distributed under a **Dual-Licensing Model**:

1. **Open-Source / Non-Commercial & Academic Use (GNU AGPLv3):**  
   This software is free for personal, academic, and open-source use under the terms of the **GNU Affero General Public License v3.0** (see [`LICENSE.txt`](./LICENSE.txt)). Any modification, derivative work, or network/fleet deployment must remain open-source under the exact same AGPLv3 terms and disclose its complete Corresponding Source code.
2. **Commercial & Proprietary Licensing:**  
   If you are a corporation or commercial entity wishing to integrate Exosys OS, `.EXND`, `CartoEngine`, or `UiMorph` into closed-source firmware, commercial wearables, fleet hardware, or proprietary products without AGPLv3 copyleft obligations, you must acquire a **Commercial License**.  
   *For commercial licensing inquiries, contact the author directly via GitHub [@TheExoned](https://github.com/TheExoned).*
