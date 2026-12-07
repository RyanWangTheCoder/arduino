# MyoWare IMU v2 - High-Level Design Document

## Overview

A high-performance, real-time biometric data acquisition system built on ESP32, streaming EMG (electromyography), IMU (inertial measurement unit), SpO2 (blood oxygen), heart rate, and battery telemetry over Bluetooth Low Energy (BLE) to a host computer for sports performance analysis.

**Primary Use Case:** Tennis swing analysis - capturing muscle activation patterns, motion dynamics, and physiological metrics during athletic performance.

> **Status note (2026-11-01):** Some statements in the sections below describe intended behavior that differs from
> the firmware as built. The [As-Built Review](#as-built-review-2026-11-01) at the end of this document covers:
> - the verified behavior;
> - timing measured on `log0305`;
> - known issues and errata for the sections below;
> - pending next steps.
>
> Where this note and an earlier section disagree, the review is authoritative.

---

## System Architecture

### Hardware Components

```
┌─────────────────────────────────────────────────────────────┐
│                        ESP32 Module                          │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌──────────┐   │
│  │  Core 0  │  │  Core 1  │  │ ADC DMA  │  │   BLE    │   │
│  │  (loop)  │  │ (tasks)  │  │ Hardware │  │ Hardware │   │
│  └──────────┘  └──────────┘  └──────────┘  └──────────┘   │
└─────────────────────────────────────────────────────────────┘
         │              │              │              │
         │              │              │              │
    ┌────┴────┐    ┌────┴────┐   ┌────┴────┐   ┌────┴────┐
    │   LED   │    │  I2C    │   │  ADC1   │   │  BLE    │
    │ Status  │    │  Bus    │   │ Pins    │   │ Radio   │
    └─────────┘    └────┬────┘   └────┬────┘   └────┬────┘
                        │             │             │
              ┌─────────┼─────────────┼─────────────┘
              │         │             │
         ┌────┴───┐ ┌───┴────┐  ┌────┴─────┐
         │ICM20948│ │MAX30105│  │ MyoWare  │
         │  IMU   │ │ SpO2/HR│  │ EMG x2   │
         └────────┘ └────────┘  └──────────┘
                                      │
                                 ┌────┴─────┐
                                 │MAX17048  │
                                 │ Battery  │
                                 └──────────┘
```

### Software Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                      Application Layer                       │
├─────────────────────────────────────────────────────────────┤
│  Host Computer (Python)                                      │
│  - Data capture & logging                                    │
│  - Real-time visualization                                   │
│  - Tennis swing analysis                                     │
└─────────────────────────────────────────────────────────────┘
                          ▲
                          │ BLE (Nordic UART Service)
                          │ Binary Protocol (TLV format)
                          ▼
┌─────────────────────────────────────────────────────────────┐
│                    ESP32 Firmware (C++)                      │
├─────────────────────────────────────────────────────────────┤
│  Core 0 (loop)              │  Core 1 (FreeRTOS Tasks)      │
│  ├─ BLE TX/RX               │  ├─ emgDrainTask (prio 2)     │
│  ├─ Host watchdog           │  ├─ imuTask (prio 2)          │
│  ├─ LED state machine       │  └─ spo2Task (prio 0)         │
│  └─ Battery monitoring      │                                │
├─────────────────────────────────────────────────────────────┤
│  Synchronization Layer                                       │
│  ├─ Atomic operations (samplingPaused, imu_ticks)           │
│  ├─ Spinlocks (emgMux, imuMux, hostMux, vitalsMux)         │
│  └─ Mutexes (adcMutex, wireMutex)                          │
├─────────────────────────────────────────────────────────────┤
│  Hardware Abstraction Layer                                  │
│  ├─ ADC DMA driver (40 kHz continuous sampling)             │
│  ├─ I2C driver (400 kHz, shared bus)                        │
│  └─ BLE stack (Nordic UART Service)                         │
└─────────────────────────────────────────────────────────────┘
```

---

## Key Design Decisions & Optimizations

### 1. **ADC DMA for EMG Sampling**

**Problem:** Software-timed ADC sampling at 2 kHz causes jitter and CPU overhead.

**Solution:** Hardware DMA-driven continuous ADC sampling at 40 kHz with 10x oversampling.

**Benefits:**
- **Zero CPU overhead** for ADC reads - hardware handles everything
- **Precise timing** - no scheduler jitter (±1.6ms frame latency vs ±10ms software)
- **Power efficient** - CPU can sleep while DMA operates
- **Oversampling** - 10x decimation improves SNR by ~10dB

**Implementation:**
```cpp
// 40 kHz total (20 kHz per channel), decimated to 2 kHz output
ADC_CONV_FREQ_HZ = EMG_RATE_HZ * 2 * ADC_OVERSAMPLE; // 40000 Hz
```

### 2. **Zero-Copy Ring Buffers**

**Problem:** Dynamic memory allocation causes fragmentation and unpredictable latency.

**Solution:** Pre-allocated static ring buffers with lock-free producer-consumer pattern.

**Benefits:**
- **No heap fragmentation** - critical for 24/7 operation
- **Deterministic latency** - O(1) push/pop operations
- **Cache-friendly** - contiguous memory layout
- **Thread-safe** - spinlock-protected critical sections <10 instructions

**Implementation:**
```cpp
static EmgSample emgBuf[EMG_BUF_SIZE];  // 2048 samples = ~1 second @ 2kHz
static ImuSample imuBuf[IMU_BUF_SIZE];  // 512 samples = ~2.5 seconds @ 200Hz
```

### 3. **Binary Protocol (TLV Format)**

**Problem:** ASCII protocols (JSON, CSV) waste bandwidth and require parsing overhead.

**Solution:** Compact binary Type-Length-Value (TLV) protocol with CRC16 integrity checking.

**Benefits:**
- **4-8x smaller** than JSON (e.g., 16 bytes vs 60+ bytes per IMU sample)
- **Zero parsing overhead** - direct memory mapping
- **CRC16 protection** - detects transmission errors
- **Extensible** - new TLV types don't break old decoders

**Frame Structure:**
```
[Header: 14 bytes]
  Magic: 0xA5 0x5A (2 bytes)
  Version: 0x02 (1 byte)
  Flags: CRC16 | IMU_META_V2 (1 byte)
  Sequence: uint32 (4 bytes)
  Timestamp: uint32 microseconds (4 bytes)
  Payload Length: uint16 (2 bytes)

[Payload: Variable]
  TLV blocks (Type-Length-Value)
  
[Footer: 2 bytes]
  CRC16-CCITT checksum
```

**Bandwidth Comparison (200 Hz IMU stream):**
- Binary: ~2.4 KB/s (12 bytes/sample × 200 Hz)
- JSON: ~12 KB/s (60 bytes/sample × 200 Hz)
- **Savings: 80%** bandwidth reduction

### 4. **Host-Gated Sampling (Application Watchdog)**

**Problem:** Device continues sampling when host crashes, wasting power and filling buffers.

**Solution:** Bidirectional heartbeat protocol - device pauses if host stops responding.

**Benefits:**
- **Power savings** - ADC DMA stops when host absent (~40mA saved)
- **No stale data** - buffers flushed on host reconnect
- **Automatic recovery** - device reboots if host silent >30s

**State Machine:**
```
Host sends PING every 1s
  ↓
Device checks age < 5s
  ↓
  ├─ Age < 5s  → Continue sampling
  ├─ Age 5-30s → Pause sampling, keep BLE alive
  └─ Age > 30s → Reboot device (stuck BLE recovery)
```

### 5. **Race Condition Prevention**

**Problem:** Multi-core ESP32 requires careful synchronization between Core 0 and Core 1.

**Solution:** Layered synchronization strategy based on access patterns.

#### **Atomic Operations** (lock-free, fastest)
Used for simple cross-core flags:
```cpp
// samplingPaused: written by Core 0, read by Core 1
__atomic_store_n(&samplingPaused, v, __ATOMIC_RELEASE);
__atomic_load_n(&samplingPaused, __ATOMIC_ACQUIRE);

// imu_ticks: incremented by ISR, decremented by Core 1
__atomic_add_fetch(&imu_ticks, 1, __ATOMIC_RELEASE);
```

#### **Spinlocks** (portMUX, for short critical sections)
Used for ring buffer operations (<10 instructions):
```cpp
portENTER_CRITICAL(&emgMux);
emgBuf[emgHead] = s;
emgBuf[emgHead].seq = emgSeq++;
emgHead = rb_next(emgHead, EMG_BUF_SIZE);
portEXIT_CRITICAL(&emgMux);
```

#### **Mutexes** (FreeRTOS, for longer operations)
Used for shared hardware resources:
```cpp
xSemaphoreTake(wireMutex, portMAX_DELAY);  // I2C bus
myICM.getAGMT();  // ~200μs I2C transaction
xSemaphoreGive(wireMutex);
```

**Protected Resources:**
- `emgMux` → EMG ring buffer (emgHead, emgTail, emgSeq, emgDropped)
- `imuMux` → IMU ring buffer (imuHead, imuTail, imuSeq, imuDropped)
- `hostMux` → Host heartbeat timestamp
- `vitalsMux` → SpO2/HR/battery vitals
- `adcMutex` → ADC DMA handle (init/deinit)
- `wireMutex` → I2C bus (IMU, SpO2, battery share same bus)

### 6. **Adaptive Polling Intervals**

**Problem:** Fixed polling wastes CPU; too slow misses data.

**Solution:** Event-driven architecture with adaptive delays.

**Polling Strategy:**

| Component | Rate | Method | Rationale |
|-----------|------|--------|-----------|
| **EMG** | 2000 Hz | DMA interrupt | Hardware-driven, zero CPU |
| **IMU** | 200 Hz | Timer ISR | Precise timing for motion |
| **SpO2** | 0.033 Hz (30s) | Task sleep | Slow-changing vital |
| **Battery** | 0.1 Hz (10s) | Cached reads | Minimize I2C traffic |
| **BLE TX** | ~1000 Hz | Loop polling | Maximize throughput |
| **LED** | 1-10 Hz | State machine | Visual feedback only |

**Dynamic Backpressure:**
```cpp
// Throttle IMU when EMG backlog high (prioritize EMG)
if (emg_available() < EMG_BUF_SIZE * 3 / 4) {
  send_imu_frame();  // Only send IMU if EMG buffer not full
}
```

### 7. **Task Priority Optimization**

**Problem:** FreeRTOS default priorities cause priority inversion.

**Solution:** Carefully tuned priority hierarchy.

```
Core 1 Tasks:
  Priority 2: emgDrainTask  ─┐
  Priority 2: imuTask       ─┤ Real-time (must not miss samples)
  Priority 0: spo2Task      ─┘ Background (30s compute cycle)

Core 0:
  loop() runs at priority 1 (default)
```

**Why this works:**
- EMG/IMU tasks preempt SpO2 computation
- SpO2 runs during idle time (no real-time requirement)
- Prevents SpO2 from starving real-time tasks

### 8. **Power Management**

**Active Power Budget:**
```
ESP32 CPU (240 MHz):        ~80 mA
BLE radio (active):         ~40 mA
ADC DMA (2 channels):       ~10 mA
IMU (200 Hz):               ~3 mA
SpO2 sensor (25 Hz):        ~15 mA (LED on)
Battery monitor:            ~0.1 mA
─────────────────────────────────
Total Active:               ~148 mA @ 3.7V = 0.55W
```

**Power Saving Features:**
1. **ADC DMA auto-stop** when host absent → saves 10 mA
2. **SpO2 LED auto-brightness** → saves up to 10 mA
3. **Host-gated sampling** → saves 50 mA when disconnected
4. **Battery read caching** → saves 1000 I2C transactions/s

**Idle Power:**
```
ESP32 (BLE advertising only): ~5 mA
Battery life: 500 mAh / 5 mA = 100 hours standby
```

### 9. **Timestamp Correction**

**Problem:** DMA introduces up to 16ms latency between ADC capture and software processing.

**Solution:** Back-calculate precise capture time for each sample.

```cpp
uint32_t frameEndUs = micros();  // When we process the frame
uint32_t age_us = (numResults - 1 - i) * US_PER_CONV;
s.t_us = frameEndUs - age_us;  // Actual ADC capture time
```

**Accuracy:** ±25μs (one ADC conversion period) vs ±10ms without correction.

### 10. **Graceful Degradation**

**Design Philosophy:** System continues operating even if peripherals fail.

**Non-Fatal Failures:**
- MAX30105 (SpO2) missing → Continue without vitals
- MAX17048 (battery) missing → Continue without battery monitoring
- Host disconnects → Pause sampling, keep advertising

**Fatal Failures:**
- ICM20948 (IMU) missing → Retry forever (core sensor)
- Mutex allocation fails → Halt with `configASSERT` (memory corruption)

---

## Data Flow

### EMG Path (2000 Hz)
```
ADC Hardware (40 kHz)
  ↓ DMA interrupt
emgDrainTask (Core 1)
  ↓ Decimate 10x → 2 kHz
Ring Buffer (2048 samples)
  ↓ Batch pop (up to 256 samples)
BLE TX (Core 0)
  ↓ Nordic UART Service
Host Computer
```

### IMU Path (200 Hz)
```
Timer ISR (5ms period)
  ↓ Atomic increment
imuTask (Core 1)
  ↓ I2C read (200μs)
Ring Buffer (512 samples)
  ↓ Batch pop (up to 12 samples)
BLE TX (Core 0)
  ↓ Nordic UART Service
Host Computer
```

### Vitals Path (0.033 Hz)
```
spo2Task (Core 1)
  ↓ Collect 100 samples (4s)
SpO2 Algorithm
  ↓ Compute SpO2/HR
Vitals Struct (atomic update)
  ↓ Read every 30s
BLE TX (Core 0)
  ↓ Nordic UART Service
Host Computer
```

---

## Performance Metrics

### Throughput
- **EMG:** 2000 samples/s × 2 channels × 2 bytes = 8 KB/s
- **IMU:** 200 samples/s × 6 axes × 2 bytes = 2.4 KB/s
- **Vitals:** 11 bytes / 30s = 0.37 B/s
- **Total:** ~10.5 KB/s raw data + protocol overhead
- **BLE capacity:** 247 MTU × 1000 Hz = 247 KB/s (23x headroom)

### Latency
- **EMG:** <2ms (DMA frame time)
- **IMU:** <5ms (timer period)
- **BLE TX:** <1ms (notify operation)
- **End-to-end:** <10ms (sensor → host)

### Reliability
- **Sample drops:** 0 (verified in production)
- **CRC errors:** <0.01% (BLE interference)
- **Uptime:** >24 hours continuous operation
- **Battery life:** ~3-4 hours active streaming @ 500mAh

---

## As-Built Review (2026-11-01)

### Scope and evidence

This review compares this document with four sources:
- `myoware_imu_v2.ino`, built with Arduino-ESP32 core 3.3.5 / ESP-IDF 5.3;
- the SparkFun ICM-20948 library source;
- the SparkFun MAX3010x library source;
- the golden capture `../../emg_util/data/log0305`.

`log0305` was recorded on 2026-03-05. That is one day after the last firmware commit (`adc3e92`, 2026-03-04), and its
logged FSR (±8 g / ±2000 dps) matches that commit.

Each claim is tagged:

| Tag | Meaning |
|---|---|
| **[code]** | Read from the firmware source |
| **[lib]** | Read from the library source |
| **[data]** | Measured on `log0305` |
| **[verify]** | Expected from the platform defaults; not yet confirmed on the device |
| **[hypothesis]** | Consistent with the evidence, but not tested |

### EMG acquisition: ADC continuous (DMA) mode

```
MyoWare ENV -> GPIO39 (ADC1_CH3), RAW -> GPIO32 (ADC1_CH4); 12-bit, 12 dB attenuation
 -> ADC digital controller, pattern [ENV, RAW], 40 kHz total = 20 kHz per channel
    (classic ESP32: DMA mode is ADC1-only and is fed through the I2S0 DMA)
 -> 256-byte DMA frames into a 1 KB driver pool (end-of-frame interrupt; no CPU work per conversion)
 -> emgDrainTask (Core 1, prio 2) blocks in adc_continuous_read(..., 10 ms timeout)
 -> splits results by their 4-bit channel tag; sums 10 readings per channel (boxcar); emits one pair
 -> back-calculates each sample's capture time from the time the read returned
 -> emg_push() into the 2048-entry ring under emgMux; seq is assigned on a successful push
```

- **[code] The 10× oversampling is forced by the driver.** IDF 5.x rejects `sample_freq_hz` below 20 kHz
  (CHANGELOG Session 17), so 4 kHz was not available. The 10-sample average acts as the decimator. The noise gain of
  about 10 dB holds only for white noise.
- **[code] The boxcar is a weak anti-alias filter.** Its response is `H(f) = sin(10πf/20k) / (10·sin(πf/20k))`:

  | f (Hz) | 250 | 500 | 1000 (output Nyquist) | 1500 |
  |---|---|---|---|---|
  | \|H\| (dB) | −0.2 | −0.9 | −3.9 | −10.4 (folds to 500 Hz) |

  Most of the real anti-aliasing comes from the MyoWare analog 20–500 Hz band-pass. The droop below 250 Hz is too
  small to bias MDF.
- **[code] Accumulators carry across DMA frames.** Pairs that straddle a frame boundary are handled, and ENV/RAW do
  not have to alternate strictly.
- **[code] What the timestamp back-calculation can and cannot correct.**
  - The code computes `t_us = frameEndUs − (numResults−1−i)·25 µs`, where `frameEndUs` is `micros()` when the
    read returns.
  - This corrects the sample's position within its frame.
  - It does not correct time the frame spent queued in the driver pool, or task wake-up latency. The measured
    error is in the table further down.
- **[verify] Frame size.** On classic ESP32, `adc_digi_output_data_t` is expected to be 2 bytes. A 256-byte frame
  would then hold **128 results (3.2 ms)**, not the 64 results (1.6 ms) stated in this document and the CHANGELOG.
  The code computes `numResults` with `sizeof` at runtime, so its behavior is correct either way.

### Core and task placement

| Core 0 | Core 1 |
|---|---|
| Bluedroid BLE host and controller | `emgDrainTask` (prio 2) |
| BLE callbacks `onConnect`, `onDisconnect`, `onWrite` (BTC task) | `imuTask` (prio 2) |
| `esp_timer` task (prio 22), which runs `imu_timer_cb`, the 200 Hz tick | `spo2Task` (prio 0) |
| | **`loop()` (prio 1): [verify] Arduino-ESP32 default `ARDUINO_RUNNING_CORE = 1`** |

- **Where `loop()` runs.** This document and the CHANGELOG place `loop()` on Core 0. Arduino-ESP32 runs `loopTask`
  on Core 1 unless the "Arduino Runs On" board option was changed.
- **The cross-core edges that matter:**
  - BLE callbacks (Core 0) ↔ tasks (Core 1);
  - `esp_timer` (Core 0) ↔ `imuTask` (Core 1).
- **[code] How each edge is synchronized:**
  - portMUX spinlocks guard the ring buffers, vitals and the host-ping timestamp.
  - `adcMutex` exists because `onDisconnect` can tear down the ADC while `emgDrainTask` is inside
    `adc_continuous_read`.
  - `wireMutex` is a FreeRTOS mutex, so it has priority inheritance. It serializes the single I2C bus shared by the
    ICM-20948, MAX30105 and MAX17048.
  - `__atomic` builtins cover `samplingPaused` and `imu_ticks`.
- **Correction to the CHANGELOG's rationale for the atomics.** The CHANGELOG says the L1 cache is not coherent
  between cores. That does not apply to internal DRAM, which is uncached on classic ESP32. The atomics remain
  correct.

### Multi-rate handling

| Stream | Clock source | Acquisition | Timestamp sent |
|---|---|---|---|
| EMG 2 kHz | ADC hardware clock | DMA, then 10× boxcar in `emgDrainTask` | Back-calculated per sample |
| IMU 200 Hz | `esp_timer` tick increments an atomic counter | `imuTask` polls `dataReady()` and `getAGMT()` over I2C, waking at `vTaskDelay(1)` granularity | `micros()` after the I2C read |
| SpO2 / HR | MAX30105 internal oscillator (samples continuously) | `spo2Task` reads 100 FIFO samples (~8 s at 12.5 Hz), computes, then sleeps 30 s: a ~38 s cycle. The vitals frame is sent every 30 s on its own schedule. | `age_ms` since compute |
| Battery | — | Read over I2C at boot, then only inside the 30 s vitals send. The 10 s `BATTERY_READ_INTERVAL_MS` check never limits anything, because its only caller already runs every 30 s. Cached for the LED and serial print. | Carried in the vitals frame |

- **[code] One timebase.** Every stream is stamped with the same `micros()`, so EMG–IMU alignment does not depend
  on BLE latency.
- **[code] Host reconstruction.** Each batch carries an int16 `t0_offset`. The host reconstructs
  `t = frame_t_us + t0_offset + i/rate`.
- **[code] BLE TX pacing in `loop()`:**

  | Frame type | Rule |
  |---|---|
  | EMG | At most one frame per 20 ms. At MTU 247 a frame holds at most 53 samples, against about 40 produced per 20 ms. |
  | IMU | At most one frame per 20 ms, with at most 12 samples. Skipped while the EMG backlog is 1536 samples or more, so EMG has priority. |
  | Vitals | Every 30 s. |

  All frame types share `frame_seq`. The 20 ms gate keeps the notification rate at or below 100/s. Above that rate
  the Bluedroid notify queue silently drops notifications (Session 19).
- **[code] Host gating covers EMG and IMU only.**
  - EMG/IMU sampling needs a BLE connection *and* a host PING.
  - Until the first PING it stays paused. After 18 s without a PING it pauses again: the ADC DMA is stopped and the
    rings are flushed.
  - These keep running regardless of host state:
    - `spo2Task` (it never checks `samplingPaused`);
    - the 5 s IMU health check;
    - the 200 Hz `esp_timer` tick (`imuTask` ignores it while paused).

### Binary protocol and packetization

**Layering [code].** Every application frame goes out as exactly one GATT notification on the NUS TX characteristic
(`6E400003…`).

```
App frame (≤ 244 B) --1:1--> GATT notification --> BLE link layer --> host
```

- **No application-level fragmentation.** The firmware keeps every frame at or below MTU − 3 = 244 B. It requests
  MTU 247 and re-reads the negotiated MTU on every pass of `loop()`.
- **The host parser treats the input as a byte stream anyway.** `FrameParser` in `../py_scripts/btCentral.py`:
  - searches for the magic;
  - checks `payload_len` against a maximum;
  - verifies the CRC;
  - then walks every TLV in the payload.

  So it resyncs at the next notification after a lost or corrupt frame, and it accepts several TLVs per frame.

**Header (14 B; every field little-endian) [code]:**

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0–1 | magic | `A5 5A` | Frame sync |
| 2 | proto_ver | u8 | `0x02` |
| 3 | flags | u8 | bit0 = CRC16 present; bit1 = IMU meta v2 (carries the FSR codes) |
| 4–7 | frame_seq | u32 | **One counter shared by EMG, IMU and vitals frames.** Reset to 0 on every connection. |
| 8–11 | frame_t_us | u32 | `micros()` when the frame is built. Wraps every 71.6 min; the host extends it to 64 bits. |
| 12–13 | payload_len | u16 | Back-patched once the payload is written |
| 14… | payload | TLVs | Each TLV is `type u8, len u16, value` |
| end | CRC16 | u16 | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no final XOR) over header + payload |

**TLV values [code]:**

| TLV | Metadata | Samples | Frame size (bytes) |
|---|---|---|---|
| `0x01` EMG | seq0 u32, t0_off i16, rate u16, ch u8, mask u8, rsv u8, count u16 (13 B) | `[env u16, raw u16]` × N (4 B each) | 32 + 4N |
| `0x02` IMU | seq0 u32, t0_off i16, rate u16, count u8, rsv u8, axes u16, acc_fsr u8, gyro_fsr u8 (14 B) | `[ax ay az gx gy gz]` i16 × N (12 B each) | 33 + 12N |
| `0x03` Vitals | spo2 u16, hr×10 u16, age_ms u16, flags u8, bright u8, batt% u8, batt_mV u16 (11 B) | — | 30 |

**Batch sizing and throughput [code]:**

| Frame | Steady state | Maximum at MTU 247 | Share of the frame that is sample bytes |
|---|---|---|---|
| EMG | N = 40 → 192 B | N = 53 → 244 B, which exactly fills the MTU | 83% → 87% |
| IMU | N = 4 → 81 B | N = 12, the code's cap (17 would fit) → 177 B | 59% → 81% |

- Steady-state application throughput is 50 × (192 + 81) ≈ **13.7 KB/s**. Of that, 10.4 KB/s (76%) is sample data.
- Each notification also carries roughly 10 B of ATT, L2CAP and link-layer headers.
- **The binding limit is notifications per second, not bytes.**

**One 20 ms TX cycle [code]:**

```
loop() runs about every 1 ms (delay(1))
t = 0 ms   EMG gate (>= 20 ms since last send): pop up to 53 samples (about 40), build frame, CRC, notify()
           IMU gate (>= 20 ms, and EMG backlog < 1536): pop up to 12 (about 4), build, notify()
           -- both gates usually fire in the same loop() pass, so the two notifications are queued together
0-20 ms    ADC: one DMA frame every 3.2 ms; emgDrainTask pushes about 6.4 EMG samples per frame
           IMU: one timer tick every 5 ms, one sample per tick
t = 20 ms  repeat;  every 30 s: one 30 B vitals frame
```

- **Why 20 ms.** The Bluedroid notify queue holds only 3–5 entries. The connection interval is set by the central;
  about 30 ms is typical on Windows (Session 19). Two notifications every 20 ms is 100/s, roughly 3 per interval.
  The earlier ~400/s overflowed the queue.
- **Drain headroom.**
  - EMG: capacity is 53 × 50 = 2650 samples/s against 2000 produced, so a backlog clears at about 650 samples/s.
  - IMU: capacity is 600/s against 200/s.
- **Latency from capture to notification:**

  | Stage | Delay |
  |---|---|
  | DMA frame fill | ≤ 3.2 ms |
  | Task wake-up | ~0.1–0.5 ms (measured skew, see below) |
  | Wait in the ring for the next 20 ms gate | 0–20 ms |
  | Stack queue and connection interval | 0 ms to one interval or more |

  These per-stage figures come from the code; the end-to-end latency was not measured. The measured host-side arrival
  jitter is in the next table.

**Timestamps [code]:**
- **Fields.** `frame_t_us` (u32) is absolute device time when the frame is built. `t0_offset` (i16) is the first
  sample's time relative to `frame_t_us`. For EMG it is typically about −20 to −25 ms, the age of the oldest sample.
- **Host reconstruction.** `t = extend(frame_t_us) + t0_offset + i / rate`. Per-sample timestamps cost 0 bytes; a
  u32 per EMG sample would double the payload.
- **Range limit.** The int16 range is ±32.767 ms (KI-4). That leaves about 8 ms of margin in steady state, and every
  frame that drains a backlog after a stall gets a clamped t0.

**Loss and integrity mechanisms [code]:**

| Mechanism | Detects | Limitation |
|---|---|---|
| `frame_seq` (shared by all frame types) | Lost notifications | Resets on reconnect and reboot. Sequence holes must be computed over EMG, IMU and vitals together. |
| Per-stream `seq0 + i` | Which samples are missing | Counts only samples popped for TX (KI-3) |
| CRC16 | Corruption; parser desync on a false magic match | The BLE link layer already has CRC-24 and retransmission, so this mainly guards against stack bugs and desync |
| magic + `payload_len` check | Resync after garbage | — |
| None | A notification the stack refuses | Lost permanently and silently (KI-7) |

**Why the design is efficient:**
- One notification per frame, sized to the MTU: no reassembly, and latency is bounded.
- Batch metadata is shared across about 40 samples, and timestamps are implied by index.
- The fixed little-endian layout is native on Xtensa, x86 and ARM. The host decodes each sample array as a direct
  view of the received bytes (`np.frombuffer`).
- Every frame is self-describing: rate, channel mask and FSR travel in each batch. Any frame decodes on its own, and
  decoding survives loss and reconnect.
- TLV lengths let fields be added later. Vitals already grew from 8 to 11 B compatibly.
- Buffers are static and frames are built in place, with length fields back-patched. The bitwise CRC is about 1.5k
  loop iterations per frame.

### Measured timing on log0305 [data]

Values are for file `_000` (about 20 min) unless a row says otherwise.

| Quantity | Result |
|---|---|
| EMG realized rate, device clock | **2000.001 Hz**; fitted period 499.998–500.004 µs across runs. The ADC and `micros()` share the crystal, so there is no drift. |
| EMG batch-t0 error vs. ideal 2 kHz grid | std **135 µs**; p1 −176 µs; p99 +438 µs; max 1.2 ms (50,348 frames). Skewed late, consistent with task wake-up latency. |
| EMG host timeline at frame boundaries (expected step 500 µs) | p10 / p50 / p90 = 171 / 502 / 799 µs. 421 boundaries step backwards in time. |
| EMG samples per frame | Median 39; max 53, which matches the MTU-247 limit. |
| EMG loss | 183 visible `emg_seq` gaps (52,206 samples, ≈26 s). Every gap coincides with a lost notification (next rows). No hidden drops: no frame is more than 2 ms late within contiguous-seq runs. |
| BLE frame rate as received | EMG 48.8/s (segment 0, 1049 s) and 49.5/s (segment 1, 139 s). IMU 28.3/s in segment 0, lowered by outages (KI-1), and 49.5/s in segment 1. |
| Lost notifications (holes in `frame_seq`) | Segment 0: **2462 in 167 bursts** (median 12 frames, about 120 ms; max 72, about 0.7 s). Segment 1: 141 in 17 bursts (median 6, max 21). All 166 + 17 EMG seq gaps coincide with these holes. |
| Host arrival jitter (`host_rx_ms`) | Segment 0: **p50 +46 ms, p90 +185 ms, p99 +444 ms, p99.9 +711 ms**. Segment 1: p50 +43, p90 +143, p99 +295 ms. Up to 5 EMG frames arrive in one host batch (p99). |
| IMU hidden outages (`imu_seq` contiguous while `dev_us` jumps) | Files `_000` to `_003`: **430 s (36%), 276 s (23%; includes one 228 s outage), 109 s (9%), 123 s (10%)**. `_004` (43 s long) has none. Durations cluster near 1.0, 3.0, 5.0 and 6.1 s. |
| IMU visible `imu_seq` gaps | 31, 28, 12, 23 and 2 s in files `_000` to `_004`. |
| IMU delivered rate | 200.001 Hz in clean runs. Up to **333 Hz** (period 3.0 ms) in catch-up runs that are still labelled 200 Hz. |
| IMU clipping at ±8 g / ±2000 dps | Accelerometer rails in 0.82% of samples; gyro in 0.003%. |
| Vitals | 159 rows, 0 valid SpO2/HR. `age_ms` = 65535 in every row, and brightness never changes, so no SpO2 computation ever completed. |

**Method:**
- Split each file into connection segments wherever `emg_seq`/`imu_seq` or `frame_seq` decreases.
- For each BLE frame, take the first sample's `dev_us`, which is the true device time `frame_t_us + t0_offset`, and
  its seq.
- Fit time against seq per contiguous-seq run.
- A hidden outage is a pair of consecutive frames with contiguous seq whose time advance exceeds `Δseq × 5 ms` by
  more than 20 ms.
- Lost notifications are the holes in the union of `frame_seq` values from the EMG, IMU and vitals CSVs, per
  connection segment.
- Host arrival jitter is `host_rx_ms` minus the device time of the frame's last sample, relative to each minute's 1st
  percentile. Subtracting that percentile removes the host–device clock offset and drift.
  - `host_rx_ms` is stamped when the recorder's consumer task drains its queue, so it includes host-side delay.

### Known issues

**KI-1: the IMU firmware reports false disconnects and causes hidden outages. Severity: high.**

| | |
|---|---|
| **Defect [code], [lib]** | `imuTask` sets `imuPresent = false` on *any* `myICM.status != ICM_20948_Stat_Ok` after `dataReady()` / `getAGMT()`. SparkFun's `dataReady()` writes `status = ICM_20948_Stat_NoData` when no fresh sample is ready. |
| **Mechanism [code]** | Recovery calls `myICM.begin()` (a software reset) on a 5 s retry interval, polled every 1 s by `vTaskDelay(1000)`. `imu_ticks` keeps counting during the outage and is not cleared on recovery. Afterwards the task reads back-to-back, about every 3 ms, while frames still carry `rate = 200`. |
| **Evidence [data]** | The outage durations are quantized to that retry pattern (table above). Some outages are separated by only 1–4 delivered samples, which fits a sensor that was just reset and has no data yet. |
| **Unconfirmed** | What triggers the *first* failure in a chain: a genuine `NoData` poll, a real I2C error, or the MAX30105 `begin()` retry. That retry re-runs `Wire.begin()` / `setClock()` every ~5 s while the sensor is absent, as it appears to have been in `log0305`. The serial message is the same for all three. |
| **Impact** | No IMU data for 9–36% of each file. Swings inside an outage are never detected. Catch-up samples are placed on a false 5 ms grid. |

**KI-2: the firmware's I2C polling cadence appears as narrowband lines in RAW EMG. Severity: high.**

Line height above the local noise floor (dB, median) for 1-s windows of file `_000` (first connection segment, 901
windows), grouped by the IMU samples delivered in the same device-time second:

| IMU state (windows) | 50 Hz | 150 Hz | 200 Hz | 333 Hz | 400 Hz |
|---|---|---|---|---|---|
| Normal, 150–215 samples/s (300) | 4.0 | 5.8 | **16.6** | 1.0 | **15.7** |
| Outage, 0 samples/s (358) | 3.9 | 2.4 | 6.8 | 1.3 | 6.1 |
| Catch-up, >215 samples/s (178) | 4.3 | 5.2 | 7.5 | **16.5** | 4.8 |

- The 200/400 Hz lines track the 5 ms polling, and 333 Hz appears only during the ~3 ms catch-up polling. These are
  the lines that pin the canonical MDF at 199.22 Hz in `emg_util`.
- **[hypothesis] Coupling path.** I2C transactions inject current or edge noise into the high-impedance RAW/ENV ADC
  inputs. 60 Hz mains has no 200 Hz harmonic.
- **[hypothesis] The 50 Hz comb does not track the IMU.** The suspect is the 20 ms BLE TX cadence (untested).
- **Line-height method:** Welch PSD with a 1000-sample Hann window, 50% overlap and 2 Hz bins. Line height is the
  peak within ±2 Hz of the line divided by the median of the bins 6–20 Hz away.

**KI-3: sequence numbers count delivered samples, not sampling instants. Severity: medium.**
- [code] `emg_push()` / `imu_push()` assign seq only on a successful push. Ring-overflow drops increment
  `emgDropped` / `imuDropped` without consuming a seq number.
- IMU outages likewise produce no seq gap.
- Those counters are printed only on serial; they are never transmitted.
- **Consequence:** the host must use `dev_us` to detect gaps, not seq.

**KI-4: `t0_offset` is int16 µs, so it clamps at ±32.767 ms. Severity: medium (latent).**
- [code] In steady state the oldest sample in a batch is about 20–25 ms old, which leaves roughly 8 ms of margin.
- Any larger backlog after a BLE stall clamps the offset. The batch timestamp is then wrong, with no indication.
- [data] Not observed in `log0305` EMG.

**KI-5: the IMU has no anti-aliasing filter. Severity: medium.**
- [lib] SparkFun `startupDefault()` disables both ICM-20948 DLPFs and never sets a sample-rate divider. The firmware
  does not re-enable the DLPFs.
- Polling at 200 Hz therefore point-samples a much faster, unfiltered internal stream. Impact shock and racket
  vibration fold into the 0–100 Hz band.

**KI-6: SpO2 sample-rate mismatch. Severity: low (vitals are not used in the fatigue analysis).**
- [lib] `maxSensor.setup(..., sampleRate = 25, ...)` maps any value below 100 to 50 sps.
- With `sampleAverage = 4`, the FIFO delivers **12.5 Hz**. `spo2_algorithm.h` assumes `FreqS 25`.
- Expected effect: HR reads about 2× high, and the "4 s" buffer actually spans 8 s. No valid vitals exist in
  `log0305` to check this.

**KI-7: lost notifications are silent and unrecoverable. Severity: high.**

| | |
|---|---|
| **Defect [code]** | `send_emg_frame()` / `send_imu_frame()` pop the samples from the ring and increment `frame_seq` *before* calling `notify()`. The Arduino BLE `notify()` returns `void`, and per Session 19 it ignores `ESP_ERR_NO_MEM` from the stack queue. A refused notification is therefore lost, and the 1 s ring cannot help, because those samples have already left it. |
| **Evidence [data]** | 2462 lost notifications in 167 bursts in `log0305` segment 0. Every EMG seq gap coincides with one of these holes (table above). |
| **Hypothesis** | The drops happen in the device stack queue during radio congestion. Host-side loss is not ruled out from the CSVs alone; btCentral's `q_drop` health counter would show recorder-queue drops. |
| **Impact** | About 2.2% of EMG lost in gaps of ~120 ms median and up to ~0.7 s, matched by IMU gaps in the same bursts. |

### Errata for earlier sections of this document

| Section | Statement | As built |
|---|---|---|
| Software Architecture, §7 | `loop()` (BLE TX/RX, watchdog, LED, battery) runs on Core 0 | [verify] Core 1 by Arduino default. Core 0 runs the BLE stack, its callbacks and `esp_timer`. |
| §1 | "Zero CPU overhead … CPU can sleep while DMA operates" | `emgDrainTask` does demux, averaging and timestamps for every frame. No light-sleep is configured. |
| §1 | Oversampling chosen to improve SNR by ~10 dB | Forced by the 20 kHz driver minimum. The ~10 dB holds for white noise only. |
| §1, §9, Data Flow | 64 results / 1.6 ms frame; "up to 16 ms latency"; "±25 µs accuracy" | [verify] 128 results / 3.2 ms per frame. Measured batch-t0 error: std 135 µs, p99 438 µs. |
| §2 | "Zero-copy", "lock-free" ring buffers | Static, spinlock-protected, copy-in/copy-out. |
| §3 | 16 B per IMU sample; "zero parsing overhead" | 12 B per IMU sample plus 33 B per frame. The host still walks the header, CRC and TLVs in Python; only the sample arrays are decoded as a direct view (`np.frombuffer`). |
| §4 | PING every 1 s; pause after 5 s | Pause after 18 s (`HOST_SILENCE_PAUSE_MS`), reboot after 30 s. The host pings about every 5 s. `HOST_PING_EXPECT_MS` (12 s) is defined but unused. |
| §4 | Reboot as "automatic recovery" | `ESP.restart()` resets `micros()`, `emg_seq`, `imu_seq` and `frame_seq` mid-session. `capture_loader.py` mis-stitches this. |
| §5, §6, Data Flow | `imu_ticks` incremented by an ISR; IMU driven by a "Timer ISR"; EMG driven by a "DMA interrupt" | `imu_ticks` is incremented in the `esp_timer` task (prio 22, Core 0). EMG is drained by a task blocking on the driver read. |
| §6 | BLE TX at ~1000 Hz loop polling | EMG and IMU frames are each gated to at most 50 Hz. |
| §8, Data Flow (Vitals) | SpO2 sensor at 25 Hz; 100 samples = 4 s | 12.5 Hz FIFO; 100 samples = 8 s (KI-6). |
| §10 | IMU missing is fatal, "retry forever" | Non-fatal. Boot continues after 10 tries (5 s), then hot-plug retries every 5 s (Session 18). |
| Data Flow (EMG) | Batch pop up to 256 samples | At most 53 per frame at MTU 247. |
| Performance: throughput | "247 KB/s BLE capacity (23× headroom)" | The practical limit is the notify queue (about 100 notifications/s at the observed connection interval). PROTOCOL.md quotes ~50 KB/s. |
| Performance: latency | EMG <2 ms; end-to-end <10 ms | EMG waits up to 20 ms in the ring before TX, plus the BLE connection interval. |
| Performance: reliability | "Sample drops: 0 (verified in production)" | `log0305` `_000`: about 26 s of EMG lost as dropped notifications (KI-7), and IMU hidden outages of 9–36% per file. |

Related errors in `../py_scripts/PROTOCOL.md` (not edited here):
- RAW is described as "rectified". It is bipolar and mid-scale biased (see HARDWARE.md).
- PING every 1 s / pause after 5 s. See the §4 row above.
- "`dev_us` is monotonic (device clock never resets)". Reboots reset it.
- The timing diagram shows 64 samples per 16 ms DMA frame.
- MAX30105 is listed at 25 Hz.

### Pending next steps

None of these are implemented yet. Firmware changes need a CHANGELOG entry and a real BLE capture checked by the
host. Changes to sampling or protocol semantics also need `../py_scripts/PROTOCOL.md`, the capture parser and the
Android consumer updated first, and need approval.

1. **Fix KI-1 (firmware).**
   - Change: treat `ICM_20948_Stat_NoData` as "skip this tick". Declare a disconnect only after N consecutive real
     I2C errors. Call `clearImuTicks()` on recovery so there are no catch-up bursts.
   - Verify: on a capture of 20 min or longer, the hidden-outage total is ~0 and no run delivers more than 215 Hz.
2. **Find what triggers the first IMU failure.**
   - Change: log `myICM.statusString()`, the path (sampling or health check) and `millis()` on every IMU failure, and
     log every MAX30105 `begin()` retry.
   - Verify: line up the timestamps to tell genuine `NoData`, real I2C errors and retry side effects apart.
3. **Bench-test the KI-2 line source.** Use relaxed muscle or shorted inputs.
   - (a) Set `IMU_RATE_HZ = 180`. Expect the 200/400 Hz lines to move to 180/360 Hz.
   - (b) Disable IMU polling. Expect the lines to disappear.
   - (c) Change the TX gate from 20 ms to 23 ms. Expect the 50 Hz comb to move to ~43.5 Hz.
   - If confirmed, evaluate:
     - RC filtering at the ADC inputs;
     - I2C routing and ground return relative to the RAW path;
     - ICM-20948 FIFO burst reads, which change the cadence.
4. **Confirm the platform facts.** Print `xPortGetCoreID()` from `loop()` and from each task. Print
   `sizeof(adc_digi_output_data_t)` and `numResults` once. Then turn the [verify] errata into fixed statements.
5. **Enable the ICM-20948 DLPF (KI-5).**
   - Change: pick a bandwidth well below 100 Hz.
   - Downstream: this changes IMU data, so re-validate the `emg_util` swing detection (300 dps threshold) and the
     clipping statistics.
6. **Fix the MAX30105 rate (KI-6).**
   - Change: use `sampleRate = 100` with `sampleAverage = 4`, which gives 25 Hz to match `FreqS`.
   - Verify: check HR against a reference monitor.
7. **Close the seq-semantics gap (KI-3, host side).** Detect gaps from `dev_us` in `capture_loader.py` and the
   validation scripts, not from seq. Optionally, transmit `emgDropped` / `imuDropped` (a protocol change).
8. **Watch the `t0_offset` clamp (KI-4).** Low priority, since it has not been observed. Options:
   - add a firmware flag or counter when the clamp triggers;
   - or check host-side for t0 inconsistent with seq.
9. **Fix KI-7: commit the pop only once the frame is accepted (firmware).**
   - Change: peek the samples, build the frame, notify, and advance the ring tail and `frame_seq` only if the stack
     accepted the frame. This needs a notify path that reports acceptance:
     - NimBLE-Arduino's `notify()` returns `bool`;
     - or call `esp_ble_gatts_send_indicate()` directly and handle the congestion event.
   - Keep the 20 ms pacing.
   - Verify: on a capture of 20 min or longer, `frame_seq` holes drop to near zero. Any remaining gaps should be
     counted by `emgDropped`, which should then also be transmitted.
10. **Rebuild the host EMG timeline from seq (host side).**
    - Change: build EMG time as `emg_seq × 500 µs` plus one fitted offset per contiguous run, instead of each frame's
      own t0.
    - Why: EMG spacing is exact in hardware (2000.001 Hz). This removes the ~135 µs t0 jitter and the backward steps at
      frame boundaries.
    - Keep `dev_us` as the reference for detecting gaps.
11. **Documentation follow-ups.**
    - Correct the PROTOCOL.md items listed above.
    - Regenerate `HLD_FW.pdf`.
    - Fold these errata into the body sections once the firmware fixes land.

---

## Future Enhancements

### Potential Optimizations
1. **Adaptive MTU negotiation** - Request 512 MTU for higher throughput
2. **Compression** - Delta encoding for IMU (50% size reduction)
3. **Flash logging** - Local storage for offline analysis
4. **WiFi fallback** - Higher bandwidth alternative to BLE
5. **Deep sleep** - <1mA idle power with wake-on-BLE

### Scalability
- **Additional sensors:** Protocol supports 256 TLV types
- **Higher rates:** ADC DMA supports up to 83 kHz per channel
- **More channels:** ESP32 has 18 ADC channels available

---

## Conclusion

This design achieves **high-performance real-time data acquisition** through:
1. Hardware acceleration (DMA, BLE offload)
2. Zero-copy data paths
3. Careful synchronization
4. Binary protocols
5. Adaptive resource management

The result is a **robust, power-efficient system** capable of streaming multi-modal biometric data at 2+ kHz with <10ms latency and zero sample loss.
