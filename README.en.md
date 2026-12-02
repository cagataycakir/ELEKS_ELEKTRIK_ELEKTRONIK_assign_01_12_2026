> [Türkçe](README.md) | **[English](README.en.md)**

# STM32F411CEU6 Fire Detection System

Portable STM32 HAL fire-detection firmware with a HAL-free core state machine and deterministic 1 Hz sensor simulator that compile and run identically on STM32 and a host PC.

---

## 1. System Assumptions (MCU, Memory & Modules)

- **MCU & Clock:** `STM32F411CEU6` (Cortex-M4 + `fpv4-sp-d16` FPU, `3.3 V` `VDD`/`VDDA`). Internal `16 MHz` `HSI` → PLL (`M=8, N=84, P=/2`) gives `84 MHz` SYSCLK/APB2, `42 MHz` APB1 peripheral, and `84 MHz` APB1 timer clock (`FLASH_LATENCY_2`, no external crystal required). `NVIC_PRIORITYGROUP_4` (`TIM2` prio `0`, `SysTick` prio `15`).
- **Memory (`STM32F411XX_FLASH.ld`):** `512 KB` Flash (`0x08000000`) and `128 KB` SRAM (`0x20000000`, `_Min_Heap_Size = 0x200`, `_Min_Stack_Size = 0x400`). Application uses static/stack memory only (zero `malloc`/`free`) and links against `newlib-nano` (`-specs=nano.specs`, integer-tenths formatting without `-u _printf_float`).
- **External Modules:**
  - Smoke (`PA0`) & temperature (`PA1`) sensors output conditioned `0–3.3 V` linear analog signals (`0–100%`, `0–100°C`); wiring faults pull readings `< 50` (`~40 mV`, open) or `> 4050` (`~3.26 V`, short).
  - `PC13` LED is active-low (Black Pill onboard LED); `PB0` buzzer is active-high (external driver stage if current exceeds GPIO rating); `PA2` reset button is normally-open to `GND` (internal pull-up, active-low, sampled at 1 Hz); `USART1` connects to a `3.3 V` TTL USB-UART adapter.

---

## 2. Architecture & Key Files

- `Core/Inc|Src/fire_detector.*` — HAL-free state machine (`<stdint.h>`, `<stdbool.h>`, `<stddef.h>` only).
- `Core/Inc|Src/sensor_sim.*` — HAL-free 19-tick scripted scenario covering normal, transient spikes, alarms, latched reset, and faults.
- `Core/Src/main.c` — CubeMX HAL init, non-blocking `HAL_TIM_PeriodElapsedCallback()` (sets only `volatile uint8_t g_tick_1s_flag`), and superloop gated by `#define USE_SIMULATED_SENSORS (1U)` (`0U` switches to physical `ADC1` polling).
- `tests/test_runner.c` — Native host unit test suite (98 assertions) and 1 Hz telemetry simulator.

---

## 3. Peripheral & Pinout Configuration

| Peripheral / Pin | Configuration | Role |
| :--- | :--- | :--- |
| **`TIM2`** | Internal `84 MHz`, `PSC = 8399`, `ARR = 9999`, `TIM2_IRQn` enabled | `1 Hz` sampling tick |
| **`ADC1` (`PA0`/`PA1`)** | 12-bit, `PCLK/4` (`21 MHz`), Scan Mode, Rank 1 (`IN0`) & Rank 2 (`IN1`), `84 cycles` | Smoke & temperature inputs |
| **`USART1` (`PA9`/`PA10`)** | Async, `115200 8N1`, `AF7_USART1`, no flow control | 1 Hz telemetry output |
| **`PC13` / `PB0` / `PA2`** | Out PP (init `HIGH`) / Out PP (init `LOW`) / In Pull-up | LED / Buzzer / Reset button |
| **`PA13` / `PA14`** | `SWDIO` / `SWCLK` | Debug & flashing |

---

## 4. Operating Logic, Thresholds & Telemetry

### Thresholds & Fault Bounds

| Parameter | Rule / Formula |
| :--- | :--- |
| **Valid ADC Range** | `50 <= raw <= 4050` (outside triggers `SYS_STATE_FAULT`) |
| **Linear Scaling** | `smoke_pct = (raw / 4095.0f) * 100.0f`, `temp_c = (raw / 4095.0f) * 100.0f` |
| **Alarm Thresholds** | Smoke `>= 40.0%` (`raw >= 1638`) or Temp `>= 55.0°C` (`raw >= 2253`) |
| **Debounce** | `3` consecutive 1 s samples per sensor independently (drops to `0` on any safe sample) |

### State Machine (`SystemState_t`)

| State | Outputs (`PC13` LED / `PB0` Buzzer) | Transitions |
| :--- | :--- | :--- |
| **`SYS_STATE_NORMAL`** | LED `OFF` / Buzzer `OFF` | Any fault → `FAULT`; 3 consecutive violations on either sensor → `ALARM` |
| **`SYS_STATE_ALARM`** | LED `ON` / Buzzer `ON` | Latched; clears to `NORMAL` only when `PA2` reset is pressed **and** both sensors are below threshold (fault overrides to `FAULT`) |
| **`SYS_STATE_FAULT`** | LED `1 Hz Toggle` / Buzzer `OFF` | Highest priority; clears debounce counters; auto-recovers to `NORMAL` once both channels return inside `[50, 4050]` |

### UART Telemetry Format (`115200 8N1`, 1 Hz)
```text
[T=0008s] SMOKE=44.0% (raw=1800) | TEMP=28.1C (raw=1150) | STATE=ALARM  | RST=0
[T=0015s] SMOKE= 0.2% (raw=  10) | TEMP=58.6C (raw=2400) | STATE=FAULT  | RST=0
```

---

## 5. Build, Verification & Diagnostics

- **Native simulation & tests** (from workspace root):
  ```bash
  gcc -Wall -Wextra -Werror -Iimplementation/Core/Inc \
      implementation/Core/Src/fire_detector.c \
      implementation/Core/Src/sensor_sim.c \
      implementation/tests/test_runner.c -o /tmp/sim_test && /tmp/sim_test
  ```
  ![Example Test Run Output](docs/test_output.png)
- **STM32 build & memory usage** (requires `arm-none-eabi-gcc`):
  ```bash
  cd implementation && make
  ```
  Prints section sizes via `arm-none-eabi-size` and writes `build/implementation.map`. Add `-Wl,--print-memory-usage` (`LDFLAGS`) and `-fstack-usage` (`CFLAGS`) in `Makefile` for percentage Flash/RAM and per-function stack reports.
- **Flashing (optional hardware):**
  ```bash
  ./STM32_Prog/bin/STM32_Programmer_CLI -c port=SWD -w implementation/build/implementation.bin 0x08000000 -v -rst
  ```

---

## 6. AI Assistance Disclosure

System architecture decisions, STM32CubeMX peripheral/pinout configuration, requirements validation, and final code review were performed by me. An AI coding assistant was used to help draft the portable C modules, unit tests, and documentation; all generated code was reviewed and verified against the 98-assertion automated test suite.
