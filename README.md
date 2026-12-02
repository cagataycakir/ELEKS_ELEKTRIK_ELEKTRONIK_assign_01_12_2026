> **[Türkçe](README.md)** | [English](README.en.md)

# STM32F411CEU6 Yangın Algılama Sistemi

Hem STM32 hedefinde hem de yerel bilgisayarda (host PC) birebir derlenip çalıştırılabilen, HAL'dan bağımsız durum makinesi ve deterministik 1 Hz sensör simülatörü içeren taşınabilir STM32 HAL yangın algılama yazılımı.

---

## 1. Sistem Varsayımları (MCU, Bellek ve Modüller)

- **MCU ve Saat:** `STM32F411CEU6` (Cortex-M4 + `fpv4-sp-d16` FPU, `3.3 V` `VDD`/`VDDA`). Dahili `16 MHz` `HSI` → PLL (`M=8, N=84, P=/2`) ile `84 MHz` SYSCLK/APB2, `42 MHz` APB1 çevre birimi ve `84 MHz` APB1 zamanlayıcı saati üretilir (`FLASH_LATENCY_2`, harici kristal gerekmez). `NVIC_PRIORITYGROUP_4` (`TIM2` öncelik `0`, `SysTick` öncelik `15`).
- **Bellek (`STM32F411XX_FLASH.ld`):** `512 KB` Flash (`0x08000000`) ve `128 KB` SRAM (`0x20000000`, `_Min_Heap_Size = 0x200`, `_Min_Stack_Size = 0x400`). Uygulama yalnızca statik/yığın (stack) belleği kullanır (`malloc`/`free` yoktur) ve `newlib-nano` (`-specs=nano.specs`) ile bağlanır; telemetri `-u _printf_float` gerektirmemesi için tam sayı onda bir formatı kullanır.
- **Harici Modüller:**
  - Duman (`PA0`) ve sıcaklık (`PA1`) sensörlerinin `0–3.3 V` aralığında doğrusal analog çıkış (`0–100%`, `0–100°C`) ürettiği; kablo kopması/kısa devre arızalarının okumayı `< 50` (`~40 mV`, açık devre) veya `> 4050` (`~3.26 V`, kısa devre) seviyesine çektiği varsayılır.
  - `PC13` LED aktif-düşük (Black Pill dahili LED'i); `PB0` buzzer aktif-yüksek (akım GPIO sınırını aşıyorsa harici sürücü transistör ile); `PA2` reset butonu `GND`'ye bağlı normalde açık buton (dahili pull-up, aktif-düşük, 1 Hz ile örneklenir); `USART1` `3.3 V` TTL USB-UART dönüştürücüye bağlıdır.

---

## 2. Mimari ve Temel Dosyalar

- `Core/Inc|Src/fire_detector.*` — HAL'dan tamamen bağımsız durum makinesi (yalnızca `<stdint.h>`, `<stdbool.h>`, `<stddef.h>`).
- `Core/Inc|Src/sensor_sim.*` — Normal, geçici sıçrama, alarm, kilitli reset ve arıza senaryolarını kapsayan HAL'dan bağımsız 19 adımlık simülatör.
- `Core/Src/main.c` — CubeMX HAL başlatma, bloklamayan `HAL_TIM_PeriodElapsedCallback()` (yalnızca `volatile uint8_t g_tick_1s_flag` bayrağını kurar) ve `#define USE_SIMULATED_SENSORS (1U)` makrosu ile yönetilen ana döngü (`0U` yapıldığında fiziksel `ADC1` okumasına geçer).
- `tests/test_runner.c` — 98 doğrulamalı yerel birim test paketi ve 1 Hz telemetri simülatörü.

---

## 3. Çevre Birimi ve Pin Yapılandırması

| Çevre Birimi / Pin | Yapılandırma | Görev |
| :--- | :--- | :--- |
| **`TIM2`** | Dahili `84 MHz`, `PSC = 8399`, `ARR = 9999`, `TIM2_IRQn` etkin | `1 Hz` örnekleme zaman tabanı |
| **`ADC1` (`PA0`/`PA1`)** | 12-bit, `PCLK/4` (`21 MHz`), Scan Mode, Rank 1 (`IN0`) & Rank 2 (`IN1`), `84 cycles` | Duman ve sıcaklık girişleri |
| **`USART1` (`PA9`/`PA10`)** | Asenkron, `115200 8N1`, `AF7_USART1`, akış kontrolü kapalı | 1 Hz telemetri çıkışı |
| **`PC13` / `PB0` / `PA2`** | Çıkış PP (başlangıç `HIGH`) / Çıkış PP (başlangıç `LOW`) / Giriş Pull-up | LED / Buzzer / Reset butonu |
| **`PA13` / `PA14`** | `SWDIO` / `SWCLK` | Hata ayıklama ve programlama |

---

## 4. Çalışma Mantığı, Eşikler ve Telemetri

### Eşikler ve Arıza Sınırları

| Parametre | Kural / Formül |
| :--- | :--- |
| **Geçerli ADC Aralığı** | `50 <= raw <= 4050` (aralık dışı doğrudan `SYS_STATE_FAULT` üretir) |
| **Doğrusal Ölçekleme** | `smoke_pct = (raw / 4095.0f) * 100.0f`, `temp_c = (raw / 4095.0f) * 100.0f` |
| **Alarm Eşikleri** | Duman `>= 40.0%` (`raw >= 1638`) veya Sıcaklık `>= 55.0°C` (`raw >= 2253`) |
| **Debounce (Sıçrama Önleme)** | Her sensör için bağımsız `3` ardışık 1 sn ölçüm (eşik altı ilk örnekte sayaç `0` olur) |

### Durum Makinesi (`SystemState_t`)

| Durum | Çıkışlar (`PC13` LED / `PB0` Buzzer) | Geçişler |
| :--- | :--- | :--- |
| **`SYS_STATE_NORMAL`** | LED `KAPALI` / Buzzer `KAPALI` | Sensör arızası → `FAULT`; herhangi bir sensörde 3 ardışık ihlal → `ALARM` |
| **`SYS_STATE_ALARM`** | LED `AÇIK` / Buzzer `AÇIK` | Kilitlidir; yalnızca `PA2` reset butonuna basıldığında **ve** her iki sensör eşik altındayken `NORMAL` durumuna döner (arıza durumunda `FAULT` önceliklidir) |
| **`SYS_STATE_FAULT`** | LED `1 Hz Yanıp Söner` / Buzzer `KAPALI` | En yüksek önceliklidir; debounce sayaçlarını sıfırlar; her iki kanal `[50, 4050]` aralığına döndüğünde otomatik `NORMAL` olur |

### UART Telemetri Formatı (`115200 8N1`, 1 Hz)
```text
[T=0008s] SMOKE=44.0% (raw=1800) | TEMP=28.1C (raw=1150) | STATE=ALARM  | RST=0
[T=0015s] SMOKE= 0.2% (raw=  10) | TEMP=58.6C (raw=2400) | STATE=FAULT  | RST=0
```

---

## 5. Derleme, Doğrulama ve Tanılama

- **Yerel simülasyon ve testler** (çalışma dizini kökünden):
  ```bash
  gcc -Wall -Wextra -Werror -Iimplementation/Core/Inc \
      implementation/Core/Src/fire_detector.c \
      implementation/Core/Src/sensor_sim.c \
      implementation/tests/test_runner.c -o /tmp/sim_test && /tmp/sim_test
  ```
  ![Örnek Test Çıktısı](docs/test_output.png)
- **STM32 derleme ve bellek kullanımı** (`arm-none-eabi-gcc` gerektirir):
  ```bash
  cd implementation && make
  ```
  `arm-none-eabi-size` ile bölüm boyutlarını yazdırır ve `build/implementation.map` dosyasını üretir. Yüzdelik Flash/RAM ve fonksiyon bazlı yığın (stack) raporları için `Makefile` içine `-Wl,--print-memory-usage` (`LDFLAGS`) ve `-fstack-usage` (`CFLAGS`) eklenebilir.
- **Programlama (isteğe bağlı donanım):**
  ```bash
  STM32_Programmer_CLI -c port=SWD -w implementation/build/implementation.bin 0x08000000 -v -rst
  ```

---

## 6. Yapay Zeka Kullanım Beyanı

Bu projede sistem mimarisi kararları, STM32CubeMX çevre birimi/pin yapılandırması, gereksinim doğrulaması ve son kod incelemesi şahsen yapılmıştır. Taşınabilir C modüllerinin, birim testlerinin ve dokümantasyonun hazırlanmasında bir yapay zeka kodlama asistanından destek alınmış; üretilen tüm kodlar incelenmiş ve 98 doğrulamalı otomatik test paketi ile doğrulanmıştır.
