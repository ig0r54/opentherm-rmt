# opentherm-rmt

OpenTherm **master** driver for ESP-IDF implemented on the ESP **RMT**
peripheral. Manchester encoding and decoding are performed by hardware timers,
so a master frame can not be stretched by an interrupt, Wi-Fi work or a busy
FreeRTOS scheduler.

The repository is a ready-to-use standalone ESP-IDF component. It does not
depend on any other OpenTherm component: the API, message identifiers and all
`esp_ot_*` helpers live in `include/opentherm_rmt.h`.

- ESP-IDF: >= 5.2
- Chips: any ESP32 family chip with the RMT driver (ESP32, ESP32-S2/S3,
  ESP32-C2/C3/C5/C6, ESP32-H2, ...)
- License: MIT

## Why RMT

A classic software ("bit-bang") OpenTherm master shifts a 34-bit frame with
`ets_delay_us(500)`. Any interrupt landing inside those ~34 ms stretches one
bit and the boiler silently drops the malformed frame. With RMT:

- TX frames are generated from a hardware symbol table, so the frame shape does
  not depend on CPU load;
- RX returns per-pulse durations instead of a single "750 us passed" decision,
  so the driver can report real timing and a diagnostic bit dump.

## Features

- OpenTherm master (the shared API also has a slave reply path).
- Hardware Manchester TX/RX through the RMT peripheral.
- Full protocol helper set: build/parse requests and responses, status flags,
  temperatures, faults, setpoints, min/max bounds, slave configuration.
- Transport diagnostics: last request/response, timings, RX bit count, TX echo
  edge count, timeout/invalid counters.
- RX pulse dump and duration statistics for field debugging:
  `esp_ot_rmt_dump_last_rx()`, `esp_ot_rmt_get_last_rx_stats()`.

## Installation

### Option 1 — git dependency (recommended)

In your application `main/idf_component.yml`:

```yaml
dependencies:
  ig0r54/opentherm_rmt:
    git: https://github.com/ig0r54/opentherm-rmt.git
```

Then list the component in `main/CMakeLists.txt`:

```cmake
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES opentherm-rmt)
```

The component is not published to the component registry; use the git URL
above (or one of the other options).

### Option 2 — local checkout

Clone the repository next to your project and add it as an extra component
directory in the top-level `CMakeLists.txt` (before `project()`):

```cmake
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../opentherm-rmt")
```

or point to it explicitly:

```cmake
list(APPEND EXTRA_COMPONENT_DIRS "$ENV{OPENTHERM_RMT_PATH}")
```

**Important:** the component name is derived from the directory name, so a
checkout must be named `opentherm-rmt` (with a hyphen), otherwise the
`PRIV_REQUIRES` name will not match.

### Option 3 — as a git submodule

```bash
git submodule add https://github.com/ig0r54/opentherm-rmt.git components/opentherm-rmt
```

A component inside `components/` is picked up automatically; no
`EXTRA_COMPONENT_DIRS` change is needed.

## Configuration

`idf.py menuconfig` → **Component config → OpenTherm RMT driver**:

| Option | Default | Meaning |
| --- | --- | --- |
| `OPENTHERM_RMT_ENABLE` | `y` | Compile the driver into the application. |

GPIO numbers are not fixed by the component: pass them to `esp_ot_init()`.

## API overview

```c
#include "opentherm_rmt.h"

esp_err_t err = esp_ot_init(pin_in, pin_out, /*is_slave=*/false, callback);
unsigned long status = esp_ot_set_boiler_status(ch, dhw, cooling, otc, ch2);
bool ok = esp_ot_set_boiler_temperature(55.0f);
float flow  = esp_ot_get_boiler_temperature();
float dhw   = esp_ot_get_dhw_temperature();
float mod   = esp_ot_get_modulation();
bool flame  = esp_ot_is_flame_on(status);
open_therm_response_status_t st = esp_ot_get_last_response_status();
```

`esp_ot_init()` takes the **input** (RX) pin first and the **output** (TX) pin
second; both are raw GPIO numbers. The response callback is invoked for every
completed transaction and may run in ISR context — keep it short.

### Response status

| Status | Meaning |
| --- | --- |
| `OT_STATUS_SUCCESS` | Valid ACK frame, data usable. |
| `OT_STATUS_TIMEOUT` | No reply / no complete frame. |
| `OT_STATUS_INVALID` | Frame received but malformed (parity/short/out of window). |
| `OT_STATUS_UNSUPPORTED` | Well-formed reply, but the boiler does not implement the data id. |
| `OT_STATUS_NONE` | Driver is not initialised. |

### Diagnostics

```c
esp_ot_transaction_diagnostics_t d;
esp_ot_get_transaction_diagnostics(&d);
/* d.status, d.timeouts, d.invalids, d.rx_bits, d.tx_duration_us, ... */

esp_ot_rmt_rx_stats_t rx;
esp_ot_rmt_get_last_rx_stats(&rx);
/* rx.halves, rx.min_us, rx.median_us, rx.max_us, rx.out_of_range */

char dump[512];
esp_ot_rmt_dump_last_rx(dump, sizeof(dump));
```

## Example

A complete example project is in [`examples/rmt_basic`](examples/rmt_basic):

```bash
cd examples/rmt_basic
idf.py set-target esp32h2        # or your chip
idf.py -p COM7 flash monitor
```

## Host tests

The Manchester codec does not depend on ESP-IDF and can be tested on the host:

```bash
cc -std=c11 -Wall -Wextra -o test_ot_manchester tests/test_ot_manchester.c
./test_ot_manchester
```

## Repository layout

```
include/opentherm_rmt.h   public API and types
opentherm_rmt.c           RMT transport + protocol helpers
ot_manchester.h           host-testable Manchester codec
examples/rmt_basic/       minimal ESP-IDF example project
tests/                    host unit tests for the codec
Kconfig, CMakeLists.txt   ESP-IDF component build files
```

## License

MIT — see [LICENSE](LICENSE).

---

## Кратко по-русски

`opentherm-rmt` — самостоятельный компонент ESP-IDF: OpenTherm-мастер на
аппаратном RMT. Манчестер-код генерируется и принимается железом, поэтому кадр
мастера нельзя «растянуть» прерыванием.

- **Подключение как git-зависимость** — в `main/idf_component.yml`:
  ```yaml
  dependencies:
    ig0r54/opentherm_rmt:
      git: https://github.com/ig0r54/opentherm-rmt.git
  ```
- **Или как локальная папка** — `EXTRA_COMPONENT_DIRS` с путём к репозиторию
  (папка должна называться `opentherm-rmt`), либо git-submodule в
  `components/opentherm-rmt`.
- В `main/CMakeLists.txt`: `PRIV_REQUIRES opentherm-rmt`.
- В коде: `#include "opentherm_rmt.h"`, затем
  `esp_ot_init(pin_in, pin_out, false, callback)` и обычные вызовы
  `esp_ot_set_boiler_status()`, `esp_ot_set_boiler_temperature()`,
  `esp_ot_get_boiler_temperature()` и т.д.
- Пример готового проекта — `examples/rmt_basic`.
- Внутренний API полностью наш; совместимость с другими OpenTherm-компонентами
  не требуется и не поддерживается.