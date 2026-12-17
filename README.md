# ADPD4100 for ESP-IDF

SPI driver for the Analog Devices ADPD4100. The included ESP32-S3 example samples four LED/photodiode pairs in order and reports the delivered sample rate per pair. The driver has no BLE, I²C or application dependencies. The I²C ADPD4101 uses a different interface.

## Run the four-pair example

Use an ESP-IDF 5.4 environment. From the repository root, run

```sh
cd examples/polling
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
```

Open **ADPD4100 example** in menuconfig. Confirm the SPI pins, actual sensor IOVDD, photodiodes, LED outputs and current codes against your schematic before flashing. Defaults are test assumptions.

| Setting | Default |
| --- | --- |
| Host and clock | SPI2, mode 0, 2 MHz, hardware CS |
| ESP32-S3 pins | MOSI 11, MISO 13, SCLK 12, CS 10 |
| Sensor IOVDD | 1800 mV |
| Slots A, B, C, D | IN1/LED1A, IN2/LED2A, IN3/LED3A, IN4/LED4A |
| Current code for each LED | 0 (off) |
| Pulse count and gain | 4 repeats, 50 kΩ |
| Rate | 1,000 frames/s, one reading per pair per frame |

**Check voltage levels before connecting.** IOVDD means the voltage at the sensor. A 1.8 V sensor interface needs compatible logic levels on all SPI lines. The software sets LOW_IOVDD_EN according to the 3 V boundary. It cannot translate signal voltages. The profile sets both VC outputs to TIA_VREF + 215 mV during the active slot. Verify this bias suits the photodiode wiring.

With the intended board attached, run `idf.py -p PORT flash monitor` with the correct serial port. This replaces the application on that board. The example checks chip ID 0xC2, resets and configures the device, prints the first frame, collects for ten seconds, reports throughput and FIFO faults, and stops. With LEDs disabled, use the run to check communication and timing. It will not produce an illuminated PPG trace.

For an optical test, set one channel's current code at a time after checking the LED and board limits. Codes 1–127 are raw driver settings, not mA. Check channel order with a reflector, then tune gain, pulse count and integration offset for your hardware. The example exposes routing, current, pulses and rate in menuconfig. Gain and offset are in the `SLOT` initializer in [main.c](examples/polling/main/main.c).

## Add to a project

Place this repository at `components/adpd4100`, or include its path in `EXTRA_COMPONENT_DIRS` before loading ESP-IDF's project.cmake. Add `PRIV_REQUIRES adpd4100` to a consuming component's `idf_component_register` call, or use `REQUIRES` if a public header includes `adpd4100.h`. ESP-IDF's standard main component already sees project components.

Initialize the bus once in the application. See the [complete example](examples/polling/main/main.c) for pin setup, error checks and shutdown. This snippet assumes an existing SPI2 bus, CS on GPIO10, and sensor IOVDD of 1.8 V.

```c
#include "adpd4100.h"

static adpd4100_t sensor;

static esp_err_t begin_capture(void)
{
    adpd4100_ppg_slot_t slots[4];
    for (unsigned i = 0; i < 4; ++i) {
        slots[i] = (adpd4100_ppg_slot_t)ADPD4100_PPG_SLOT_DEFAULT();
        slots[i].input = i + 1;
        slots[i].led = (adpd4100_led_t)(2 * i);
        // current_code stays zero until the board settings have been checked.
    }
    esp_err_t err = adpd4100_init_desc(&sensor, SPI2_HOST, GPIO_NUM_10,
                                       ADPD4100_SPI_HZ, 1800);
    if (err != ESP_OK) return err;
    err = adpd4100_configure_ppg(&sensor, 1000, slots, 4);
    if (err == ESP_OK) {
        err = adpd4100_start(&sensor);
        if (err != ESP_OK) adpd4100_stop(&sensor);
    }
    if (err != ESP_OK) adpd4100_free_desc(&sensor);
    return err;
}
```

Use a zero-initialized descriptor per chip. One task should own the descriptor, or callers must serialize complete operations with a mutex. Calls are synchronous and intended for task context. The driver uses SPI polling and supports a non-DMA bus with 64-byte transfers. Stop sampling with `adpd4100_stop` before `adpd4100_free_desc`. Only the application should free the bus after all devices detach.

### Acquisition and BLE

- `adpd4100_read_frame(&sensor, values, 4)` reads the oldest complete A–D frame into four unsigned 32-bit elements.
- `adpd4100_read_frames(&sensor, values, 16, &n)` fills up to four frames in one burst. Provide 16 elements. Frame `i` begins at `values[4*i]`. Capacity counts elements, and `n` counts frames. Each pair is sampled in a separate time slot within the period.
- `ESP_ERR_NOT_FOUND` means a complete frame is not yet available. Yield or wait briefly, then retry. On `ESP_ERR_INVALID_STATE`, check `adpd4100_fifo_status`. Report any data gap. After overflow, underflow or an interrupted FIFO transfer, use `adpd4100_clear_fifo` to recover alignment. If the profile was invalidated, reconfigure. Never consume an error result.
- For a GATT server, copy complete frames into a bounded FreeRTOS queue. Count dropped frames when the queue is full. A separate sender can call `send_ble_data((uint8_t *)frame, sizeof(frame))` on a local `uint32_t frame[4]` after checking subscription and payload limits. This is a 16-byte little-endian binary payload on ESP32-S3. A client expecting two-channel CSV needs a matching format change. For throughput, batch whole frames up to the smaller of the characteristic limit and negotiated ATT MTU minus three bytes. Verify sustained throughput on the receiver.

| Nominal SPS per pair | Period in µs | Raw bytes/s | Time to fill an empty 512-byte FIFO |
| ---: | ---: | ---: | ---: |
| 500 | 2000 | 8,000 | 64 ms |
| 1,000 | 1000 | 16,000 | 32 ms |
| 2,000 | 500 | 32,000 | 16 ms |

The period passed to `adpd4100_configure_ppg` is in microseconds at the nominal internal 1 MHz clock. The example rounds to the nearest whole tick. Service the FIFO well before it fills. At 2,000 SPS a 10 ms task delay already uses most of the available time. Check the measured rate and fault count under actual load. Verify BLE delivery separately.

The datasheet's 9,000 Hz figure is for one time slot under specified conditions. If the active slots and wake-up time exceed the programmed period the chip can skip cycles. The driver rejects periods below 112 µs and periods shorter than the minimum total pulse time. These checks do not guarantee a rate. Reduce pulses or lower the target if the rate falls short. Oscillator tolerance also affects timing.

## Other acquisition profiles

See [adpd4100.h](adpd4100.h) for all public functions.

- The managed PPG profile probes and resets the device, programs and reads back the settings, then leaves it in standby. It supports 1–12 consecutive slots, IN1–IN8 and LED1A–LED4B. Each slot uses channel 1, one integration per conversion and a 32-bit unshifted signal. Configuration replaces previous sensor settings. Retry configuration after an error before starting.
- For custom modes, probe and reset first, then write documented registers in standby using `adpd4100_write_reg`. Slot A starts at 0x0100 with a stride of 0x20. Set the clock, timing, input routing, data format and slot sequence before starting. Raw writes and raw FIFO pops invalidate managed frame decoding.
- `adpd4100_read_fifo` reads an exact byte count. `adpd4100_decode_field` decodes a single 1–4 byte field. A 32-bit value 0xABCD1234 appears as bytes 12 34 AB CD. Custom profiles must account for selected channels, fields, decimation and optional status bytes.
- `adpd4100_read_sample` holds one slot's output registers while reading both signal and dark channels, then restores the prior hold mask. Slot indices are 0–11. This reads the latest latched data and can return the same sample twice. Use the FIFO for uninterrupted streams.

## Software tests

Run with CMake and a native C11 compiler from the repository root, outside the ESP-IDF cross-build directory.

```sh
cmake -S tests -B build/tests
cmake --build build/tests
ctest --test-dir build/tests --output-on-failure
```

The tests compile the real driver with a fake SPI device and FreeRTOS delay. They check wire commands, ID detection, reset, IOVDD, register readback, slot routing, timing registers, snapshot holds, FIFO ordering, partial data, error propagation and recovery. They do not measure sensor timing, LED current, analog performance or radio throughput.

The driver follows Analog Devices’ *ADPD4100/ADPD4101 Data Sheet*, Rev. 0, Tables 7, 14 and 18, Figures 26–27, and the register descriptions on pages 70–99.
