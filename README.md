# IMO Temperature Trimming — Zephyr Prototype

> Achieving 1% IMO accuracy with software calibration on PSOC™ 4100T Plus,
> implemented as a Zephyr RTOS application.

## Overview

This Zephyr application demonstrates periodic Internal Main Oscillator (IMO)
trimming based on die temperature measurement. It is a Zephyr port of the
ModusToolbox™ KBA: *"Achieving 1% IMO accuracy with software calibration on
PSOC™ 4100T Plus"* (Scenario 1: ADC not used elsewhere in the application).

### How It Works

1. **SAR ADC** reads the on-chip die temperature sensor via SARMUX routing
2. **PDL function** `Cy_SAR_CountsTo_tenthDegreeC()` converts raw ADC counts
   to temperature (tenths of °C)
3. **PDL function** `Cy_SysClk_ImoTempTrim()` adjusts IMO trim registers using
   factory calibration data stored in SFLASH
4. **Zephyr k_timer** triggers the trim procedure periodically (default: 10s)
5. **Console logging** reports temperature and trim status

### Architecture Comparison

| Concern | ModusToolbox™ (KBA) | Zephyr (This Prototype) |
|---------|---------------------|-------------------------|
| Timer | TCPWM hardware timer + ISR | Zephyr `k_timer` (kernel timer) |
| ADC config | Device Configurator GUI | PDL structs in C (same API) |
| Temp conversion | `Cy_SAR_CountsTo_tenthDegreeC()` | Same PDL function (direct call) |
| IMO trim | `Cy_SysClk_ImoTempTrim()` | Same PDL function (direct call) |
| Console output | UART retarget-io | Zephyr logging subsystem |
| Build system | ModusToolbox™ make/CMake | Zephyr west + CMake |

## Requirements

- **Zephyr SDK** (4.3 or later recommended)
- **Board:** CY8CPROTO-041TP (PSOC 4100T Plus prototyping kit)
- **west** workspace with Zephyr properly initialized

## Build & Flash

```bash
# From your Zephyr workspace root
west build -b cy8cproto_041tp path/to/imo-temp-trimming
west flash
```

## Expected Console Output

```
*** Booting Zephyr OS ***
[00:00:00.010,000] <inf> imo_trim: === IMO Temperature Trimming (Zephyr) ===
[00:00:00.010,000] <inf> imo_trim: Board: CY8CPROTO-041TP (PSOC 4100T Plus)
[00:00:00.010,000] <inf> imo_trim: Trim interval: 10 seconds
[00:00:00.015,000] <inf> imo_trim: SAR ADC initialized and enabled
[00:00:00.020,000] <inf> imo_trim: IMO trim #1: ADC=1234, Temp=25.3°C
[00:00:00.020,000] <inf> imo_trim: Initial IMO trim complete
[00:00:00.020,000] <inf> imo_trim: Periodic IMO trimming started (every 10 sec)
[00:00:10.020,000] <inf> imo_trim: IMO trim #2: ADC=1238, Temp=25.5°C
[00:00:20.020,000] <inf> imo_trim: IMO trim #3: ADC=1240, Temp=25.6°C
```

## Configuration

Key parameters in `src/main.c`:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `IMO_TRIM_INTERVAL_SEC` | 10 | Seconds between trim operations |
| `SAR_BGR_VREF_MV` | 1200 | Bandgap reference voltage (mV) |
| `DIETEMP_CHANNEL` | 0 | SAR channel for temperature sensor |

### Adjusting the Trim Interval

The trim interval should be based on the expected rate of temperature change
in the application environment. For applications with rapid thermal transients,
reduce to 1–5 seconds. For stable environments, 30–60 seconds may be sufficient.

## Adapting to Other Scenarios

### Scenario 2: ADC used periodically

If the ADC is used for other measurements between trim operations, the SAR
must be reconfigured for temperature measurement, then restored:

```c
/* Save current config, reconfigure for temp, measure, restore */
Cy_SAR_Disable(SAR0);
Cy_SAR_SetAnalogSwitch(SAR0, CY_SAR_MUX_FW_TEMP_VPLUS, true);
Cy_SAR_SetVssaVminusSwitch(SAR0, true);
Cy_SAR_SetSwitchSarSeqCtrl(SAR0, CY_SAR_MUX_HW_CTRL_TEMP, true);
Cy_SAR_SetSwitchSarSeqCtrl(SAR0, CY_SAR_MUX_HW_CTRL_VSSA, true);
Cy_SAR_Init(SAR0, &temp_sar_config);
Cy_SAR_Enable(SAR0);
/* ... perform temperature measurement and trim ... */
/* Restore original ADC config */
Cy_SAR_Disable(SAR0);
Cy_SAR_Init(SAR0, &app_sar_config);
Cy_SAR_Enable(SAR0);
```

### Scenario 3: ADC used continuously with dedicated temp channel

If the ADC runs continuously and one channel is dedicated to the temperature
sensor, simply read the latest result without triggering a new conversion:

```c
/* No need to start a conversion — continuous mode is running */
adc_counts = Cy_SAR_GetResult16(SAR0, DIETEMP_CHANNEL);
Cy_SysClk_ImoTempTrim(
    Cy_SAR_CountsTo_tenthDegreeC(SAR0, DIETEMP_CHANNEL, adc_counts));
```

## Technical Notes

- The IMO trim uses **factory calibration data** stored in SFLASH during
  manufacturing. The PSOC 4100T Plus has `SFLASH_HAS_DYNAMIC_IMO=1`,
  enabling calibration tables at **7 IMO frequencies** (24/28/32/36/40/44/48
  MHz) × **5 temperature anchors** (-40°C to +100°C). The
  `Cy_SysClk_ImoTempTrim()` function linearly interpolates between these
  anchors to calculate optimal `IMO_TRIM1` and `IMO_TRIM2` register values.

- The SAR ADC is configured with **256-sample averaging** and a sample time
  of 121 clock cycles to ensure accurate temperature readings, matching the
  KBA recommendations.

- This prototype uses the **bandgap reference (BGR)** at 1.2V, which is
  required for accurate temperature sensor measurements.

- The **Zephyr ADC driver** (`adc_infineon_sar.c`) is compiled via
  `CONFIG_ADC=y` to ensure the SAR PDL module is built. However, the driver
  does not natively support internal temperature sensor routing
  (`CY_SAR_MUX_FW_TEMP_VPLUS`), so this prototype calls the PDL directly.
  The SAR is re-initialized in `main()` with the temperature-specific
  configuration.

## Build Considerations

- **`ifx_cat1_utils_peri_pclk_get_frequency()`**: The SAR ADC driver
  references this utility function with `cat1` in its name, even though
  PSOC 4 is a cat2 device. Verify this links correctly. If it does not,
  you may need to compile the SAR PDL module directly via CMakeLists.txt
  instead (see the commented `zephyr_library_sources` line in
  `CMakeLists.txt`).

- **Validation**: Before integrating into a larger application, build
  `zephyr/samples/drivers/adc/` for `cy8cproto_041tp` to confirm the
  ADC driver compiles and links cleanly for this target.

## References

- [KBA: Achieving 1% IMO accuracy with software calibration on PSOC™ 4100T Plus](https://community.infineon.com/t5/Knowledge-Base-Articles/Achieving-1-IMO-accuracy-with-software-calibration-on-PSOC-4100T-Plus/ta-p/1035555)
- [PSOC™ 4100T Plus Datasheet](https://www.infineon.com/cms/en/product/microcontroller/32-bit-psoc-arm-cortex-microcontroller/psoc-4-32-bit-arm-cortex-m0-mcu/)
- [AN79953 — Getting Started with PSOC™ 4 MCU](https://www.infineon.com/cms/en/design-support/tools/utilities/wireless-connectivity/an79953-getting-started-with-psoc-4/)
- [Zephyr CY8CPROTO-041TP Board Documentation](https://docs.zephyrproject.org/latest/boards/infineon/cy8cproto_041tp/doc/index.html)
