# Mosaico Side Power Module

`mosaico_module_side_power` discovers and claims a **Module Side Power** (`MOSAICO_BOARD_TYPE_SIDE_POWER`) subboard through `mosaico_module_mgr` and monitors its battery rail (`BAT+`) via the onboard 150 kOhm / 100 kOhm divider (`VBAT_ADC` on connector pin 2: left `GPIO53`, right `GPIO46`).

The hardware supports either a 1-cell Li-ion/LiPo pack (charged via onboard TP4057 with DW01/8205A protection) or a 2x AA alkaline pack (routed through a DSK24 Schottky diode), boosting `BAT+` to ~4.2 V via TPS61023 onto `5V_IN`.

The default `MOSAICO_SIDE_POWER_CHEM_AUTO` mode identifies 2xAA versus 1S Li-ion with voltage hysteresis and keeps a latched AA identity when external 5 V raises the diode-isolated sense node. Telemetry also reports `CHARGING`, `DISCHARGING`, `FULL`, `STANDBY`, or `NO_BATTERY`, plus a least-squares 60-second `slope_mv_per_min`.

```c
#include "mosaico_module_side_power.h"

mosaico_side_power_handle_t power = NULL;
ESP_ERROR_CHECK(mosaico_side_power_open(NULL, &power));

mosaico_side_power_data_t data = {0};
ESP_ERROR_CHECK(mosaico_side_power_read(power, &data));

ESP_ERROR_CHECK(mosaico_side_power_close(power));
```
