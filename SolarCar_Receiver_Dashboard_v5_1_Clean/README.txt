SOLAR CAR TELEMETRY DASHBOARD v5.1 (CLEAN)
==========================================
Compatible firmware: STM32 v8.1 clean (bench dual LoRa)

Quick start:
1. Keep your existing STM32 v8.1 main.c. Do not change pin assignments.
2. Open SolarCar_Receiver_Dashboard_v5_1_Clean.html in Chrome or Edge.
3. Close COM3 in STM32CubeIDE. Select Connect serial and choose the Nucleo port.
4. Default UART setting: 115200 baud.
5. Watch battery, solar, Hall (RPM and wheel speed), GPS and LoRa diagnostics.
6. Click Export CSV to save verified LoRa packet telemetry.

Updates from v5:
- Header and version labels match firmware v8.1.
- Displays NEO-M8N GPS model.
- Hall: Pulses and Total appear from STM32 COM3 diagnostic lines.
- GPS displays historical 'last known' coordinates after losing valid fix.
- Receiver CRC/mismatch/timeout errors and 20-second data staleness remain.
- Clearer warning that battery SOC is a reference-only, uncalibrated estimate.
- Retains the existing verified-packet CSV format and sequence checks.

Boundary of tests:
- Both LoRa radios are on the same STM32, not a remote ground station.
- Local Hall counters are USB serial diagnostics and not packet-synchronised.
- Wheel km/h assumes 66 mm diameter and 1 pulse per wheel revolution.
- Solar/current readings use 1 kOhm test loads, not motor or charger current.
- ESP-01, motor drive, microSD and Wi-Fi are NOT part of this firmware/dashboard.

Do not have STM32CubeIDE and the browser open on the same COM port at once.
