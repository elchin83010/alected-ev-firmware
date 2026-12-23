# ALECTED EV Firmware

PC-first development and testing for the ALECTED Shell Eco-marathon battery-electric prototype.

## Repository Structure
- `firmware/stm32/` — hardware-independent C11 modules (`sensors.h`/`sensors.c`, `state_machine.h`/`state_machine.c`).
- `firmware/esp32/` — planned CAN decoding, logging, and telemetry modules.
- `tests/` — PC unit and safety/state tests (`test_main.c`).

## Build and Run Group 1 Tests (PC)

```powershell
gcc -std=c11 -O2 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes -Wmissing-prototypes -Wswitch-enum -Wundef firmware/stm32/sensors.c firmware/stm32/state_machine.c tests/test_main.c -o test_group1.exe -lm
.\test_group1.exe
