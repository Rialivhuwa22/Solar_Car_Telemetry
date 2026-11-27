#!/bin/bash
export PATH="/opt/st/stm32cubeide_2.2.0/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.linux64_1.0.100.202602081740/tools/bin:$PATH"
PROJ_DIR="/home/ria/Projects/SolarCar_INA219_Test"
PROGRAMMER="/opt/st/stm32cubeide_2.2.0/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_2.2.500.202603051304/tools/bin/STM32_Programmer_CLI"
ELF="$PROJ_DIR/Debug/SolarCar_INA219_Test.elf"

echo "=== Building firmware ==="
cd "$PROJ_DIR/Debug"
make all -j4 || { echo "BUILD FAILED"; exit 1; }

echo "=== Flashing to board ==="
"$PROGRAMMER" -c port=SWD -w "$ELF" -v -rst

echo "=== Done! Open serial: screen /dev/ttyACM0 115200 ==="
