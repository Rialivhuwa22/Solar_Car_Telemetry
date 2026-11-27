#!/bin/bash
set -e
PROGRAMMER="/opt/st/stm32cubeide_2.2.0/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_2.2.500.202603051304/tools/bin/STM32_Programmer_CLI"
ELF="$HOME/Projects/SolarCar_INA219_Test/Debug/SolarCar_INA219_Test.elf"
$PROGRAMMER -c port=SWD -d "$ELF" -rst
