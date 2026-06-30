# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(imo_temp_trimming)

target_sources(app PRIVATE src/main.c)

# The Zephyr ADC driver does not support internal temperature sensor
# routing (CY_SAR_MUX_FW_TEMP_VPLUS), so we call the cat2 PDL directly.
# Ensure the SAR PDL source is compiled even without CONFIG_ADC_INFINEON_SAR.
#
# cy_sysclk.c is already compiled by the clock control driver (CONFIG_CLOCK_CONTROL=y),
# providing Cy_SysClk_ImoTempTrim().
#
# If CONFIG_USE_INFINEON_ADC is not automatically set, uncomment the line below
# to explicitly compile the SAR PDL module:
# zephyr_library_sources(${ZEPHYR_HAL_INFINEON_MODULE_DIR}/mtb-pdl-cat2/drivers/source/cy_sar.c)
