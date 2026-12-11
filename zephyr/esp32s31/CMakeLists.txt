# SPDX-License-Identifier: Apache-2.0

if(CONFIG_SOC_SERIES_ESP32S31)

  include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/esp_blobs.cmake)

  zephyr_compile_options(-fstrict-volatile-bitfields)
  zephyr_compile_definitions_ifndef(CONFIG_MCUBOOT CONFIG_APP_BUILD_USE_FLASH_SECTIONS)
  zephyr_compile_definitions_ifndef(asm asm=__asm__)
  zephyr_compile_definitions_ifndef(typeof typeof=__typeof__)

  # Derive the hal revision macros from CONFIG_SOC_ESP32S31_REV_MIN_FULL, the
  # minimum supported chip revision in major * 100 + minor format. That symbol
  # is defined in the soc Kconfig from the board-selected SOC_ESP32S31_REV_*
  # symbols, with an unconditional default, so it is always set for an
  # ESP32-S31 build.
  set(esp32s31_rev_min_full ${CONFIG_SOC_ESP32S31_REV_MIN_FULL})

  zephyr_compile_definitions(CONFIG_ESP_REV_MIN_FULL=${esp32s31_rev_min_full})
  zephyr_compile_definitions(CONFIG_ESP32S31_REV_MIN_FULL=${esp32s31_rev_min_full})

  if(CONFIG_MCUBOOT)
    zephyr_compile_options(-fdump-rtl-expand)
  endif()

  zephyr_include_directories(
    ../../components/esp_driver_uart/include
    ../../components/esp_hal_cache/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_cache/include
    ../../components/esp_hal_debug_assist/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_debug_assist/include
    ../../components/esp_image_verify/private_include
    ../../components/esp_mspi/esp_mspi_align/include
    ../../components/esp_mspi/include
    ../../components/esp_mspi/mspi_mem_barrier/include
    ../../components/esp_sleep/include
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/include
    ../../components/esp_sleep/port/include
    include
    ../common/include
    ../port/include
    ../port/include/boot
    ../../components/bootloader_support/bootloader_flash/include
    ../../components/bootloader_support/include
    ../../components/bootloader_support/private_include
    ../../components/bt/controller/${CONFIG_SOC_SERIES}
    ../../components/bt/include/${CONFIG_SOC_SERIES}/include
    ../../components/bt/porting_btdm/controller/btdm_common/include
    ../../components/bt/porting_btdm/controller/ble/include
    ../../components/bt/porting_btdm/transport/include
    ../../components/driver/deprecated
    ../../components/driver/gpio/include
    ../../components/driver/include
    ../../components/driver/spi/include
    ../../components/driver/uart/include
    ../../components/efuse/include
    ../../components/efuse/private_include
    ../../components/efuse/${CONFIG_SOC_SERIES}/include
    ../../components/efuse/${CONFIG_SOC_SERIES}/private_include
    ../../components/esp_coex/include
    ../../components/esp_common/include
    ../../components/esp_driver_gpio/include
    ../../components/esp_event/include
    ../../components/esp_hal_ana_cmpr/include
    ../../components/esp_hal_ana_cmpr/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_ana_conv/include
    ../../components/esp_hal_ana_conv/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_clock/include
    ../../components/esp_hal_clock/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_dma/include
    ../../components/esp_hal_dma/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_emac/include
    ../../components/esp_hal_emac/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_gpio/include
    ../../components/esp_hal_gpio/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_gpspi/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_gpspi/include
    ../../components/esp_hal_i2c/include
    ../../components/esp_hal_i2c/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_i2s/include
    ../../components/esp_hal_i2s/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_ieee802154/include
    ../../components/esp_hal_ieee802154/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_ledc/include
    ../../components/esp_hal_ledc/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_mcpwm/include
    ../../components/esp_hal_mcpwm/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_mspi/include
    ../../components/esp_hal_mspi/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_pcnt/include
    ../../components/esp_hal_pcnt/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_pmu/include
    ../../components/esp_hal_pmu/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_ppa/include
    ../../components/esp_hal_ppa/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_regi2c/include
    ../../components/esp_hal_regi2c/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_rmt/include
    ../../components/esp_hal_rmt/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_rtc_timer/include
    ../../components/esp_hal_rtc_timer/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_sd/include
    ../../components/esp_hal_sd/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_security/include
    ../../components/esp_hal_security/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_systimer/include
    ../../components/esp_hal_systimer/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_timg/include
    ../../components/esp_hal_timg/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_touch_sens/include
    ../../components/esp_hal_touch_sens/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_twai/include
    ../../components/esp_hal_twai/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_uart/include
    ../../components/esp_hal_uart/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_usb/include
    ../../components/esp_hal_usb/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hal_wdt/include
    ../../components/esp_hal_wdt/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hw_support/dma
    ../../components/esp_hw_support/etm/include
    ../../components/esp_hw_support/include
    ../../components/esp_hw_support/include/esp_private
    ../../components/esp_hw_support/include/hal
    ../../components/esp_hw_support/include/soc
    ../../components/esp_hw_support/include/soc/${CONFIG_SOC_SERIES}
    ../../components/esp_hw_support/ldo/include
    ../../components/esp_hw_support/modem/include
    ../../components/esp_mspi/mspi_intr/include
    ../../components/esp_mspi/mspi_timing_tuning/include
    ../../components/esp_mspi/mspi_timing_tuning/port/${CONFIG_SOC_SERIES}
    ../../components/esp_mspi/mspi_timing_tuning/tuning_scheme_impl/include
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/include
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/private_include
    ../../components/esp_hw_support/port/include
    ../../components/esp_hw_support/power_supply/include
    ../../components/esp_mm/include
    ../../components/esp_phy/include
    ../../components/esp_phy/${CONFIG_SOC_SERIES}/include
    ../../components/esp_phy/include/esp_private
    ../../components/esp_pm/include
    ../../components/esp_psram/device/include
    ../../components/esp_psram/include
    ../../components/esp_psram/xip_impl/include
    ../../components/esp_rom/${CONFIG_SOC_SERIES}
    ../../components/esp_rom/${CONFIG_SOC_SERIES}/include
    ../../components/esp_rom/include
    ../../components/esp_rom/${CONFIG_SOC_SERIES}/include/${CONFIG_SOC_SERIES}
    ../../components/esp_rom/${CONFIG_SOC_SERIES}/ld
    ../../components/esp_system/include
    ../../components/esp_system/include/esp_private
    ../../components/esp_system/port/include
    ../../components/esp_system/port/include/private
    ../../components/esp_system/port/include/private/esp_private
    ../../components/esp_timer/include
    ../../components/esp_timer/private_include
    ../../components/esp_wifi/include
    ../../components/esp_wifi/include/local
    ../../components/hal/${CONFIG_SOC_SERIES}/include
    ../../components/hal/include
    ../../components/hal/platform_port/include
    ../../components/heap/include
    ../../components/ieee802154/include
    ../../components/ieee802154/private_include
    ../../components/riscv/${CONFIG_SOC_SERIES}/include
    ../../components/riscv/include
    ../../components/riscv/include/esp_private
    ../../components/riscv/include/xtensa
    ../../components/soc/${CONFIG_SOC_SERIES}/include
    ../../components/soc/include
    ../../components/soc/${CONFIG_SOC_SERIES}/ld
    ../../components/soc/${CONFIG_SOC_SERIES}/register
    ../../components/spi_flash/include
    ../../components/spi_flash/include/esp_private
    ../../components/ulp/lp_core/include
    ../../components/ulp/subproject/components/lp_core/include
    ../../components/ulp/lp_core/shared/include
    ../../components/ulp/ulp_common/include
  )

  zephyr_link_libraries(
    gcc
    -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/soc/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.peripherals.ld
  )

  if(CONFIG_WIFI_ESP32)
    zephyr_include_directories(
      ../../components/mbedtls/port/include
      ../../components/mbedtls/port/psa_driver/include
      ../../components/wpa_supplicant/esp_supplicant/include
      ../../components/wpa_supplicant/esp_supplicant/src
      ../../components/wpa_supplicant/include
      ../../components/wpa_supplicant/include/esp_supplicant
      ../../components/wpa_supplicant/port/include
      ../../components/wpa_supplicant/src
      ../../components/wpa_supplicant/src/crypto
      ../../components/wpa_supplicant/src/eap_peer
      ../../components/wpa_supplicant/src/utils
    )
    zephyr_include_directories_ifdef(
      CONFIG_ESP32_WIFI_ENTERPRISE_MBEDTLS_TLS_CLIENT
      ${ZEPHYR_MBEDTLS_MODULE_DIR}/library
      ${ZEPHYR_TF_PSA_CRYPTO_MODULE_DIR}/core
      ${ZEPHYR_TF_PSA_CRYPTO_MODULE_DIR}/drivers/builtin/src
      ${ZEPHYR_TF_PSA_CRYPTO_MODULE_DIR}/extras
    )
  endif()

  if(NOT CONFIG_SOC_ESP32S31_LPCORE)
    zephyr_link_libraries(
      -T${CMAKE_CURRENT_SOURCE_DIR}/src/linker/${CONFIG_SOC_SERIES}.rom.alias.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.api.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.rvfp.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.newlib.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.version.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.libc.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.libgcc.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_hal_wdt/${CONFIG_SOC_SERIES}/rom.wdt.ld
      -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/riscv/ld/rom.api.ld
    )
  endif()

  zephyr_compile_definitions(ESP_PLATFORM)

  zephyr_sources(
    ../../components/efuse/src/esp_efuse_api.c
    ../../components/efuse/src/esp_efuse_fields.c
    ../../components/efuse/src/esp_efuse_utility.c
    ../../components/efuse/${CONFIG_SOC_SERIES}/esp_efuse_table.c
    ../../components/efuse/${CONFIG_SOC_SERIES}/esp_efuse_fields.c
    ../../components/efuse/${CONFIG_SOC_SERIES}/esp_efuse_utility.c
    ../../components/efuse/src/efuse_controller/keys/with_key_purposes/esp_efuse_api_key.c
  )

  if(CONFIG_ESP32_SPIM)
    zephyr_sources(
      ../../components/esp_hal_gpspi/spi_hal.c
      ../../components/esp_hal_gpspi/spi_hal_iram.c
      ../../components/esp_hal_gpspi/${CONFIG_SOC_SERIES}/spi_periph.c
      ../../components/esp_hal_dma/gdma_hal_top.c
      )
  endif()

  zephyr_sources_ifdef(CONFIG_ESP32_SPI_TARGET
    ../../components/esp_hal_gpspi/spi_slave_hal.c
    ../../components/esp_hal_gpspi/spi_slave_hal_iram.c
    )

  if(CONFIG_SOC_FLASH_ESP32 OR NOT CONFIG_BOOTLOADER_MCUBOOT)
    zephyr_sources(
    ../../components/esp_mm/esp_mmu_map.c
    ../../components/esp_mm/esp_cache_utils.c
    ../../components/esp_mm/port/${CONFIG_SOC_SERIES}/ext_mem_layout.c
    ../../components/bootloader_support/src/flash_encrypt.c
    ../../components/esp_hw_support/esp_gpio_reserve.c
    ../../components/esp_hal_cache/cache_hal.c
    ../../components/esp_hal_cache/${CONFIG_SOC_SERIES}/cache_periph.c
    ../../components/esp_hal_cache/mmu_hal.c
    ../../components/esp_hal_mspi/spi_flash_encrypt_hal_iram.c
    ../../components/esp_hal_mspi/spi_flash_hal.c
    ../../components/esp_hal_mspi/spi_flash_hal_iram.c
    ../../components/esp_hal_mspi/spi_flash_hal_gpspi.c
    ../../components/esp_hal_mspi/${CONFIG_SOC_SERIES}/mspi_periph.c
    ../../components/spi_flash/esp_flash_api.c
    ../../components/spi_flash/esp_flash_spi_init.c
    ../../components/spi_flash/flash_mmap.c
    ../../components/esp_mspi/flash_ops.c
    ../../components/spi_flash/memspi_host_driver.c
    ../../components/spi_flash/spi_flash_chip_boya.c
    ../../components/spi_flash/spi_flash_chip_drivers.c
    ../../components/spi_flash/spi_flash_chip_gd.c
    ../../components/spi_flash/spi_flash_chip_generic.c
    ../../components/spi_flash/spi_flash_chip_issi.c
    ../../components/spi_flash/spi_flash_chip_mxic.c
    ../../components/spi_flash/spi_flash_chip_mxic_opi.c
    ../../components/spi_flash/spi_flash_chip_th.c
    ../../components/spi_flash/spi_flash_chip_winbond.c
    ../../components/spi_flash/spi_flash_os_func_noos.c
    ../../components/spi_flash/spi_flash_os_func_app.c
    ../../components/esp_mspi/mspi_timing_tuning/mspi_timing_tuning.c
    ../../components/esp_mspi/mspi_timing_tuning/port/${CONFIG_SOC_SERIES}/mspi_timing_config.c
    ../../components/esp_mspi/mspi_timing_tuning/tuning_scheme_impl/mspi_timing_by_dqs.c
    ../../components/esp_mspi/mspi_intr/mspi_intr.c
    )
  endif()

  zephyr_sources_ifdef(CONFIG_PULSE_IO_ESP32_RMT
    ../../components/esp_hal_rmt/rmt_hal.c
    ../../components/esp_hal_gpio/gpio_hal.c
    ../../components/esp_driver_gpio/src/gpio.c
    ../../components/esp_driver_gpio/src/rtc_io.c
    ../../components/esp_hal_rmt/${CONFIG_SOC_SERIES}/rmt_periph.c
    )

  if(CONFIG_PM OR CONFIG_POWEROFF)
  zephyr_sources(
    ../../components/esp_driver_gpio/src/gpio.c
    ../../components/esp_driver_gpio/src/rtc_io.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/pmu_sleep.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_clock_icg.c
    ../../components/esp_hw_support/pmu_share_hw.c
    ../../components/esp_sleep/port/pau_regdma.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_clock.c
    ../../components/esp_sleep/sleep_gpio.c
    ../../components/esp_sleep/sleep_event.c
    ../../components/esp_sleep/sleep_console.c
    ../../components/esp_sleep/sleep_modem.c
    ../../components/esp_sleep/sleep_modes.c
    ../../components/esp_hal_touch_sens/touch_sens_hal.c
    ../../components/esp_hal_touch_sens/${CONFIG_SOC_SERIES}/touch_sensor_periph.c
    ../../components/esp_sleep/sleep_cache.c
    ../../components/esp_sleep/sleep_retention.c
    ../../components/esp_sleep/sleep_system_peripheral.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/system_periph_retention.c
    ../../components/esp_hal_pmu/${CONFIG_SOC_SERIES}/pau_hal.c
    ../../components/esp_hal_pmu/${CONFIG_SOC_SERIES}/pmu_hal.c
    ../../components/esp_hal_gpio/rtc_io_hal.c
    ../../components/esp_sleep/sleep_uart.c
    ../../components/esp_hw_support/clk_utils.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/peripheral_domain_pd.c
    ../common/pm_impl_zephyr.c
    ../common/pm_locks_zephyr.c
    )

    if(CONFIG_SOC_FAMILY_ESPRESSIF_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP)
      zephyr_sources(
        ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_cpu.c
        ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_cpu_asm.S
        ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_fpu_asm.S
        )
      zephyr_sources_ifdef(CONFIG_SOC_FAMILY_ESPRESSIF_PM_CPU_RETENTION_DYNAMIC
        ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_cpu_dynamic.c
        )
      zephyr_sources_ifdef(CONFIG_SOC_FAMILY_ESPRESSIF_PM_CPU_RETENTION_STATIC
        ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_cpu_static.c
        )
    endif()

    zephyr_sources_ifdef(CONFIG_SOC_FAMILY_ESPRESSIF_SLEEP_SET_FLASH_DPD
      ../../components/esp_mspi/spi_flash_dpd_enable.c
    )
  endif()

  if(CONFIG_DMA_ESP32)
    zephyr_sources(
      ../../components/soc/lldesc.c
      ../../components/esp_hal_dma/gdma_hal_top.c
      ../../components/esp_hal_dma/gdma_hal_ahb_v2.c
      ../../components/esp_hal_dma/gdma_hal_axi.c
      )
  endif()

  if(CONFIG_ESP32_SPIM AND CONFIG_SOC_FAMILY_ESPRESSIF_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP)
    zephyr_sources(
      ../../components/esp_driver_spi/src/${CONFIG_SOC_SERIES}/spi_retention.c
      )
  endif()

  if(CONFIG_PWM_LED_ESP32 AND CONFIG_SOC_FAMILY_ESPRESSIF_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP)
    zephyr_include_directories(
      ../../components/esp_driver_ledc/include
      )
    zephyr_sources(
      ../../components/esp_driver_ledc/src/${CONFIG_SOC_SERIES}/ledc_retention.c
      )
  endif()

  if(CONFIG_WDT_ESP32 AND CONFIG_SOC_FAMILY_ESPRESSIF_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP)
    zephyr_sources(
      ../../components/esp_hal_wdt/${CONFIG_SOC_SERIES}/mwdt_periph.c
      ../../components/esp_system/port/soc/${CONFIG_SOC_SERIES}/mwdt_retention.c
      )
  endif()

  if (CONFIG_SOC_FAMILY_ESPRESSIF_SPIRAM)
    zephyr_compile_definitions(CONFIG_SPIRAM)
    zephyr_sources(
      ../../components/esp_psram/system_layer/esp_psram.c
      ../../components/esp_psram/system_layer/esp_psram_mspi.c
      ../../components/esp_hw_support/esp_memory_utils.c
      ../../components/esp_hw_support/esp_gpio_reserve.c
      )

    zephyr_sources_ifdef(CONFIG_SOC_FAMILY_ESPRESSIF_SPIRAM_MODE_QUAD
      ../../components/esp_psram/device/esp_psram_impl_ap_quad.c
      )
    zephyr_sources_ifdef(CONFIG_SOC_FAMILY_ESPRESSIF_SPIRAM_MODE_OCT
      ../../components/esp_psram/device/esp_psram_impl_ap_oct.c
      )
  endif()

  if (CONFIG_MCUBOOT)
    zephyr_sources(
        ../port/boot/esp_image_loader.c
        )
  endif()

  if (CONFIG_MCUBOOT OR NOT CONFIG_BOOTLOADER_MCUBOOT)
    zephyr_include_directories(
      ../../components/esp_rom/${CONFIG_SOC_SERIES}
      )

    zephyr_sources(
      ../../components/bootloader_support/src/bootloader_clock_init.c
      ../../components/bootloader_support/bootloader_flash/src/flash_qio_mode.c
      ../common/console_init.c
      ../common/soc_init.c
      )
  endif()

  zephyr_sources_ifdef(CONFIG_SOC_ESP32S31_HPCORE
    ../../components/bootloader_support/bootloader_flash/src/bootloader_flash_config_${CONFIG_SOC_SERIES}.c
    ../../components/esp_driver_gpio/src/rtc_io.c
    ../../components/esp_hal_ana_conv/${CONFIG_SOC_SERIES}/temperature_sensor_periph.c
    ../../components/esp_hal_ana_conv/temperature_sensor_hal.c
    ../../components/esp_hal_clock/${CONFIG_SOC_SERIES}/clk_tree_hal.c
    ../../components/esp_hal_gpio/${CONFIG_SOC_SERIES}/rtc_io_periph.c
    ../../components/esp_hal_gpio/rtc_io_hal.c
    ../../components/esp_hal_pmu/brownout_hal.c
    ../../components/esp_hal_systimer/systimer_hal.c
    ../../components/esp_hal_wdt/wdt_hal_iram.c
    ../../components/esp_hw_support/adc_share_hw_ctrl.c
    ../../components/esp_hw_support/clk_ctrl_os.c
    ../../components/esp_hw_support/cpu.c
    ../../components/esp_hw_support/esp_clk.c
    ../../components/esp_hw_support/esp_memory_utils.c
    ../../components/esp_hw_support/hw_random.c
    ../../components/esp_hw_support/mac_addr.c
    ../../components/esp_hw_support/periph_ctrl.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/cpu_region_protect.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/esp_clk_tree.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/esp_cpu_intr.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/io_mux.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/pmu_init.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/pmu_param.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/pmu_sleep.c
    ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_clock_icg.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/rtc_clk.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/rtc_clk_init.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/rtc_time.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/sar_periph_ctrl.c
    ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/systimer.c
    ../../components/esp_hw_support/port/esp_clk_tree_common.c
    ../../components/esp_hw_support/port/esp_clk_tree_apll.c
    ../../components/esp_sleep/port/regdma_link.c
    ../../components/esp_hw_support/regi2c_ctrl.c
    ../../components/esp_hal_ana_conv/adc_hal_common.c
    ../../components/esp_hw_support/sar_periph_ctrl_common.c
    ../../components/esp_hw_support/rtc_module.c
    ../../components/esp_hw_support/sar_tsens_ctrl.c
    ../../components/esp_sleep/sleep_modes.c
    ../../components/esp_sleep/sleep_cache.c
    ../../components/esp_sleep/sleep_retention.c
    ../../components/esp_mm/esp_cache_msync.c
    ../../components/esp_rom/patches/esp_rom_crc.c
    ../../components/esp_rom/patches/esp_rom_efuse.c
    ../../components/esp_rom/patches/esp_rom_gpio.c
    ../../components/esp_hal_regi2c/${CONFIG_SOC_SERIES}/regi2c_impl.c
    ../../components/esp_rom/patches/esp_rom_print.c
    ../../components/esp_rom/patches/esp_rom_serial_output.c
    ../../components/esp_rom/patches/esp_rom_spiflash.c
    ../../components/esp_rom/patches/esp_rom_sys.c
    ../../components/esp_system/esp_err.c
    ../../components/esp_system/port/soc/${CONFIG_SOC_SERIES}/clk.c
    ../../components/esp_system/port/soc/${CONFIG_SOC_SERIES}/reset_reason.c
    ../../components/esp_system/port/soc/${CONFIG_SOC_SERIES}/system_internal.c
    ../../components/esp_hal_sd/sdmmc_hal_iram.c
    ../../components/esp_timer/src/esp_timer.c
    ../../components/esp_timer/src/esp_timer_etm.c
    ../../components/esp_timer/src/esp_timer_impl_common.c
    ../../components/esp_timer/src/esp_timer_impl_systimer.c
    ../../components/esp_timer/src/esp_timer_init.c
    ../../components/esp_timer/src/ets_timer_legacy.c
    ../../components/esp_timer/src/system_time.c
    ../../components/hal/${CONFIG_SOC_SERIES}/efuse_hal.c
    ../../components/hal/${CONFIG_SOC_SERIES}/modem_clock_hal.c
    ../../components/hal/efuse_hal.c
    ../../components/riscv/instruction_decode.c
    ../../components/riscv/interrupt.c
    ../../components/riscv/interrupt_clic.c
    ../../components/riscv/rv_utils.c
    ../../components/soc/${CONFIG_SOC_SERIES}/gpio_periph.c
    ../../components/esp_mspi/cache_utils.c
    ../common/esp_restart.c
    ../common/flash_init.c
    ../port/bootloader/bootloader_flash.c
    ../port/heap/heap_caps_zephyr.c
    src/soc_flash_init.c
    src/soc_init.c
    src/soc_random.c
  )

  if(CONFIG_I2C_ESP32)
    zephyr_sources(
      ../../components/esp_hal_i2c/i2c_hal_iram.c
      ../../components/esp_hal_i2c/i2c_hal.c
      )

    if(CONFIG_SOC_FAMILY_ESPRESSIF_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP)
      zephyr_sources(
        ../../components/esp_hal_i2c/${CONFIG_SOC_SERIES}/i2c_periph.c
        )
    endif()
  endif()

  if(CONFIG_I2S_ESP32)
    zephyr_sources(
      ../../components/esp_hal_i2s/i2s_hal.c
      ../../components/hal/hal_utils.c
      )

    if(CONFIG_SOC_FAMILY_ESPRESSIF_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP)
      zephyr_sources(
        ../../components/esp_hal_i2s/${CONFIG_SOC_SERIES}/i2s_periph.c
        ../../components/esp_driver_i2s/${CONFIG_SOC_SERIES}/i2s_retention.c
        )
    endif()
  endif()

  if(CONFIG_COUNTER_TMR_ESP32)
    zephyr_sources(
      ../../components/esp_hal_timg/timer_hal.c
      )
  endif()

  zephyr_sources_ifdef(CONFIG_UART_ESP32
    ../../components/esp_hal_uart/uart_hal.c
    ../../components/esp_hal_uart/uart_hal_iram.c
    ../../components/esp_hal_uart/${CONFIG_SOC_SERIES}/uart_periph.c
    )

  if(NOT CONFIG_MCUBOOT)
    zephyr_sources_ifdef(CONFIG_SOC_ESP32S31_HPCORE
      ../../components/esp_hw_support/modem/modem_clock.c
      ../../components/esp_hw_support/modem/port/${CONFIG_SOC_SERIES}/modem_clock_impl.c
      ../../components/esp_hw_support/port/${CONFIG_SOC_SERIES}/ocode_init.c
      )
  endif()

  zephyr_sources_ifdef(CONFIG_PWM_LED_ESP32
    ../../components/esp_hal_ledc/${CONFIG_SOC_SERIES}/ledc_periph.c
    ../../components/esp_hal_ledc/ledc_hal_iram.c
    ../../components/esp_hal_ledc/ledc_hal.c
    )

  if(CONFIG_MCPWM_ESP32)
    zephyr_sources(
      ../../components/esp_hal_mcpwm/mcpwm_hal.c
      )
  endif()

  zephyr_sources_ifdef(CONFIG_PCNT_ESP32
    ../../components/esp_hal_pcnt/pcnt_hal.c
    )

  zephyr_sources_ifdef(CONFIG_DAC_ESP32
    ../../components/esp_hal_ana_conv/${CONFIG_SOC_SERIES}/dac_periph.c
    )

  zephyr_sources_ifdef(CONFIG_COMPARATOR_ESP32_ANA_CMPR
    ../../components/esp_hal_ana_cmpr/${CONFIG_SOC_SERIES}/ana_cmpr_periph.c
    ../../components/esp_driver_gpio/src/gpio.c
    )

  zephyr_sources_ifdef(CONFIG_COMPARATOR_ESP32_ANA_CMPR_ZD
    ../../components/esp_hal_ana_cmpr/${CONFIG_SOC_SERIES}/ana_cmpr_periph.c
    ../../components/esp_driver_gpio/src/gpio.c
    )

  if (CONFIG_UDC_DWC2 OR CONFIG_UHC_DWC2)
    zephyr_sources(
    ../../components/esp_hal_usb/usb_utmi_hal.c
    )
  endif()

  zephyr_sources_ifdef(CONFIG_CAN_ESP32_TWAIFD
    ../../components/esp_hal_twai/twai_hal_v2.c
    ../../components/esp_hal_twai/${CONFIG_SOC_SERIES}/twai_periph.c
    )

  zephyr_sources_ifdef(CONFIG_INPUT_ESP32_TOUCH_SENSOR
    ../../components/esp_hal_touch_sens/esp32s31/touch_sensor_periph.c
    ../../components/esp_hal_touch_sens/touch_sens_hal.c
    )

  if (CONFIG_ESP32_TEMP)
    zephyr_include_directories(
    ../../components/esp_driver_tsens/include
    ../../components/esp_driver_tsens/src
    )

    zephyr_sources(
    ../../components/esp_driver_tsens/src/temperature_sensor.c
    )
  endif()

  if (CONFIG_ADC_ESP32)
    zephyr_include_directories(
    ../../components/esp_adc/${CONFIG_SOC_SERIES}/include
    ../../components/esp_adc/include
    ../../components/esp_adc/interface
    )

    zephyr_sources(
    ../../components/esp_hal_ana_conv/adc_hal.c
    ../../components/esp_hal_ana_conv/adc_oneshot_hal.c
    ../../components/esp_adc/adc_cali.c
    ../../components/esp_adc/adc_cali_curve_fitting.c
    ../../components/esp_adc/${CONFIG_SOC_SERIES}/adc_cali_line_fitting.c
    ../../components/esp_hal_ana_conv/${CONFIG_SOC_SERIES}/adc_efuse_hal.c
    ../../components/esp_hal_ana_conv/adc_hal_sw_weight.c
    ../../components/esp_hal_ana_conv/${CONFIG_SOC_SERIES}/adc_periph.c
    )
  endif()

  if(CONFIG_SOC_ESP32S31_LPCORE)
    zephyr_compile_definitions(IS_ULP_COCPU)
    zephyr_ld_options("-nostartfiles")
    zephyr_ld_options("-Wl,--no-warn-rwx-segments")
    zephyr_ld_options("-Wl,--gc-sections")
  endif()

  if(CONFIG_SOC_FAMILY_ESPRESSIF_ULP_ENABLED)
    zephyr_sources_ifdef(CONFIG_SOC_ESP32S31_HPCORE
      ../../components/ulp/lp_core/lp_core.c
      ../../components/ulp/lp_core/shared/ulp_lp_core_lp_timer_shared.c
      ../../components/ulp/lp_core/shared/ulp_lp_core_memory_shared.c
      ../../components/esp_hal_gpio/rtc_io_hal.c
      )

    zephyr_sources_ifdef(CONFIG_SOC_ESP32S31_LPCORE
      ../../components/ulp/subproject/components/lp_core/lp_core_interrupt.c
      ../../components/ulp/subproject/components/lp_core/lp_core_utils.c
      ../../components/ulp/subproject/components/lp_core/lp_core_print.c
      ../../components/ulp/subproject/components/lp_core/lp_core_uart.c
      ../../components/ulp/lp_core/shared/ulp_lp_core_lp_uart_shared.c
      ../../components/ulp/lp_core/shared/ulp_lp_core_lp_timer_shared.c
      ../../components/ulp/lp_core/shared/ulp_lp_core_memory_shared.c
      ../../components/esp_hal_gpio/rtc_io_hal.c
      ../../components/esp_hal_gpio/${CONFIG_SOC_SERIES}/rtc_io_periph.c
      ../../components/esp_hal_uart/uart_hal_iram.c
      ../../components/esp_hal_uart/uart_hal.c
      )
  endif()

  zephyr_sources_ifdef(CONFIG_SOC_ESP32S31_EMAC
    ../../components/esp_hal_emac/emac_hal.c
    ../../components/esp_hal_emac/${CONFIG_SOC_SERIES}/emac_periph.c
    ../../components/esp_hal_emac/${CONFIG_SOC_SERIES}/emac_clk.c
    )

  ## shared WIFI/BT/IEEE802154 resources
  if (CONFIG_BT_ESP32 OR CONFIG_WIFI_ESP32 OR CONFIG_IEEE802154_ESP32)
    zephyr_compile_definitions(CONFIG_ESP_COEX_ENABLED)

    zephyr_sources(
      ../../components/esp_phy/src/phy_init.c
      ../../components/esp_phy/src/lib_printf.c
      ../../components/esp_phy/src/phy_common.c
      ../../components/esp_phy/src/phy_override.c
      ../../components/esp_phy/${CONFIG_SOC_SERIES}/phy_init_data.c
      ../../components/esp_phy/${CONFIG_SOC_SERIES}/phy_sleep_retention.c
      ../../components/esp_sleep/sleep_modem.c
      ../../components/esp_sleep/port/${CONFIG_SOC_SERIES}/sleep_phy.c
      ../../components/esp_sleep/port/pau_regdma.c
      ../../components/esp_hal_pmu/${CONFIG_SOC_SERIES}/pau_hal.c
      ../../components/esp_coex/${CONFIG_SOC_SERIES}/esp_coex_adapter.c
      )

    if(CONFIG_ESP32_SW_COEXIST_ENABLE)
      zephyr_sources(../../components/esp_coex/src/lib_printf.c)
      zephyr_sources_ifdef(CONFIG_BUILD_ONLY_NO_BLOBS ../port/stubs/coex_stubs.c)

      esp_blobs_link(coexist)

      zephyr_link_libraries_ifndef(CONFIG_BUILD_ONLY_NO_BLOBS
        -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.coexist.ld
        )
    endif()

    esp_blobs_link(net80211 espnow core pp phy mesh)

    zephyr_link_libraries_ifndef(CONFIG_BUILD_ONLY_NO_BLOBS
      # wifi libs refer gcc libs symbols, so linked in libgcc
      gcc
        -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.pp.ld
        -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.phy.ld
        -T${CMAKE_CURRENT_SOURCE_DIR}/../../components/esp_rom/${CONFIG_SOC_SERIES}/ld/${CONFIG_SOC_SERIES}.rom.net80211.ld
      )
  endif()

  ## BT definitions
  if (CONFIG_BT_ESP32)

    zephyr_include_directories(
      ../../components/bt/porting/include
      )

    zephyr_sources(
      ../../components/esp_phy/src/btbb_init.c
      ../../components/bt/porting/mem/bt_osi_mem.c
      ../../components/bt/porting_btdm/controller/btdm_common/src/btdm_osal_zephyr.c
      ../../components/bt/porting_btdm/controller/btdm_common/src/btdm_coex.c
      ../../components/bt/porting_btdm/controller/btdm_common/src/btdm_external.c
      ../../components/bt/porting_btdm/controller/btdm_common/src/btdm_log.c
      ../../components/bt/porting_btdm/controller/btdm_common/src/btdm_lp.c
      ../../components/bt/porting_btdm/controller/ble/src/ble.c
      ../../components/bt/porting_btdm/controller/ble/src/ble_msys.c
      ../../components/bt/porting_btdm/transport/src/hci_transport.c
      ../../components/bt/porting_btdm/transport/driver/vhci/hci_driver_standard.c
      ../../components/bt/controller/${CONFIG_SOC_SERIES}/bt.c
      )

    if(CONFIG_BT_CLASSIC)
      zephyr_sources(
        ../../components/bt/porting_btdm/controller/bredr/src/bredr.c
        ../../components/bt/porting_btdm/controller/btdm_common/src/bredr_mempool.c
        ../../components/mbedtls/port/ecc/esp_ecc.c
        ../../components/esp_hal_security/ecc_hal.c
        ../port/crypto/esp_crypto_lock.c
        ../port/crypto/esp_crypto_periph_clk.c
        )
      zephyr_include_directories(
        ../../components/bt/porting_btdm/controller/bredr/include
        ../../components/mbedtls/port/include
        )
    endif()

    zephyr_compile_definitions(CONFIG_BT_ENABLED=1)
    zephyr_compile_definitions(CONFIG_BT_CONTROLLER_ENABLED=1)

    zephyr_sources_ifdef(CONFIG_BUILD_ONLY_NO_BLOBS
      ../port/stubs/bt_stubs.c
      ../port/stubs/phy_stubs.c
      )

    # bredr and ble, with btbb after them to resolve their baseband calls
    if(CONFIG_BT_CLASSIC)
      esp_blobs_link(bredr_app)
    endif()
    esp_blobs_link(ble_app btdm_common btbb)

  endif()

  ## IEEE 802.15.4 definitions
  if (CONFIG_IEEE802154_ESP32)
    zephyr_include_directories(
      ../../components/bt/porting/include
      )

    zephyr_sources(
      ../../components/esp_phy/src/btbb_init.c
      ../../components/esp_hal_ieee802154/${CONFIG_SOC_SERIES}/ieee802154_periph.c
      ../../components/ieee802154/esp_ieee802154.c
      ../../components/ieee802154/driver/esp_ieee802154_ack.c
      ../../components/ieee802154/driver/esp_ieee802154_dev.c
      ../../components/ieee802154/driver/esp_ieee802154_event.c
      ../../components/ieee802154/driver/esp_ieee802154_frame.c
      ../../components/ieee802154/driver/esp_ieee802154_pib.c
      ../../components/ieee802154/driver/esp_ieee802154_util.c
      ../../components/ieee802154/driver/esp_ieee802154_sec.c
      ../../components/ieee802154/driver/esp_ieee802154_timer.c
      )

    zephyr_sources_ifdef(CONFIG_BUILD_ONLY_NO_BLOBS
      ../port/stubs/bt_stubs.c
      ../port/stubs/ieee802154_stubs.c
      ../port/stubs/phy_stubs.c
      )

    zephyr_compile_definitions(CONFIG_IEEE802154_ENABLED)
    zephyr_compile_definitions(CONFIG_IEEE802154_RX_BUFFER_SIZE=${CONFIG_IEEE802154_ESP32_RX_BUFFER_SIZE})
    zephyr_compile_definitions(CONFIG_IEEE802154_CCA_MODE=${CONFIG_IEEE802154_ESP32_CCA_MODE})
    zephyr_compile_definitions(CONFIG_IEEE802154_CCA_THRESHOLD=${CONFIG_IEEE802154_ESP32_CCA_THRESHOLD})
    zephyr_compile_definitions(CONFIG_IEEE802154_PENDING_TABLE_SIZE=${CONFIG_IEEE802154_ESP32_PENDING_TABLE_SIZE})
    zephyr_compile_definitions(CONFIG_IEEE802154_INTERFACE_NUM=1)

    esp_blobs_link(btbb)
  endif()

  ## WIFI definitions
  if (CONFIG_WIFI_ESP32)

    set(WPA_SUPPLICANT_COMPONENT_DIR "../../components/wpa_supplicant")
    set(WPA_SUPPLICANT_SRCS "${WPA_SUPPLICANT_COMPONENT_DIR}/port/os_xtensa.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/port/eloop.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/ap_config.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/ieee802_1x.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/wpa_auth.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/wpa_auth_ie.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/pmksa_cache_auth.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/sta_info.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/ieee802_11.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/ap/comeback_token.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/sae.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/dragonfly.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/wpa_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/bitfield.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-siv.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha256-kdf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/ccmp.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-gcm.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/crypto_ops.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/dh_group5.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/dh_groups.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/ms_funcs.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha1-tlsprf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha256-tlsprf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha384-tlsprf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha256-prf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha1-prf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha384-prf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/md4-internal.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha1-tprf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_common/eap_wsc_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/ieee802_11_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/chap.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_mschapv2.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_peap.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_peap_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_tls.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_tls_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_ttls.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/mschapv2.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_fast.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/eap_peer/eap_fast_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/rsn_supp/pmksa_cache.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/rsn_supp/wpa.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/rsn_supp/wpa_ie.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/ext_password.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/uuid.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/wpabuf.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/wpa_debug.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/utils/json.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps_attr_build.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps_attr_parse.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps_attr_process.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps_dev_attr.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/src/wps/wps_enrollee.c"
      )

    if(CONFIG_ESP32_WIFI_ENABLE_SAE_PK)
      set(WPA_SUPPLICANT_SRCS ${WPA_SUPPLICANT_SRCS}
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/sae_pk.c"
        )
    endif()

    if(CONFIG_ESP32_WIFI_ENABLE_SAE_PK OR CONFIG_ESP32_WIFI_11KV_SUPPORT OR
       CONFIG_ESP32_WIFI_11R_SUPPORT)
      set(WPA_SUPPLICANT_SRCS ${WPA_SUPPLICANT_SRCS}
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/bss.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/scan.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_scan.c"
        )
    endif()

    if(CONFIG_ESP32_WIFI_RRM_SUPPORT)
      set(WPA_SUPPLICANT_SRCS ${WPA_SUPPLICANT_SRCS}
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/rrm.c"
        )
    endif()

    if(CONFIG_ESP32_WIFI_WNM_SUPPORT)
      set(WPA_SUPPLICANT_SRCS ${WPA_SUPPLICANT_SRCS}
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/wnm_sta.c"
        )
    endif()

    if(CONFIG_ESP32_WIFI_MBO_SUPPORT)
      set(WPA_SUPPLICANT_SRCS ${WPA_SUPPLICANT_SRCS}
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/common/mbo.c"
        )
    endif()

    if(CONFIG_ESP32_WIFI_11R_SUPPORT)
      set(WPA_SUPPLICANT_SRCS ${WPA_SUPPLICANT_SRCS}
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/rsn_supp/wpa_ft.c"
        )
    endif()

    set(ESP_SUPPLICANT_SRCS "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_eap_client.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_wpa_main.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_wpas_glue.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_common.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_wps.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_wpa3.c"
      "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_owe.c"
      )
    if(CONFIG_ESP32_WIFI_SOFTAP_SUPPORT)
        set(ESP_SUPPLICANT_SRCS ${ESP_SUPPLICANT_SRCS} "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/esp_hostap.c")
    endif()

    if(CONFIG_ESP32_WIFI_ENTERPRISE_MBEDTLS_TLS_CLIENT)
      set(TLS_SRCS
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/crypto/tls_mbedtls.c"
        )
    else()
      set(TLS_SRCS
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/asn1.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/bignum.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/pkcs1.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/pkcs5.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/pkcs8.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/rsa.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/tls_internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_client.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_client_read.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_client_write.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_common.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_cred.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_record.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/tlsv1_client_ocsp.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/tls/x509v3.c"
        )
    endif()

    if(CONFIG_ESP32_WIFI_MBEDTLS_CRYPTO)
      set(CRYPTO_SRCS
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/crypto/crypto_mbedtls.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/crypto/crypto_mbedtls-bignum.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/crypto/crypto_mbedtls-rsa.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/crypto/crypto_mbedtls-ec.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/esp_supplicant/src/crypto/fastpbkdf2.c"
         # Add internal RC4 as RC4 has been removed from mbedtls
         "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/rc4.c"
        )
        if(NOT CONFIG_MBEDTLS_CIPHER_DES_ENABLED)
          set(CRYPTO_SRCS ${CRYPTO_SRCS} "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/des-internal.c")
        endif()
        if(NOT CONFIG_MBEDTLS_MAC_CMAC_ENABLED AND NOT CONFIG_MBEDTLS_CMAC AND NOT CONFIG_PSA_WANT_ALG_CMAC)
            set(CRYPTO_SRCS ${CRYPTO_SRCS} "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-omac1.c")
        endif()
        if(NOT CONFIG_MBEDTLS_NIST_KW_C)
            set(CRYPTO_SRCS ${CRYPTO_SRCS}
            "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-wrap.c"
            "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-unwrap.c")
        endif()
        if(NOT CONFIG_MBEDTLS_NIST_KW_C OR NOT CONFIG_MBEDTLS_CMAC_C OR NOT CONFIG_MBEDTLS_CCM_C)
            set(CRYPTO_SRCS ${CRYPTO_SRCS} "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-ccm.c")
        endif()
    else()
      set(CRYPTO_SRCS
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/rc4.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-ctr.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-cbc.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-ccm.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-internal-dec.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-internal-enc.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-omac1.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-unwrap.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/aes-wrap.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/crypto_internal-cipher.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/crypto_internal-modexp.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/crypto_internal-rsa.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/crypto_internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/des-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/md4-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/md5-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/md5.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha1-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha1-pbkdf2.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha1.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha256-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha256.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha384-internal.c"
        "${WPA_SUPPLICANT_COMPONENT_DIR}/src/crypto/sha512-internal.c"
        )
    endif()

    zephyr_sources_ifdef(CONFIG_BUILD_ONLY_NO_BLOBS
      ../port/stubs/wifi_stubs.c
      ../port/stubs/esp_now_stubs.c
      ../port/stubs/phy_stubs.c
      ../port/stubs/mesh_stubs.c
      )

    zephyr_sources(
      ../../components/esp_wifi/${CONFIG_SOC_SERIES}/esp_adapter.c
      ../../components/esp_wifi/regulatory/esp_wifi_regulatory.c
      ../../components/esp_wifi/src/wifi_init.c
      ../../components/esp_wifi/src/lib_printf.c
      ../port/stubs/wifi_compat_stubs.c
      ${WPA_SUPPLICANT_SRCS}
      ${ESP_SUPPLICANT_SRCS}
      ${TLS_SRCS}
      ${CRYPTO_SRCS}
      )

    zephyr_sources_ifdef(CONFIG_WIFI_ESP32_MESH
      ../../components/esp_wifi/src/mesh_event.c
      )

    zephyr_compile_definitions(
      __ets__
      ESP_SUPPLICANT
      ESPRESSIF_USE
      IEEE8021X_EAPOL
      EAP_PEER_METHOD
      EAP_MSCHAPv2
      EAP_TTLS
      EAP_TLS
      EAP_PEAP
      USE_WPA2_TASK
      CONFIG_WPS
      USE_WPS_TASK
      CONFIG_ECC
      CONFIG_IEEE80211W
      CONFIG_SHA256
      CONFIG_NO_RADIUS
      CONFIG_CRYPTO_INTERNAL
      )

    zephyr_compile_definitions(CONFIG_ESP_WIFI_ENABLED)
    zephyr_compile_definitions(CONFIG_SOC_WIFI_SUPPORTED)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_MBEDTLS_CRYPTO CONFIG_CRYPTO_MBEDTLS)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENTERPRISE CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENTERPRISE_MBEDTLS_TLS_CLIENT CONFIG_MBEDTLS_TLS_ENABLED)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENTERPRISE_MBEDTLS_TLS_CLIENT CONFIG_MBEDTLS_TLS_CLIENT)
    zephyr_compile_definitions_ifdef(CONFIG_MBEDTLS_KEY_EXCHANGE_ECDHE_RSA_ENABLED CONFIG_MBEDTLS_KEY_EXCHANGE_ECDHE_RSA)
    zephyr_compile_definitions_ifdef(CONFIG_MBEDTLS_KEY_EXCHANGE_ECDHE_ECDSA_ENABLED CONFIG_MBEDTLS_KEY_EXCHANGE_ECDHE_ECDSA)
    zephyr_compile_definitions_ifdef(CONFIG_MBEDTLS_KEY_EXCHANGE_ECDHE_PSK_ENABLED CONFIG_MBEDTLS_KEY_EXCHANGE_ECDHE_PSK)
    zephyr_compile_definitions_ifndef(CONFIG_ESP32_WIFI_ENTERPRISE_MBEDTLS_TLS_CLIENT CONFIG_TLS_INTERNAL_CLIENT)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_GCMP_SUPPORT CONFIG_GCMP)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_GCMP_SUPPORT CONFIG_ESP_WIFI_GCMP_SUPPORT)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_GMAC_SUPPORT CONFIG_GMAC)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_GMAC_SUPPORT CONFIG_ESP_WIFI_GMAC_SUPPORT)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_SUITE_B CONFIG_SUITEB)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_SUITE_B_192 CONFIG_SUITEB192)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_BSS_MAX_IDLE_SUPPORT CONFIG_ESP_WIFI_BSS_MAX_IDLE_SUPPORT)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENABLE_WPA3_SAE CONFIG_WPA3_SAE)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENABLE_WPA3_OWE_STA CONFIG_OWE_STA)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENABLE_SAE_H2E CONFIG_SAE_H2E)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_ENABLE_SAE_PK CONFIG_SAE_PK)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_SOFTAP_SAE_SUPPORT CONFIG_SAE)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_WPA3_COMPATIBLE CONFIG_WPA3_COMPAT)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_11KV_SUPPORT CONFIG_IEEE80211KV)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_RRM_SUPPORT CONFIG_RRM)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_WNM_SUPPORT CONFIG_WNM)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_MBO_SUPPORT CONFIG_MBO)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_11R_SUPPORT CONFIG_IEEE80211R)
    zephyr_compile_definitions_ifdef(CONFIG_ESP32_WIFI_SCAN_CACHE CONFIG_ESP_WIFI_SCAN_CACHE)

  endif()

  zephyr_link_libraries_ifdef(CONFIG_NEWLIB_LIBC c)

endif()
