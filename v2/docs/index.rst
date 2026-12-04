libhal-arm-mcu v2 API documentation
===================================

This reference covers the v2 module APIs. Import ``hal.arm_mcu`` for all
supported peripherals, or import one of the modules below.

.. list-table::
   :widths: 30 70
   :header-rows: 1
   :stub-columns: 1

   * - Module
     - APIs
   * - :doc:`Cortex M <cortex_m/index>`
     - Core interrupts, timing, startup, and diagnostics.
   * - :doc:`STM32 Generic <stm32_generic/index>`
     - Shared STM32 implementations for buses, timers, motion, and DMA.
   * - :doc:`STM32F1 <stm32f1/index>`
     - STM32F1 peripherals, pins, clocks, power, and watchdog.

.. toctree::
   :hidden:
   :maxdepth: 2

   Cortex M <cortex_m/index>
   STM32 Generic <stm32_generic/index>
   STM32F1 <stm32f1/index>
