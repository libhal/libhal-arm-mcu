STM32 Generic APIs
==================

.. code-block:: cpp

   import hal.arm_mcu.stm32_generic;

.. list-table::
   :widths: 30 70
   :header-rows: 0
   :stub-columns: 1

   * - Buses
     - :doc:`I2C <i2c>`, :doc:`SPI <spi>`, :doc:`UART <uart>`
   * - Timing and motion
     - :doc:`Timer <timer>`, :doc:`Trigger timer <trigger_timer>`, :doc:`PWM <pwm>`, :doc:`Quadrature encoder <quadrature_encoder>`
   * - Data transfer
     - :doc:`DMA <dma>`

.. toctree::
   :hidden:
   :maxdepth: 1

   dma
   i2c
   pwm
   quadrature_encoder
   spi
   timer
   trigger_timer
   uart
