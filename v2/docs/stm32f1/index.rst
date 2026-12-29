STM32F1 APIs
============

.. code-block:: cpp

   import hal.arm_mcu.stm32f1;

.. list-table::
   :widths: 30 70
   :header-rows: 0
   :stub-columns: 1

   * - Signals and pins
     - :doc:`Pins of each peripheral <peripheral_pins>`, :doc:`ADC <adc>`, :doc:`GPIO <gpio>`, :doc:`Pin <pin>`
   * - Communication
     - :doc:`CAN <can>`, :doc:`I2C <i2c>`, :doc:`SPI <spi>`, :doc:`USART <usart>`, :doc:`USB <usb>`
   * - Timing and motion
     - :doc:`Timer <timer>`, :doc:`RTC clock <rtc_clock>`, :doc:`PWM <pwm>`, :doc:`Quadrature encoder <quadrature_encoder>`
   * - System control
     - :doc:`Clock <clock>`, :doc:`Power <power>`, :doc:`Independent watchdog <independent_watchdog>`
   * - Data transfer and definitions
     - :doc:`DMA <dma>`, :doc:`Constants <constants>`

.. toctree::
   :hidden:
   :maxdepth: 1

   adc
   can
   clock
   constants
   dma
   gpio
   i2c
   independent_watchdog
   peripheral_pins
   pin
   power
   pwm
   quadrature_encoder
   rtc_clock
   spi
   timer
   usart
   usb
