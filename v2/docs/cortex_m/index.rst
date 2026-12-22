Cortex M APIs
=============

.. code-block:: cpp

   import hal.arm_mcu.cortex_m;

.. list-table::
   :widths: 30 70
   :header-rows: 0
   :stub-columns: 1

   * - Timing
     - :doc:`DWT counter <dwt_counter>`, :doc:`SysTick timer <systick_timer>`, :doc:`Waiter <waiter>`
   * - Interrupts and control
     - :doc:`Interrupts <interrupt>`, :doc:`System control <system_control>`
   * - Startup and diagnostics
     - :doc:`Startup <startup>`, :doc:`Stacktrace <stacktrace>`, :doc:`Standard I/O <stdio>`

.. toctree::
   :hidden:
   :maxdepth: 1

   dwt_counter
   interrupt
   stacktrace
   startup
   stdio
   system_control
   systick_timer
   waiter
