# Cortex M: interrupt

```{doxygenclass} hal::cortex_m::interrupt_mask_guard
```

```{doxygenconcept} hal::cortex_m::irq_enum
```

```{doxygenenum} hal::cortex_m::irq
```

```{doxygentypedef} hal::cortex_m::interrupt_pointer
```

```{doxygentypedef} hal::cortex_m::irq_t
```

```{doxygenvariable} hal::cortex_m::core_interrupts
```

## Interrupt priorities

```{doxygenstruct} hal::cortex_m::interrupt_priority_settings
:members:
```

```{doxygenfunction} hal::cortex_m::interrupt_priority(irq_t p_irq, interrupt_priority_settings p_settings)
```

```{doxygenfunction} hal::cortex_m::interrupt_priority(irq_enum auto p_irq, interrupt_priority_settings p_settings)
```

```{doxygenfunction} hal::cortex_m::interrupt_priority(irq_t p_irq)
```

```{doxygenfunction} hal::cortex_m::interrupt_priority(irq_enum auto p_irq)
```

## Interrupt handlers

```{doxygenfunction} hal::cortex_m::default_interrupt_handler
```

```{doxygenfunction} hal::cortex_m::hard_fault_handler
```

```{doxygenfunction} hal::cortex_m::memory_management_fault_handler
```

```{doxygenfunction} hal::cortex_m::bus_fault_handler
```

```{doxygenfunction} hal::cortex_m::usage_fault_handler
```

```{doxygenfunction} hal::cortex_m::interrupt_vector_table_initialized
```

```{doxygenfunction} hal::cortex_m::get_vector_table
```

```{doxygenfunction} hal::cortex_m::enable_interrupt(irq_t p_irq, interrupt_pointer p_handler)
```

```{doxygenfunction} hal::cortex_m::enable_interrupt(irq_enum auto p_irq, interrupt_pointer p_handler)
```

```{doxygenfunction} hal::cortex_m::disable_interrupt(irq_t p_irq)
```

```{doxygenfunction} hal::cortex_m::disable_interrupt(irq_enum auto p_irq)
```

```{doxygenfunction} hal::cortex_m::pend_interrupt(irq_t p_irq)
```

```{doxygenfunction} hal::cortex_m::pend_interrupt(irq_enum auto p_irq)
```

```{doxygenfunction} hal::cortex_m::is_interrupt_enabled(irq_t p_irq)
```

```{doxygenfunction} hal::cortex_m::is_interrupt_enabled(irq_enum auto p_irq)
```

```{doxygenfunction} hal::cortex_m::verify_vector_enabled(irq_t p_irq, interrupt_pointer p_handler)
```

```{doxygenfunction} hal::cortex_m::verify_vector_enabled(irq_enum auto p_irq, interrupt_pointer p_handler)
```

```{doxygenfunction} hal::cortex_m::revert_interrupt_vector_table
```

```{doxygenfunction} hal::cortex_m::initialize_interrupts(std::span< interrupt_pointer > p_vector_table)
```

```{cpp:namespace} hal::cortex_m
```

```{doxygengroup} NumericInterruptInitialization
:content-only:
```

## Enumeration interrupt APIs

```{doxygengroup} Enum
:content-only:
```
