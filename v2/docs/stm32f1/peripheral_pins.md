# STM32F1: Pins of each peripheral

These are the pins that the drivers in `hal::stm32f1` can use. The chip can
connect some of its peripherals to other pins too, but the drivers don't support
those yet.

Small packages don't have every pin. For example, a 48-pin STM32F103C8 has ports
A and B, but only PC13 to PC15, PD0 and PD1 of the others.

## Any pin

`output_pin`, `input_pin` and `edge_triggered_interrupt` work with every pin.

- **Interrupts:** only one port can use each pin number at a time. PA0 and PB0
  can't both have an interrupt, but PA0 and PB1 can.
- **Debugging:** PA13 and PA14 connect the debugger. If you use them for
  something else, you can't debug your program anymore.

## Fixed pins

These drivers always use the same pins for each peripheral.

| Driver | Peripheral | Pins |
| --- | --- | --- |
| `usart` | `usart1` | TX: PA9, RX: PA10 |
| `usart` | `usart2` | TX: PA2, RX: PA3 |
| `usart` | `usart3` | TX: PB10, RX: PB11 |
| `polled_spi` and `dma_spi` | `spi1` | SCK: PA5, CIPO: PA6, COPI: PA7 |
| `polled_spi` and `dma_spi` | `spi2` | SCK: PB13, CIPO: PB14, COPI: PB15 |
| `polled_spi` and `dma_spi` | `spi3` | SCK: PB3, CIPO: PB4, COPI: PB5 |
| `polled_i2c` and `dma_i2c` | `i2c1` | SCL: PB6, SDA: PB7 |
| `polled_i2c` and `dma_i2c` | `i2c2` | SCL: PB10, SDA: PB11 |
| `usb` | USB | D-: PA11, D+: PA12 |

- **`spi3`:** of the STM32F103 chips, only those with at least 256 KB of flash
  memory have it. An STM32F103C8 doesn't.
- **`usart3` and `i2c2`** use the same pins, so a program can only use one of
  them.

## Pins that you choose

### CAN

Choose one of these pairs with `can_settings::pins`.

| TX | RX |
| --- | --- |
| PA12 | PA11 |
| PB9 | PB8 |
| PD1 | PD0 |

If your chip has fewer than 100 pins, check its datasheet before you use PD1 and
PD0 for CAN.

### ADC

`adc1` and `adc2` can both measure PA0 to PA7, PB0, PB1, and PC0 to PC5.

### PWM and quadrature encoders

Each pin belongs to one channel of a timer. `pwm` can use all four channels, and
`quadrature_encoder` uses channels 1 and 2.

| Timer | Channel 1 | Channel 2 | Channel 3 | Channel 4 |
| --- | --- | --- | --- | --- |
| `timer1` | PA8, PE9 | PA9, PE11 | PA10, PE13 | PA11, PE14 |
| `timer2` | PA0, PA15 | PA1, PB3 | PA2, PB10 | PA3, PB11 |
| `timer3` | PA6, PB4, PC6 | PA7, PB5, PC7 | PB0, PC8 | PB1, PC9 |
| `timer4` | PB6, PD12 | PB7, PD13 | PB8, PD14 | PB9, PD15 |
| `timer5` | PA0 | PA1 | PA2 | PA3 |
| `timer8` | PC6 | PC7 | PC8 | PC9 |

Of the STM32F103 chips, only those with at least 256 KB of flash memory have
`timer5` and `timer8`.

Not all pins of a timer work together. If yours don't, your program doesn't
compile, and the error message says why.
