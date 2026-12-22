.. _RX-System-emulator:

RX System emulator
--------------------

Use the executable ``qemu-system-rx`` to simulate RX target. It has the GDB
simulator boards with an RX62N and the EK-RX74M_ evaluation board.

The GDB simulator (``gdbsim-r5f562n7``, ``gdbsim-r5f562n8``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This target emulated following devices.

-  R5F562N8 MCU

   -  On-chip memory (ROM 512KB, RAM 96KB)
   -  Interrupt Control Unit (ICUa)
   -  8Bit Timer x 1CH (TMR0,1)
   -  Compare Match Timer x 2CH (CMT0,1)
   -  Serial Communication Interface x 1CH (SCI0)

-  External memory 16MByte

The core defaults to the RX62N's (RXv1 with the FPU). ``-cpu`` selects
another core on the same board; the peripherals stay those of the RX62N.

-  ``rx62n``: RXv1 with the FPU
-  ``rxv1``: RXv1 without the FPU (RX100, RX200)
-  ``rxv2``: RXv2 with the FPU
-  ``rxv3``: RXv3 with the FPU and the double-precision FPU
-  ``rxv3e``: RXv3e with the FPU and the double-precision FPU

The units can be switched with the ``fpu`` and ``dfpu`` properties, for
example ``-cpu rxv3,dfpu=off``. RXv3 cores have 16 save register banks for
``save`` / ``rstr`` (as the RX72N); ``banks=N`` (0 to 256) changes that,
and ``banks=0`` makes the instructions undefined. Instructions of an ISA or unit the core
does not have raise the undefined instruction exception.

RXv2 and later cores have the exception table register (EXTB), which
moves the fixed vectors (all but reset), and the RXv2 instructions
``movli``/``movco``, ``stz``/``stnz`` with a register source, the
three-operand ``fadd``/``fsub``/``fmul``, ``fsqrt``, ``ftou`` and ``utof``.
RXv2 and later cores also have the second accumulator A1, 72-bit
accumulators and the RXv2 DSP instructions (``emaca``, ``emsba``,
``emula``, ``maclh``, ``msbhi``, ``msblh``, ``msblo``, ``mullh``,
``mvfacgu``, ``mvfaclo``, ``mvtacgu``, ``racl``, ``rdacl``, ``rdacw``, and
the A1 and shift forms of the RXv1 ones).

RXv3 and later cores add ``bfmov``, ``bfmovz``, the three-operand ``xor``
and the register bank save function (``save``, ``rstr``).

``rxv3e`` cores have the CPU side of the Protect Zone function: the root,
secure and non-secure worlds (WID), the control registers that each world
has its own copy of (ISP, INTB, BPC, BPSW, EXTB, IVC), the access rules of
the control registers per world, IVC, WPRI, TRCTB and WINTB, the
instructions ``trcall``, ``trrte``, ``trmvfc``, ``trmvtc`` and ``int Rs``,
and a 5-bit PSW.IPL (4 bits in the non-secure world). Interrupts that
cause world transitions, secure exceptions and the non-secure interrupt
control (IVC.NSIC) need interrupt controller and memory protection support
that the RX62N based boards do not have.

With ``dfpu`` (the default on ``rxv3`` and ``rxv3e``), the double-precision
FPU: DR0-DR15, the control registers DPSW, DCMR, DECNT and DEPC, and its 21
instructions. Double-precision floating-point exceptions are reported as an
interrupt request to the interrupt controller; the RX62N based boards have
no source for that request, so it is only recorded in DEPC and DECNT.

Example of ``qemu-system-rx`` usage for RX is shown below:

Download ``<u-boot_image_file>`` from
https://osdn.net/users/ysato/pf/qemu/dl/u-boot.bin.gz

Start emulation of rx-virt::
  qemu-system-rx -M gdbsim-r5f562n8 -bios <u-boot_image_file>

Download ``kernel_image_file`` from
https://osdn.net/users/ysato/pf/qemu/dl/zImage

Download ``device_tree_blob`` from
https://osdn.net/users/ysato/pf/qemu/dl/rx-virt.dtb

Start emulation of rx-virt::
  qemu-system-rx -M gdbsim-r5f562n8 \
      -kernel <kernel_image_file> -dtb <device_tree_blob> \
      -append "earlycon"

.. _EK-RX74M:

EK-RX74M (``ek-rx74m``)
~~~~~~~~~~~~~~~~~~~~~~~

The RX74M (R5K574MC, RXv3e) in the root world, as a reset leaves it, with the
memory and registers at their secure addresses:

-  Code MRAM 1 MB, RAM 1.5 MB, local RAM 256 KB
-  Interrupt controller (ICU): the vectors up to 255 by priority, the fast
   interrupt and the software interrupts SWINT and SWINT2
-  Clock generation circuit: main clock (24 MHz), MOCO, PLL1 output P and the
   dividers of the system clocks, with the write protection (PRCR_S)
-  Module stop (MSTPCRx): a stopped peripheral does not answer
-  Compare match timers CMT0 to CMT3 (interrupts of CMT0 and CMT1) and CMTW0,
   CMTW1 (the compare match with CMWCOR)
-  Clock frequency accuracy measurement circuit (CAC0 to CAC2)
-  I/O ports with the pin function selection (PmnPFS, PWPR_S)
-  General PWM timer GPTW0 to GPTW15: the sawtooth-wave PWM mode counting
   up, with the outputs on PF05 (GTIOC8B, the board's LED1) and P807
   (GTIOC14B, LED2)
-  16-bit A/D converter (ADC16H) unit 0 in the SAR mode, started by
   software: AN000 to AN035 from the properties ``an0-uv`` to ``an35-uv``
   of ``/machine/mcu/adc`` (microvolts of VREFH0 = 3.3 V), the
   self-diagnosis, the internal reference voltage, the temperature sensor
   and the D/A converter outputs
-  12-bit D/A converter (DAC12) channels 0 and 1, to the A/D converter
-  Temperature sensor (TEMPS) at the ``temperature`` property of
   ``/machine/mcu/temps`` (m°C, 25 °C by default), with an EK-RX74M's
   calibration data (TSCDR 1382, TSCDR2 830)

Oscillators, PLL1 and voltage scaling are ready at once. Memory protection
between the worlds, the non-secure addresses, the selectable and group
interrupts and all other peripherals are not modelled: their registers read
as 0, and ``-d unimp`` shows the accesses. RX74N programs run too, as far as
they use the devices above.

``-kernel`` loads an ELF file and starts it from its reset vector, or from
its entry point if it has none (a program in RAM). ``-bios`` loads a raw
image of the code MRAM. The guest's time only has a fixed relation to its
instructions with ``-icount``; ``shift=1`` is 500 MIPS::

  qemu-system-rx -M ek-rx74m -display none -icount shift=1 -kernel prog.elf
