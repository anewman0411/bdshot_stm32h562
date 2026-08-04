/*
******************************************************************************
**
** @file        : STM32H562RGTX_FLASH.ld
**
** @brief       : Linker script for STM32H562RGTx Device
**                      1024Kbytes FLASH
**                      640Kbytes RAM  (SRAM1 256K + SRAM2 64K + SRAM3 320K)
**
**                Set heap size, stack size and stack location according
**                to application requirements.
**
**  Target      : STMicroelectronics STM32
**
******************************************************************************
*/

/* Entry Point */
ENTRY(Reset_Handler)

/* Highest address of the user mode stack */
_estack = ORIGIN(RAM) + LENGTH(RAM) - _Noinit_Size; /* end of "RAM" Ram type memory, minus the reserved .noinit block */

_Min_Heap_Size  = 0x600; /* required amount of heap  */
_Min_Stack_Size = 0x400; /* required amount of stack */

/* Reserved at the very top of physical RAM for .noinit: fixed-address,
   never-zeroed, never flash-loaded variables (debug markers, bootloader
   handoff flags like bootKey). Carving this out of _estack, rather than
   letting .noinit fall wherever the location counter lands after .data/.bss,
   is what keeps its address permanent - unlike .data/.bss, it will not shift
   when unrelated globals elsewhere in the code are added, removed, or
   resized. */
_Noinit_Size = 0x20;

/* Memories definition */
MEMORY
{
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 640K
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
}

/* Sections */
SECTIONS
{
  /* The startup code into "FLASH" Rom type memory */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >FLASH

  /* The program code and other data into "FLASH" Rom type memory */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbol at end of code */
  } >FLASH

  /* Constant data into "FLASH" Rom type memory */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >FLASH

  .ARM.extab :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* Used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections into "RAM" Ram type memory */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */
    *(.RamFunc)        /* .RamFunc sections */
    *(.RamFunc*)       /* .RamFunc* sections */

    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */

  } >RAM AT> FLASH

  /* Uninitialized data section into "RAM" Ram type memory */
  . = ALIGN(4);
  .bss :
  {
    /* This is used by the startup in order to initialize the .bss section */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)

    . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
  } >RAM

  /* User_heap_stack section, used to check that there is enough "RAM" Ram type memory left */
  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /* Fixed-address debug/handoff variables (e.g. bootKey, debug_test_variable):
     placed at _estack, i.e. immediately above the stack in the reserved
     _Noinit_Size block at the very top of physical RAM. NOLOAD means the
     linker assigns no flash storage and startup code does not zero it -
     whatever value is explicitly written in code persists across a soft
     reset, and the address never moves regardless of .data/.bss changes
     elsewhere. Placed last in this script (after the heap/stack overflow
     check) so its explicit high address doesn't perturb the location
     counter used by ._user_heap_stack's sizing. */
  /* The two named subsections are listed explicitly, and first, so each one
     has its own permanent address that a host-side tool can hardcode:
       _estack + 0x00 = 0x2009FFE0  debug_test_variable  (.noinit.debug)
       _estack + 0x04 = 0x2009FFE4  bootKey              (.noinit.bootkey)
     Relying on the *(.noinit*) glob instead would make the order depend on
     link order, so adding an unrelated no-init variable could silently move
     bootKey out from under flash_dfu.sh. Keep these two entries in this
     order; append new no-init variables after them, never before. */
  .noinit _estack (NOLOAD) :
  {
    . = ALIGN(4);
    KEEP(*(.noinit.debug))
    KEEP(*(.noinit.bootkey))
    *(.noinit)
    *(.noinit*)
    . = ALIGN(4);
  } >RAM

  /* Remove information from the compiler libraries */
  /DISCARD/ :
  {
    libc.a ( * )
    libm.a ( * )
    libgcc.a ( * )
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
