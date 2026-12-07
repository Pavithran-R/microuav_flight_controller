/* Minimal STM32H753 memory-region verification linker script (per ST RM0433) */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 2048K
    ITCM    (rwx) : ORIGIN = 0x00000000, LENGTH = 64K
    DTCM    (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    AXI_RAM (rwx) : ORIGIN = 0x24000000, LENGTH = 512K
    D2_RAM  (rwx) : ORIGIN = 0x30000000, LENGTH = 288K
    D3_RAM  (rwx) : ORIGIN = 0x38000000, LENGTH = 64K
}

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH

    .dtcm_fast (NOLOAD) : ALIGN(8) { *(.dtcm_fast*) } > DTCM
    .dtcm_ekf  (NOLOAD) : ALIGN(8) { *(.dtcm_ekf*) }  > DTCM
    .data : { *(.data*) } > DTCM AT > FLASH
    .bss  (NOLOAD) : { *(.bss*) *(COMMON) } > DTCM

    .axi_log   (NOLOAD) : ALIGN(32) { *(.axi_log*) }  > AXI_RAM
    .axi_core  (NOLOAD) : ALIGN(8)  { *(.axi_core*) } > AXI_RAM
    .d2_comm   (NOLOAD) : ALIGN(32) { *(.d2_comm*) }  > D2_RAM

    ASSERT(SIZEOF(.dtcm_ekf) <= 32K, "EKF workspace exceeds 32 KiB DTCM budget")
    ASSERT(SIZEOF(.d2_comm)  <= 32K, "IPC channel reserve exceeds 32 KiB D2 budget")
}
