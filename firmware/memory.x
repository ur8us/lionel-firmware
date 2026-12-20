/* Lionel RP2350. The final two flash sectors hold the settings.
   SRAM includes banks 8 and 9 at 0x20080000 and 0x20081000. */
MEMORY {
    FLASH : ORIGIN = 0x10000000, LENGTH = 16M - 8K
    RAM   : ORIGIN = 0x20000000, LENGTH = 520K
}
SECTIONS {
    .start_block : ALIGN(4) {
        KEEP(*(.start_block));
    } > FLASH
} INSERT AFTER .vector_table;
_stext = ADDR(.start_block) + SIZEOF(.start_block);
/* RP2350 ROM scans the first 4 KiB for the image definition. */
ASSERT(SIZEOF(.vector_table) + SIZEOF(.start_block) <= 4096, "Boot header exceeds ROM search area");

/* Reserve the DMA ring at the already aligned start of SRAM. */
SECTIONS {
    .capture_dma ORIGIN(RAM) (NOLOAD) : { KEEP(*(.capture_dma)); } > RAM
} INSERT BEFORE .data;

/* build.rs supplies the feature-dependent sizes in bytes. */
_stack_end = _stack_start - __lionel_stack_size;
__decoder_workspace_start = ALIGN(__euninit, 8);
__decoder_workspace_end = _stack_end;
ASSERT(__decoder_workspace_start <= __decoder_workspace_end, "Lionel core-0 stack overlaps static data");
ASSERT(__decoder_workspace_end - __decoder_workspace_start >= __lionel_workspace_min, "Insufficient Lionel decoder workspace");
