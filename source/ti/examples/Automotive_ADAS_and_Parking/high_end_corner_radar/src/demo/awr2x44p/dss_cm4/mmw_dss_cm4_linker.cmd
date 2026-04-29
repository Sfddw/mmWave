/*----------------------------------------------------------------------------*/
/* Linker Settings                                                            */
--retain="*(.intvecs)"

/*----------------------------------------------------------------------------*/
/* Section Configuration                                                      */
SECTIONS
{
    systemHeap : {} >> M4_RAM
    .l3ram: {} >> DSS_L3
    .dpc_l2Heap: { } >> DSS_L2
    .preProcBuf: {} >> M4_RAM
    .text.pow: {} >> DSS_L3_REUSABLE
    .text.sin: {} >> DSS_L3_REUSABLE
}
/*----------------------------------------------------------------------------*/

MEMORY
{
    DSS_L2  : ORIGIN = 0x80840000 , LENGTH = 0x00020000
}