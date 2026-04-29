/*----------------------------------------------------------------------------*/
/* Linker Settings                                                            */
--retain="*(.intvecs)"

/*----------------------------------------------------------------------------*/
/* Section Configuration                                                      */
SECTIONS
{
    .dssMCB: {} >> DSS_L3_BSS
    .customCode: {} >>  DSS_L3_REUSABLE
    .waveformConfig: {} >> DSS_L3_BSS
}
/*----------------------------------------------------------------------------*/
/*.demoSharedMem: { } >> HSRAM*/
