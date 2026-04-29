/*----------------------------------------------------------------------------*/
/* Linker Settings                                                            */
--retain="*(.intvecs)"

/*----------------------------------------------------------------------------*/
/* Section Configuration                                                      */
SECTIONS
{
    .lvds_stream:
    {
        "drivers.awr294x.c66.ti-c6000.release.lib"<cbuff_edma.obj>
        "drivers.awr294x.c66.ti-c6000.release.lib"<cbuff_lvds.obj>
        "drivers.awr294x.c66.ti-c6000.release.lib"<cbuff_transfer.obj>
        "drivers.awr294x.c66.ti-c6000.release.lib"<cbuff.obj>
        "mmw_lvds_stream.oe66"
        "mmwdemo_rfparserDDMA.oe66"
        "mmw_load_params.oe66"
    } >> MSS_L2
}