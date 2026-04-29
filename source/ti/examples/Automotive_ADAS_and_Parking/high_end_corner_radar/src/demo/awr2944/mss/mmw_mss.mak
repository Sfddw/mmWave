###################################################################################
# Millimeter Wave Demo
###################################################################################
.PHONY: mssDemo mssDemoClean
###################################################################################
# Setup the VPATH:
###################################################################################
vpath %.c ../utils \
          ./mss \
		  ./common \

MSS_CPU := R5F
MSS_CPU_INSTANCE := r5f

###################################################################################
# Additional libraries which are required to build the DEMO:
###################################################################################
MSS_MMW_DEMO_STD_LIBS = $($(MSS_CPU)_COMMON_STD_LIB) \
						-llibtestlogger_$(MMWAVE_SDK_DEVICE_TYPE).$($(MSS_CPU)_LIB_EXT)		\
						-llibmathutils.$($(MSS_CPU)_LIB_EXT) \
						-llibhsiheader_$(MMWAVE_SDK_DEVICE_TYPE).$($(MSS_CPU)_LIB_EXT) \
						-llibgtrack3D_$(MMWAVE_SDK_DEVICE_TYPE).$($(MSS_CPU)_LIB_EXT) \
						-lmmwavelink_$(MSS_CPU_INSTANCE).lib \
						-llibmathutils.$($(MSS_CPU)_LIB_EXT) \
						-lsdl.awr294x.r5f.ti-arm-clang.release.lib

MSS_MMW_DEMO_LOC_LIBS = $($(MSS_CPU)_COMMON_LOC_LIB)  \
						-Wl,-i$(MMWAVE_AWR294X_DFP_INSTALL_PATH)/ti/control/mmwavelink/lib \
						-Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/utils/mathutils/lib \
						-Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/utils/testlogger/lib \
						-Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/utils/hsiheader/lib \
						-Wl,-i../../alg/gtrack/lib/ \
						-Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/../mcu_plus_sdk_awr294x_10_00_00_07/source/sdl/lib

###################################################################################
# Millimeter Wave Demo
###################################################################################
MSS_MMW_DEMO_MAP         = awr2944_corner_radar_mss.map
MSS_MMW_DEMO_OUT         = awr2944_corner_radar_mss.$($(MSS_CPU)_EXE_EXT)
MSS_MMW_DEMO_RPRC        = awr2944_corner_radar_mss.rprc
MSS_MMW_DEMO_LINK_CMD    = mss/mmw_mss_linker.cmd \
						   mss/r5f_linker.cmd
MSS_MMW_DEMO_SOURCES     = mss_main.c \
						   gtrackAlloc.c \
                           mmwdemo_flash.c \
						   mss_tracker.c \
						   gtrackLog.c \
						   gtrackAlloc.c \
                           mmw_load_params.c \
						   mmw_common.c \
						   mss_mcan.c \
						   mcan_transceiver.c \
						   dpl_interface.c \
						   mss_ecc_esm_init.c

MSS_MMW_LINK_DEMO_SOURCES = $(MSS_MMW_DEMO_SOURCES) \
						   mmwdemo_rfparserDDMA.c \
						   mmwdemo_adcconfig.c \
						   mmwdemo_monitor.c \
						   mmw_link_config.c \
						   mmw_link_osal.c \
							mmw_link_mon.c

MSS_MMW_LINK_LVDS_DEMO_SOURCES = $(MSS_MMW_LINK_DEMO_SOURCES) \
							mmw_lvds_stream.c

MSS_MMW_DEMO_SOURCES_GEN  = ti_board_config.c	\
                            ti_board_open_close.c	\
                            ti_dpl_config.c	\
                            ti_drivers_config.c	\
                            ti_pinmux_config.c	\
                            ti_power_clock_config.c	\
                            ti_drivers_open_close.c

R5F_INCLUDE += -I${CURDIR} \
               -I${CURDIR}/.. \
               -I${CURDIR}/mss/mssgenerated \
               -I${MCU_PLUS_INSTALL_PATH}/source/networking/enet \
               -I${MCU_PLUS_INSTALL_PATH}/source/networking/enet/core \
               -I${MCU_PLUS_INSTALL_PATH}/source/networking/enet/utils \
               -I${MCU_PLUS_INSTALL_PATH}/source/networking/enet/utils/include
            
MSS_MMW_DEMO_DEPENDS   = $(addprefix $(PLATFORM_OBJDIR)/, $(MSS_MMW_DEMO_SOURCES:.c=.$($(MSS_CPU)_DEP_EXT)))
MSS_MMW_DEMO_OBJECTS   = $(addprefix $(PLATFORM_OBJDIR)/, $(MSS_MMW_DEMO_SOURCES:.c=.$($(MSS_CPU)_OBJ_EXT)))
MSS_MMW_DEMO_OBJECTS_GEN = $(addprefix $(PLATFORM_OBJDIR)/mssgenerated/, $(MSS_MMW_DEMO_SOURCES_GEN:.c=.$($(MSS_CPU)_OBJ_EXT)))
                

MSS_MMW_LINK_DEMO_DEPENDS   = $(addprefix $(PLATFORM_OBJDIR)/, $(MSS_MMW_LINK_DEMO_SOURCES:.c=.$($(MSS_CPU)_DEP_EXT)))
MSS_MMW_LINK_DEMO_OBJECTS   = $(addprefix $(PLATFORM_OBJDIR)/, $(MSS_MMW_LINK_DEMO_SOURCES:.c=.$($(MSS_CPU)_OBJ_EXT)))
MSS_MMW_LINK_DEMO_OBJECTS_GEN = $(addprefix $(PLATFORM_OBJDIR)/mssgenerated/, $(MSS_MMW_DEMO_SOURCES_GEN:.c=.$($(MSS_CPU)_OBJ_EXT)))

MSS_MMW_LINK_LVDS_DEMO_DEPENDS   = $(addprefix $(PLATFORM_OBJDIR)/, $(MSS_MMW_LINK_LVDS_DEMO_SOURCES:.c=.$($(MSS_CPU)_DEP_EXT)))
MSS_MMW_LINK_LVDS_DEMO_OBJECTS   = $(addprefix $(PLATFORM_OBJDIR)/, $(MSS_MMW_LINK_LVDS_DEMO_SOURCES:.c=.$($(MSS_CPU)_OBJ_EXT)))
MSS_MMW_LINK_LVDS_DEMO_OBJECTS_GEN = $(addprefix $(PLATFORM_OBJDIR)/mssgenerated/, $(MSS_MMW_DEMO_SOURCES_GEN:.c=.$($(MSS_CPU)_OBJ_EXT)))

###################################################################################
# Build the Millimeter Wave Demo
###################################################################################
mssDemo: $(MSS_CPU)_CFLAGS += -DDebugP_LOG_ENABLED -DMMWDEMO_DDM -DTRACKER_ON_MSS
mssDemo: buildDirectories mssbuildDirectories $(MSS_MMW_DEMO_OBJECTS) $(MSS_MMW_DEMO_OBJECTS_GEN)
	$($(MSS_CPU)_LD) $($(MSS_CPU)_LDFLAGS) $(MSS_MMW_DEMO_LOC_LIBS) -Wl,-m=$(MSS_MMW_DEMO_MAP) \
	-o $(MSS_MMW_DEMO_OUT) $(MSS_MMW_DEMO_OBJECTS) $(MSS_MMW_DEMO_OBJECTS_GEN) $(MSS_MMW_DEMO_STD_LIBS) \
	$(MSS_MMW_DEMO_LINK_CMD)
	@echo '******************************************************************************'
	@echo 'Built the MSS for Millimeter Wave Demo'
	@echo '******************************************************************************'

###################################################################################
# Build the Millimeter Wave Demo with mmWaveLink
###################################################################################
mssLinkDemo: $(MSS_CPU)_CFLAGS += -DDebugP_LOG_ENABLED -DMMWDEMO_DDM -DTRACKER_ON_MSS -DMMWAVELINK_ON_MSS
mssLinkDemo: buildDirectories mssbuildDirectories $(MSS_MMW_LINK_DEMO_OBJECTS) $(MSS_MMW_LINK_DEMO_OBJECTS_GEN)
	$($(MSS_CPU)_LD) $($(MSS_CPU)_LDFLAGS) $(MSS_MMW_DEMO_LOC_LIBS) -Wl,-m=$(MSS_MMW_DEMO_MAP) \
	-o $(MSS_MMW_DEMO_OUT) $(MSS_MMW_LINK_DEMO_OBJECTS) $(MSS_MMW_LINK_DEMO_OBJECTS_GEN) $(MSS_MMW_DEMO_STD_LIBS) \
	$(MSS_MMW_DEMO_LINK_CMD)
	@echo '******************************************************************************'
	@echo 'Built the MSS for Millimeter Wave Demo with mmWaveLink'
	@echo '******************************************************************************'

###################################################################################
# Build the Millimeter Wave Demo with mmWaveLink and LVDS Streaming
###################################################################################
mssLinkLVDSDemo: $(MSS_CPU)_CFLAGS += -DDebugP_LOG_ENABLED -DMMWDEMO_DDM -DTRACKER_ON_MSS -DMMWAVELINK_ON_MSS -DLVDS_STREAM
mssLinkLVDSDemo: buildDirectories mssbuildDirectories $(MSS_MMW_LINK_LVDS_DEMO_OBJECTS) $(MSS_MMW_LINK_LVDS_DEMO_OBJECTS_GEN)
	$($(MSS_CPU)_LD) $($(MSS_CPU)_LDFLAGS) $(MSS_MMW_DEMO_LOC_LIBS) -Wl,-m=$(MSS_MMW_DEMO_MAP) \
	-o $(MSS_MMW_DEMO_OUT) $(MSS_MMW_LINK_LVDS_DEMO_OBJECTS) $(MSS_MMW_LINK_LVDS_DEMO_OBJECTS_GEN) $(MSS_MMW_DEMO_STD_LIBS) \
	$(MSS_MMW_DEMO_LINK_CMD)
	@echo '******************************************************************************'
	@echo 'Built the MSS for Millimeter Wave Demo with mmWaveLink and LVDS Streaming'
	@echo '******************************************************************************'

###################################################################################
# Build the Millimeter Wave Demo with Object data streaming over CAN
###################################################################################
mssLinkDemoCAN: $(MSS_CPU)_CFLAGS += -DDebugP_LOG_ENABLED -DMMWDEMO_DDM -DTRACKER_ON_MSS -DMMWAVELINK_ON_MSS -DCAN_STREAM
mssLinkDemoCAN: buildDirectories mssbuildDirectories $(MSS_MMW_LINK_DEMO_OBJECTS) $(MSS_MMW_LINK_DEMO_OBJECTS_GEN)
	$($(MSS_CPU)_LD) $($(MSS_CPU)_LDFLAGS) $(MSS_MMW_DEMO_LOC_LIBS) -Wl,-m=$(MSS_MMW_DEMO_MAP) \
	-o $(MSS_MMW_DEMO_OUT) $(MSS_MMW_LINK_DEMO_OBJECTS) $(MSS_MMW_LINK_DEMO_OBJECTS_GEN) $(MSS_MMW_DEMO_STD_LIBS) \
	$(MSS_MMW_DEMO_LINK_CMD)
	@echo '*****************************************************************************************'
	@echo 'Built the MSS for Millimeter Wave Demo with mmWaveLink and Object data streaming over CAN'
	@echo '*****************************************************************************************'

###################################################################################
# Cleanup the Millimeter Wave Demo
###################################################################################
mssDemoClean:
	@echo 'Cleaning the Millimeter Wave Demo MSS Objects'
	@rm -f $(MSS_MMW_DEMO_OBJECTS) $(MSS_MMW_DEMO_OBJECTS_GEN) $(MSS_MMW_DEMO_MAP) 
	@rm -f $(MSS_MMW_DEMO_OUT) $(MSS_MMW_DEMO_DEPENDS) $(MSS_MMW_DEMO_ROV_XS)
	@rm -f $(MSS_MMW_LINK_LVDS_DEMO_OBJECTS) $(MSS_MMW_LINK_DEMO_OBJECTS)
	@$(DEL) $(PLATFORM_OBJDIR)


###################################################################################
# Dependency handling
###################################################################################
-include $(MSS_MMW_DEMO_DEPENDS)

