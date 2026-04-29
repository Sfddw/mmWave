###################################################################################
# Millimeter Wave Demo
###################################################################################

.PHONY: dssCM4Demo dssCM4DemoClean dssCM4DemoObjClean dssCM4DemoEnet

###################################################################################
# Setup the VPATH:
###################################################################################

vpath %.c ../utils \
          ../../datapath/dpc/objdethwaDDMA/src \
		  ./dss_cm4

M4_CPU := M4
M4_CPU_INSTANCE := m4

###################################################################################
# Additional libraries which are required to build the DEMO:
###################################################################################
M4_MMW_DEMO_STD_LIBS = $($(M4_CPU)_COMMON_STD_LIB) \
						-llibmathutils.$($(M4_CPU)_LIB_EXT) \
						-llibdpedma_hwa_$(MMWAVE_SDK_DEVICE_TYPE).$($(M4_CPU)_LIB_EXT) \

M4_MMW_DEMO_LOC_LIBS = $($(M4_CPU)_COMMON_LOC_LIB) \
						-Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/utils/mathutils/lib \
						-Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/datapath/dpedma/lib \

M4_MMW_DEMO_DP_LIBS = -llibrangeproc_hwa_ddma_$(MMWAVE_SDK_DEVICE_TYPE).$($(M4_CPU)_LIB_EXT) \
						   -llibdopplerproc_hwa_ddma_$(MMWAVE_SDK_DEVICE_TYPE).$($(M4_CPU)_LIB_EXT) \
						   -llibrangecfarproc_hwa_ddma_$(MMWAVE_SDK_DEVICE_TYPE).$($(M4_CPU)_LIB_EXT) \

M4_MMW_DEMO_DP_LOC_LIBS = -Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/datapath/dpu/rangeprocDDMA/lib \
							  -Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/datapath/dpu/dopplerprocDDMA/lib \
							  -Wl,-i$(MMWAVE_SDK_INSTALL_PATH)/ti/datapath/dpu/rangecfarprocDDMA/lib \

M4_MMW_DEMO_LIBS = $(M4_MMW_DEMO_STD_LIBS) \
						$(M4_MMW_DEMO_DP_LIBS) \

M4_MMW_DEMO_DDM_LOC_LIBS = $(M4_MMW_DEMO_LOC_LIBS) \
							$(M4_MMW_DEMO_DP_LOC_LIBS) \

###################################################################################
# Millimeter Wave Demo
###################################################################################
M4_MMW_CFG_PREFIX       = mmw_dss_cm4
M4_MMW_DEMO_MAP         = $(MMWAVE_SDK_DEVICE_TYPE)_mmw_demo_dss_cm4.map
M4_MMW_DEMO_OUT         = $(MMWAVE_SDK_DEVICE_TYPE)_mmw_demo_dss_cm4.$($(M4_CPU)_EXE_EXT)
M4_MMW_DEMO_RPRC        = $(MMWAVE_SDK_DEVICE_TYPE)_mmw_demo_dss_cm4.rprc
M4_MMW_DEMO_CMD         = dss_cm4/mmw_dss_cm4_linker.cmd

M4_MMW_ENET_DEMO_MAP    = $(MMWAVE_SDK_DEVICE_TYPE)_mmw_demo_dss_cm4_Enet.map
M4_MMW_ENET_DEMO_OUT    = $(MMWAVE_SDK_DEVICE_TYPE)_mmw_demo_dss_cm4_Enet.$($(M4_CPU)_EXE_EXT)
M4_MMW_ENET_DEMO_RPRC   = $(MMWAVE_SDK_DEVICE_TYPE)_mmw_demo_dss_cm4_Enet.rprc
M4_MMW_ENET_DEMO_CMD    = $(MMWAVE_SDK_INSTALL_PATH)/ti/platform/$(MMWAVE_SDK_DEVICE_TYPE)/m4_linker_enet.cmd

M4_MMW_DEMO_SOURCES = dss_cm4_main.c \
						  objectdetection.c \
						  mmw_common.c

M4_MMW_DEMO_SOURCES_GEN  = ti_board_config.c	\
							ti_board_open_close.c	\
							ti_dpl_config.c	\
							ti_drivers_config.c	\
							ti_pinmux_config.c	\
							ti_power_clock_config.c	\
							ti_drivers_open_close.c

M4_MMW_DEMO_DEPENDS = $(addprefix $(PLATFORM_OBJDIR)/, $(M4_MMW_DEMO_SOURCES:.c=.$($(M4_CPU)_DEP_EXT)))
M4_MMW_DEMO_OBJECTS = $(addprefix $(PLATFORM_OBJDIR)/, $(M4_MMW_DEMO_SOURCES:.c=.$($(M4_CPU)_OBJ_EXT)))
M4_MMW_DEMO_OBJECTS_GEN = $(addprefix $(PLATFORM_OBJDIR)/m4generated/, $(M4_MMW_DEMO_SOURCES_GEN:.c=.$($(M4_CPU)_OBJ_EXT)))

# Include OOB Demo Path
M4_COMMON_INCLUDE     += -I${CURDIR}/../..  -I${CURDIR}/.. \
                    -I${CURDIR} \
                    -I${CURDIR}/dss_cm4/m4generated

###################################################################################
# Build the Millimeter Wave Demo
###################################################################################
dssCM4Demo: $(M4_CPU)_CFLAGS += -DDebugP_LOG_ENABLED \
							-DMMWDEMO

dssCM4Demo: buildDirectories m4buildDirectories $(M4_MMW_DEMO_OBJECTS) $(M4_MMW_DEMO_OBJECTS_GEN)
		$($(M4_CPU)_LD) $($(M4_CPU)_LDFLAGS) $(M4_MMW_DEMO_DDM_LOC_LIBS) -Wl,-m=$(M4_MMW_DEMO_MAP) \
		-o $(M4_MMW_DEMO_OUT) $(M4_MMW_DEMO_OBJECTS) $(M4_MMW_DEMO_OBJECTS_GEN) \
		$(M4_MMW_DEMO_LIBS) $(PLATFORM_$(M4_CPU)_LINK_CMD) $(M4_MMW_DEMO_CMD)
		@echo '******************************************************************************'
		@echo 'Built the M4 for Millimeter Wave Demo'
		@echo '******************************************************************************'

###################################################################################
# Build Ethernet stream enabled Millimeter Wave Demo
###################################################################################
dssCM4DemoEnet: $(M4_CPU)_CFLAGS += -DDebugP_LOG_ENABLED \
							-DMMWDEMO \
							-DENET_STREAM

dssCM4DemoEnet: buildDirectories m4buildDirectories $(M4_MMW_DEMO_OBJECTS) $(M4_MMW_DEMO_OBJECTS_GEN)
		$($(M4_CPU)_LD) $($(M4_CPU)_LDFLAGS) $(M4_MMW_DEMO_DDM_LOC_LIBS) -Wl,-m=$(M4_MMW_ENET_DEMO_MAP) \
		-o $(M4_MMW_ENET_DEMO_OUT) $(M4_MMW_DEMO_OBJECTS) $(M4_MMW_DEMO_OBJECTS_GEN) \
		$(M4_MMW_DEMO_LIBS) $(M4_MMW_ENET_DEMO_CMD) $(M4_MMW_DEMO_CMD)
		@echo '******************************************************************************'
		@echo 'Built the M4 for Millimeter Wave Demo for Enet'
		@echo '******************************************************************************'

###################################################################################
# Cleanup the Millimeter Wave Demo
###################################################################################
dssCM4DemoClean:
	@echo 'Cleaning the Millimeter Wave Demo M4 Objects'
	@rm -f $(M4_MMW_DEMO_OBJECTS) $(M4_MMW_DEMO_OBJECTS_GEN)
	@rm -f $(M4_MMW_DEMO_MAP) $(M4_MMW_DEMO_OUT) $(M4_MMW_DEMO_DEPENDS)
	@rm -f $(M4_MMW_ENET_DEMO_MAP) $(M4_MMW_ENET_DEMO_OUT)
	@$(DEL) $(PLATFORM_OBJDIR)

dssCM4DemoObjClean:
	@echo 'Cleaning the Millimeter Wave Demo M4 Objects'
	@rm -f $(M4_MMW_DEMO_OBJECTS) $(M4_MMW_DEMO_OBJECTS_GEN)
	@rm -f $(M4_MMW_DEMO_DEPENDS)
	@$(DEL) $(PLATFORM_OBJDIR)

###################################################################################
# Dependency handling
###################################################################################
-include $(M4_MMW_DEMO_DEPENDS)
