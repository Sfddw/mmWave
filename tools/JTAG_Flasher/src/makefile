##################################################################################
# QSPIFLASH makefile
##################################################################################
ifeq ($(CCS_MAKEFILE_BASED_BUILD), 1)
ifeq ($(OS),Windows_NT)
include $(MMWAVE_SDK_INSTALL_PATH)/scripts/windows/setenv.mak
else
include $(MMWAVE_SDK_INSTALL_PATH)/scripts/unix/setenv.mak
endif
endif

include $(MMWAVE_SDK_INSTALL_PATH)/ti/common/mmwave_sdk.mak
include $(MMWAVE_SDK_DEVICE_TYPE)/mssTest.mak

###################################################################################
# Standard Targets which need to be implemented by each mmWave SDK module. This
# plugs into the release scripts.
###################################################################################
.PHONY: all clean help
.NOTPARALLEL:

# Clean: This cleans all the objects
clean: mssTestClean

# Build driver and all the unit tests
all: mssTest

# Help: This displays the MAKEFILE Usage.
help:
	@echo '****************************************************************************************'
	@echo '* Makefile Targets for the JTAG FLASHER '
	@echo 'clean    -> Clean out all the objects'
	@echo 'all      -> Builds the program'
	@echo '****************************************************************************************'
