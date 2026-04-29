###################################################################################
# mmWave Demo Level makefile
###################################################################################
ifeq ($(CCS_MAKEFILE_BASED_BUILD), 1)
ifeq ($(OS),Windows_NT)
include $(MMWAVE_SDK_INSTALL_PATH)/scripts/windows/setenv.mak
else
include $(MMWAVE_SDK_INSTALL_PATH)/scripts/unix/setenv.mak
endif
endif

PROC_CHAIN := DDMA
M4_RELEASE_OPT = 1

include $(MMWAVE_SDK_INSTALL_PATH)/ti/common/mmwave_sdk.mak
include ./mss/mmw_mss.mak
include ./dss_cm4/mmw_dss_cm4.mak
include ./dss/mmw_dss.mak

MMW_DEMO_BIN         = awr2e44p_corner_radar.appimage

BOOTIMAGE_TEMP_OUT_FILE  = temp_stdout.txt
OUTRPRC_CMD = $(SYSCFG_NODE) $(MCU_PLUS_INSTALL_PATH)/tools/boot/out2rprc/elf2rprc.js
MULTI_CORE_IMAGE_GEN = $(SYSCFG_NODE) $(MCU_PLUS_INSTALL_PATH)/tools/boot/multicoreImageGen/multicoreImageGen.js

#Sign and encrypt the appimage for authentication and decryption in HS-SE devices
SIGNING_TOOL_PATH=$(MCU_PLUS_INSTALL_PATH)/tools/boot/signing
KD_SALT=$(SIGNING_TOOL_PATH)/kd_salt.txt
APP_SIGNING_KEY=$(SIGNING_TOOL_PATH)/mcu_custMpk.pem
APP_ENCRYPTION_KEY=$(SIGNING_TOOL_PATH)/mcu_custMek.key
APP_IMAGE_SIGN_CMD = $(SIGNING_TOOL_PATH)/mcu_appimage_x509_cert_gen.py

ENC_ENABLED?=no
RSASSAPSS_ENABLED?=no
APP_SIGNING_HASH_ALGO?=sha512
APP_SIGNING_SALT_LENGTH?=0
APP_SIGNING_KEY_KEYRING_ID?=0
APP_ENCRYPTION_KEY_KEYRING_ID?=0
MMW_DEMO_BIN_HS      =  $(MMW_DEMO_BIN).hs
MMW_ENET_DEMO_BIN_HS =  $(MMW_ENET_DEMO_BIN).hs

ifeq ($(OS),Windows_NT)
PYTHON=python
else
PYTHON=python3
endif

###################################################################################
# Standard Targets which need to be implemented by each mmWave SDK module. This
# plugs into the release scripts.
###################################################################################
.PHONY: all clean
.NOTPARALLEL:

# for AWR2E44P by default mmwavelink runs on DSS, so use dssLinkDemo for gmake command
mmwDemo: mssDemo dssCM4Demo dssLinkDemo
mmwDemoCAN: mssDemoCAN dssCM4Demo dssLinkDemo
	
bin:
	$(OUTRPRC_CMD) $(MSS_MMW_DEMO_OUT) >> $(BOOTIMAGE_TEMP_OUT_FILE)
	$(OUTRPRC_CMD) $(M4_MMW_DEMO_OUT) >> $(BOOTIMAGE_TEMP_OUT_FILE)
	$(OUTRPRC_CMD) $(DSS_MMW_DEMO_OUT) >> $(BOOTIMAGE_TEMP_OUT_FILE)
	$(MULTI_CORE_IMAGE_GEN) --devID 55 --out $(MMW_DEMO_BIN) $(MSS_MMW_DEMO_RPRC)@0 $(M4_MMW_DEMO_RPRC)@2 $(DSS_MMW_DEMO_RPRC)@1 $(AWR2X44P_RADARSS_IMAGE_BIN)@3  >> $(BOOTIMAGE_TEMP_OUT_FILE)
	@$(DEL) $(MSS_MMW_DEMO_RPRC) $(M4_MMW_DEMO_RPRC) $(DSS_MMW_DEMO_RPRC) $(BOOTIMAGE_TEMP_OUT_FILE)
ifeq ($(ENC_ENABLED),no)
ifeq ($(RSASSAPSS_ENABLED),no)
	@echo App-image signing: Encryption is disabled.
	$(PYTHON) $(APP_IMAGE_SIGN_CMD) --bin $(MMW_DEMO_BIN) --key $(APP_SIGNING_KEY) --sign_key_id $(APP_SIGNING_KEY_KEYRING_ID) --hash_algo $(APP_SIGNING_HASH_ALGO) --output $(MMW_DEMO_BIN_HS)
else
	@echo App-image signing: Encryption is disabled. RSASSAPSS is enabled.
	$(PYTHON) $(APP_IMAGE_SIGN_CMD) --bin $(MMW_DEMO_BIN) --key $(APP_SIGNING_KEY) --sign_key_id $(APP_SIGNING_KEY_KEYRING_ID) --hash_algo $(APP_SIGNING_HASH_ALGO) --pss_saltlen $(APP_SIGNING_SALT_LENGTH) --output $(MMW_DEMO_BIN_HS) --rsassa_pss
endif
else
ifeq ($(RSASSAPSS_ENABLED),no)
	@echo App-image signing: Encryption is enabled.
	$(PYTHON) $(APP_IMAGE_SIGN_CMD) --bin $(MMW_DEMO_BIN) --key $(APP_SIGNING_KEY) --enc y --enckey $(APP_ENCRYPTION_KEY) --kd-salt $(KD_SALT) --sign_key_id $(APP_SIGNING_KEY_KEYRING_ID) --enc_key_id $(APP_ENCRYPTION_KEY_KEYRING_ID) --hash_algo $(APP_SIGNING_HASH_ALGO) --output $(MMW_DEMO_BIN_HS)
	@$(DEL) $(BOOTIMAGE_NAME)-enc
else
	@echo App-image signing: Encryption is enabled. RSASSAPSS is enabled.
	$(PYTHON) $(APP_IMAGE_SIGN_CMD) --bin $(MMW_DEMO_BIN) --key $(APP_SIGNING_KEY) --enc y --enckey $(APP_ENCRYPTION_KEY) --kd-salt $(KD_SALT) --sign_key_id $(APP_SIGNING_KEY_KEYRING_ID) --enc_key_id $(APP_ENCRYPTION_KEY_KEYRING_ID) --hash_algo $(APP_SIGNING_HASH_ALGO) --pss_saltlen $(APP_SIGNING_SALT_LENGTH) --output $(MMW_DEMO_BIN_HS) --rsassa_pss
	@$(DEL) $(BOOTIMAGE_NAME)-enc
endif
endif


binClean:
	@$(DEL) $(MMW_DEMO_BIN) $(MMW_DEMO_BIN_HS)

#PACKAGE_TYPE = ETS

CORE_0=--script ./mss/mss.syscfg --context r5fss0-0 --output ./mss/mssgenerated/
CORE_1=--script ./dss_cm4/dss_cm4.syscfg --context m4ss0-1 --output ./dss_cm4/m4generated/
CORE_2=--script ./dss/dss.syscfg --context c66ss0 --output ./dss/dssgenerated/

CORES = \
    $(CORE_2) \
    $(CORE_1) \
    $(CORE_0) \

# syscfg: This generates syscfg files
syscfg:
	@echo Generating SysConfig files ...
	$(SYSCFG_NODE) $(SYSCFG_CLI_PATH)/dist/cli.js --product $(SYSCFG_SDKPRODUCT) $(CORES)
	

syscfg-gui:
	$(SYSCFG_NWJS) $(SYSCFG_CLI_PATH) --product $(SYSCFG_SDKPRODUCT) --device AWR2X44P --part Default --package $(PACKAGE_TYPE) $(CORES)


# syscfg: This cleans syscfg files
syscfgclean:
	@echo 'Cleaning the syscfg files'
	@$(DEL) ./mss/mssgenerated
	@$(DEL) ./dss/dssgenerated	
	@$(DEL) ./dss_cm4/m4generated

# Builds each of the supported demos
hecrUART: syscfg mmwDemo bin
hecrCAN: syscfg mmwDemoCAN bin

# Clean: This cleans all the objects
clean: mssDemoClean dssLinkDemoClean dssCM4DemoClean binClean syscfgclean

# Help: This displays the MAKEFILE Usage.
help:
	@echo '****************************************************************************************'
	@echo '* Makefile Targets for the DEMO '
	@echo 'hecrUART        -> Builds the mmw Demo with mmWaveLink on DSS'
	@echo 'hecrCAN         -> Builds the mmw Demo with mmWaveLink on DSS and Object Data Streaming over CAN'
	@echo 'clean           -> Cleans the mmw Demo (all MSS, M4 and DSS binaries) and appimage'
	@echo 'syscfg-gui      -> Opens syscfg GUI'
	@echo '****************************************************************************************'

