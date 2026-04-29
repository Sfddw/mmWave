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

include $(MMWAVE_SDK_INSTALL_PATH)/ti/common/mmwave_sdk.mak
include ./mss/mmw_mss.mak
include ./dss/mmw_dss.mak

MMW_DEMO_BIN         = awr2944_corner_radar.appimage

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
.PHONY: clean
.NOTPARALLEL:

mmwDemoMSSLink: mssLinkDemo dssDemo
mmwDemoDSSLink: mssDemo dssLinkDemo
mmwDemoMSSLinkLVDS: mssLinkLVDSDemo dssDemo
mmwDemoDSSLinkLVDS: mssDemo dssLinkLVDSDemo
mmwDemoMSSLinkCAN: mssLinkDemoCAN dssDemo
	
bin:
	$(OUTRPRC_CMD) $(MSS_MMW_DEMO_OUT) >> $(BOOTIMAGE_TEMP_OUT_FILE)
	$(OUTRPRC_CMD) $(DSS_MMW_DEMO_OUT) >> $(BOOTIMAGE_TEMP_OUT_FILE)
	$(MULTI_CORE_IMAGE_GEN) --devID 55 --out $(MMW_DEMO_BIN) $(MSS_MMW_DEMO_RPRC)@0 $(DSS_MMW_DEMO_RPRC)@2 $(AWR294X_RADARSS_IMAGE_BIN)@3  >> $(BOOTIMAGE_TEMP_OUT_FILE)
	@$(DEL) $(MSS_MMW_DEMO_RPRC) $(DSS_MMW_DEMO_RPRC) $(BOOTIMAGE_TEMP_OUT_FILE)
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
CORE_1=--script ./dss/dss.syscfg --context c66ss0 --output ./dss/dssgenerated/
CORE_0_LVDS=--script ./mss/mss_lvds.syscfg --context r5fss0-0 --output ./mss/mssgenerated/ 
CORE_1_LVDS=--script ./dss/dss_lvds.syscfg --context c66ss0 --output ./dss/dssgenerated/

CORES = \
    $(CORE_1) \
    $(CORE_0) \

CORES_MSS_LVDS = \
	$(CORE_1) \
	$(CORE_0_LVDS)

CORES_DSS_LVDS = \
	$(CORE_1_LVDS) \
	$(CORE_0)

# syscfg: This generates syscfg files when LVDS streaming is disabled
syscfg:
	@echo Generating SysConfig files ...
	$(SYSCFG_NODE) $(SYSCFG_CLI_PATH)/dist/cli.js --product $(SYSCFG_SDKPRODUCT) $(CORES)

# syscfg-mss-lvds: This generates syscfg files when LVDS streaming is enabled on MSS
syscfg-mss-lvds:
	@echo Generating SysConfig files ...
	$(SYSCFG_NODE) $(SYSCFG_CLI_PATH)/dist/cli.js --product $(SYSCFG_SDKPRODUCT) $(CORES_MSS_LVDS)

# syscfg-dss-lvds: This generates syscfg files when LVDS streaming is enabled on DSS
syscfg-dss-lvds:
	@echo Generating SysConfig files ...
	$(SYSCFG_NODE) $(SYSCFG_CLI_PATH)/dist/cli.js --product $(SYSCFG_SDKPRODUCT) $(CORES_DSS_LVDS)

# syscfg-gui: This opens syscfg GUI when LVDS streaming is disabled	
syscfg-gui:
	$(SYSCFG_NWJS) $(SYSCFG_CLI_PATH) --product $(SYSCFG_SDKPRODUCT) --device AWR294X --part Default --package $(PACKAGE_TYPE) $(CORES)

# syscfg-gui-mss-lvds: This opens syscfg GUI when LVDS streaming is enabled on MSS
syscfg-gui-mss-lvds:
	$(SYSCFG_NWJS) $(SYSCFG_CLI_PATH) --product $(SYSCFG_SDKPRODUCT) --device AWR294X --part Default --package $(PACKAGE_TYPE) $(CORES_MSS_LVDS)

# syscfg-gui-dss-lvds: This opens syscfg GUI when LVDS streaming is enabled on DSS
syscfg-gui-dss-lvds:
	$(SYSCFG_NWJS) $(SYSCFG_CLI_PATH) --product $(SYSCFG_SDKPRODUCT) --device AWR294X --part Default --package $(PACKAGE_TYPE) $(CORES_DSS_LVDS)

# syscfgClean: This cleans syscfg files
syscfgclean:
	@echo 'Cleaning the syscfg files'
	@$(DEL) ./mss/mssgenerated
	@$(DEL) ./dss/dssgenerated	

# Builds each of the supported demos
hecrMSSLink: syscfg mmwDemoMSSLink bin
hecrMSSLinkCAN: syscfg mmwDemoMSSLinkCAN bin
hecrDSSLink: syscfg mmwDemoDSSLink bin
hecrMSSLinkLVDS: syscfg-mss-lvds mmwDemoMSSLinkLVDS bin
hecrDSSLinkLVDS: syscfg-dss-lvds mmwDemoDSSLinkLVDS bin

# Clean: This cleans all the objects
clean: mssDemoClean dssDemoClean binClean syscfgclean

# Help: This displays the MAKEFILE Usage.
help:
	@echo '**************************************************************************************************'
	@echo '* Makefile Targets for the DEMO '
	@echo 'clean            -> Cleans the mmw Demo (both MSS and DSS binaries) and appimage'
	@echo 'hecrMSSLink     	-> Builds the mmw Demo with mmWaveLink on MSS'
	@echo 'hecrDSSLink     	-> Builds the mmw Demo with mmWaveLink on DSS'
	@echo 'hecrMSSLinkLVDS 	-> Builds the mmw Demo with mmWaveLink on MSS with LVDS Streaming'
	@echo 'hecrDSSLinkLVDS 	-> Builds the mmw Demo with mmWaveLink on DSS with LVDS Streaming'
	@echo 'hecrMSSLinkCAN 	-> Builds the mmw Demo with mmWaveLink on MSS and Object Data streaming over CAN'
	@echo 'syscfg-gui 		-> Opens syscfg GUI when LVDS streaming is disabled'
	@echo 'syscfg-gui-mss-lvds -> Opens syscfg GUI when LVDS streaming is enabled on MSS'
	@echo 'syscfg-gui-dss-lvds -> Opens syscfg GUI when LVDS streaming is enabled on DSS'
	@echo '***************************************************************************************************'

