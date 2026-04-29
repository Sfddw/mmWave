-- Common device setup

DUT_COM_PORT = 15
DEBUG_RELEASE = 0  -- 0=Official FW release directory, 1=debug FW release directory
CAPTURE_DATA = 1  -- 0=do not capture data, 1=setup DCA100 and capture data
RESOLUTION_MODE = 0  -- 0=low, 1=high
DEVICE_IS_80GHZ = 0  -- 0=60GHz device, 1=80GHz device
DFE_BIT_WIDTH = 12  -- 12 or 16
ADC_BIT_WIDTH = 16  -- 12 or 16

local firmware_directory_base = [[C:\ti\MMWAVE_L_SDK_06_00_03_00\mmwave_l_sdk_06_00_03_00\firmware\mmwave_dfp\]]

local rfeval_firmware
local rfs_patch_firmware

if (DEBUG_RELEASE == 1) then
    rfeval_firmware = firmware_directory_base .. [[mmwave_plt_ram.rig]]
    rfs_patch_firmware = firmware_directory_base .. [[mmwave_rfs_patch.rig]]
else
    rfeval_firmware = firmware_directory_base .. [[rfevalfirmware\appss\mmwave_plt_ram.rig]]
    rfs_patch_firmware = firmware_directory_base .. [[rfsfirmware\xWRL68xx\mmwave_rfs_patch.rig]]
end

-- Board config
local c_boardType = 1  -- 0=EVM, 1=CZ
local c_platformType = 1  -- 0=xWRLx432, 1=xWRL68xx
local c_freqType = 0
xw_status = mws.selectBDType(c_boardType, c_platformType, c_freqType, 0)
assert(xw_status == 0, "ERROR: API failed")
xw_status = mws.selectComIfType(1, 1000, 0, 2, 0)
assert(xw_status == 0, "ERROR: API failed")

-- DCA1000 config
if (CAPTURE_DATA ~= 0) then
    xw_status = mws.SelectCaptureDevice("DCA1000")
    assert(xw_status == 0, "ERROR: API failed")
    xw_status = mws.captureCardCfgResetFPGA()
    assert(xw_status == 0, "ERROR: API failed")
    xw_status = mws.captureCardEthernetCfg("192.168.33.30", "192.168.33.180", "12.34.56.78.90.12", 4096, 4098, 1)
    assert(xw_status == 0, "ERROR: API failed")
    if (ADC_BIT_WIDTH == 16) then
        -- Config DCA1000 for 16-bit data, 2 LVDS lanes
        xw_status = mws.captureCardModeCfg(1, 2, 1, 2, 3, 25)
        
    else
        -- Config DCA1000 for 12-bit data, 2 LVDS lanes
        xw_status = mws.captureCardModeCfg(1, 2, 1, 2, 1, 25)
        
    end
    assert(xw_status == 0, "ERROR: API failed")
    xw_status, s_version, s_dllVersion = mws.getCaptureCardFPGAVersion()
    assert(xw_status == 0, "ERROR: API failed")
end

-- SOP config
xw_status = mws.sopControl(0, 3)
assert(xw_status == 0, "ERROR: API failed")

-- Device reset
xw_status = mws.nReset(0)
assert(xw_status == 0, "ERROR: API failed")

-- RS232 connect
xw_status = mws.rs232Config(0, DUT_COM_PORT, 1, 0)
assert(xw_status == 0, "ERROR: API failed")

-- Load firmware
xw_status = mws.sopDebugFwPreBootCfg(0, 0, 0, 0)
assert(xw_status == 0, "ERROR: API failed")
xw_status = mws.fwBuildImageDownload(0, 2, rfeval_firmware)
assert(xw_status == 0, "ERROR: API failed")
xw_status = mws.sopDebugFwPostBootCfg(0, 0, 0, 0, 0, 0)
assert(xw_status == 0, "ERROR: API failed")
p(1000)
xw_status = mws.fwBuildImageDownload(0, 1, rfs_patch_firmware)
assert(xw_status == 0, "ERROR: API failed")
p(1000)

-- Powerup device
xw_status, t_deviceStatus = mws.devicePowerup(0, 0, 0, 0)
assert(xw_status == 0, "ERROR: API failed")
local res_mode = RESOLUTION_MODE + (RESOLUTION_MODE * 2)
xw_status=mws.fecDevicePowerOn(0,{h_XtalClkFreq=10240,c_ClkSourceSel=10,c_PowerMode=0,c_ChirpTimerResol=res_mode,c_FecBootCfg=0,h_Reserved2=0,w_Reserved3=0})
assert(xw_status == 0, "ERROR: API failed")

-- Setup clocks
xw_status=mws.fecDevClkctrl(0,{c_DevClkCtrl=10,c_FtClkCtrl=0,c_ApllClkCtrl=170,c_Reserved1=0,w_Reserved2=0})
assert(xw_status == 0, "ERROR: API failed")

