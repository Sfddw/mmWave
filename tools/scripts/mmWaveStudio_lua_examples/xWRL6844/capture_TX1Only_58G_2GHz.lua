-- Chirp mode setup and RX data capture/postproc

local enable_tx_channel_array = {1, 1, 1, 1}
local enable_rx_channel_array = {1, 1, 1, 1}

local slope_mhz_per_us = 40
local ramp_end_time_us = 64
local idle_time_us = 6
local tx_start_time_us = 1
local num_samples_to_capture_per_chirp = 256
local num_chirps_per_burst = 4
local burst_period_us = 1000
local num_bursts_per_frame = 64
local frame_period_us = 100000
local num_frames = 10
local adc_start_time_num_samples = 36
local numChirpAccum = 0

local rx_gain_db = 36
local lo_freq_mhz = 58000
local tx_backoff_db = 0
local tx_backoff_code = tx_backoff_db * 2  -- Lua API parameter is in units of 0.5dB
local enable_sideband_info = 0  -- 0=ADC_ONLY, 1=ADC+sideband_info

local rf_fact_cal_start_freq_mhz = 60500

local resolution_mode = RESOLUTION_MODE or 0  -- 0=low, 1=high
local device_is_80ghz = DEVICE_IS_80GHZ or 0  -- 0=60GHz device, 1=80GHz device
local adc_bit_width = ADC_BIT_WIDTH or 16  -- 12 or 16
local dfe_bit_width = DFE_BIT_WIDTH or 12

local dfe_sample_rate_divisor = 40  -- 8=25Msps, 10=20Msps, 16=12.5Msps, 20=10Msps, etc.
local dfe_sample_rate_ksps = 200000 / dfe_sample_rate_divisor

if (dfe_bit_width == 16) then
    dig_output_bits_sel = 5  -- DFE set to 16-bit
else
    dig_output_bits_sel = 0  -- DFE set to 12-bit
end

if (adc_bit_width == 16) then
    stream_sample_width_code = 0  -- LVDS set to 16-bit
else
    stream_sample_width_code = 2  -- LVDS set to 12-bit
end

local adc_bin_file_directory = RSTD.GetWorkingDirectory() .. "\\..\\PostProc\\"
local adc_bin_file = adc_bin_file_directory .. "adc_data.bin"
-- Change all forward slashes to back-slashes to work with Studio RX data capture
local adc_filename_dev1 = string.gsub(adc_bin_file, "/", "\\")

local PerChirpLut_directory = RSTD.GetWorkingDirectory() .. "\\..\\PerChirpLut\\"
local tx_en_file = PerChirpLut_directory .. "tx_en_tx1Only.txt"
local tx_en_file_dev1 = string.gsub(tx_en_file, "/", "\\")

local open_post_proc = 1  -- 0=Do not open Studio postproc, 1=Open Studio postproc


-- TX/RX channel config
xw_status=mws.fecRfPwrOnOff(0,{
    h_RxChCtrlBitMask=enable_rx_channel_array[1] + (enable_rx_channel_array[2] * 8) + (enable_rx_channel_array[3] * 16) + (enable_rx_channel_array[4] * 128),
    h_TxChCtrlBitMask=(enable_tx_channel_array[1] * 3) + (enable_tx_channel_array[2] * 12) + (enable_tx_channel_array[3] * 48) + (enable_tx_channel_array[4] * 192),
    c_MiscCtrl=0,
    c_Reserved=0,
    h_Reserved1=0,w_Reserved2=0})
assert(xw_status == 0, "ERROR: API failed")

-- RF Factory Cal to set LO freq, RX gain, TX backoff
local h_CalCtrlBitMask = 238
xw_status, w_freqCode = mws.sensConvFreqToCode(0, 0, device_is_80ghz, rf_fact_cal_start_freq_mhz)
xw_status, w_slopeCode = mws.sensConvSlopeToCode(0,device_is_80ghz,2.20298767089844)
xw_status = mws.fecRfBootCal(0,{h_CalCtrlBitMask=h_CalCtrlBitMask,c_MiscCalCtrl=0,c_CalRxGainSel=rx_gain_db,
    c_CalTxBackOffSel0A=tx_backoff_code,c_CalTxBackOffSel0B=tx_backoff_code,c_CalTxBackOffSel1A=tx_backoff_code,c_CalTxBackOffSel1B=tx_backoff_code,
    c_CalTxBackOffSel2A=tx_backoff_code,c_CalTxBackOffSel2B=tx_backoff_code,c_CalTxBackOffSel3A=tx_backoff_code,c_CalTxBackOffSel3B=tx_backoff_code,
    h_CalRfFreq=w_freqCode,xh_CalRfSlope=w_slopeCode,
    c_TxPwrCalTxEnaMask0A=3,c_TxPwrCalTxEnaMask0B=1,c_TxPwrCalTxEnaMask1A=1,c_TxPwrCalTxEnaMask1B=1,
    c_TxPwrCalTxEnaMask2A=1,c_TxPwrCalTxEnaMask2B=1,c_TxPwrCalTxEnaMask3A=1,c_TxPwrCalTxEnaMask3B=1,
    xc_CalTempBinOverrides0=0,xc_CalTempBinOverrides1=0,xc_CalTempBinOverrides2=0,c_Reserved2=0,w_Reserved3=0,w_Reserved4=0})
assert(xw_status == 0, "ERROR: API failed")


-- Runtime cal
local runtime_cal_CalCtrlBitMask = 206
xw_status, response=mws.fecRfRuntimeCal(0,{h_CalCtrlBitMask=runtime_cal_CalCtrlBitMask,h_Reserved0=0,c_TempBinIndex=8,c_Reserved1=0,h_Reserved2=0,w_Reserved3=0,w_Reserved4=0,w_Reserved5=0})
assert(xw_status == 0, "ERROR: API failed")

-- Chirp/profile common configuration
xw_status, hpf_fast_init_duration_us = mws.sensConvTimeToCode(0,0,1.5)  -- parameter uses low resolution (100ns LSB) only
assert(xw_status == 0, "ERROR: API failed")
xw_status, ramp_end_time_code = mws.sensConvTimeToCode(0,resolution_mode,ramp_end_time_us)
assert(xw_status == 0, "ERROR: API failed")
xw_status=mws.sensChirpPfComnCfg(0,{c_DigOutputSampRate=dfe_sample_rate_divisor,c_DigOutputBitsSel=dig_output_bits_sel,c_DfeFirSel=0,c_VcoMultiChipMode=0,h_NumOfAdcSamples=num_samples_to_capture_per_chirp,c_Reserved0=0,c_MiscSettings=0,c_HpfFastInitDuration=hpf_fast_init_duration_us,c_Reserved1=0,h_CrdNSlopeMag=2560,w_Reserved2=0,h_ChirpRampEndTime=ramp_end_time_code,c_ChirpRxHpfSel=1,c_Reserved3=0,w_Reserved4=0,w_Reserved5=0,w_Reserved6=0,w_Reserved7=0})
assert(xw_status == 0, "ERROR: API failed")

-- Chirp/profile timing configuration
xw_status, idle_time_code = mws.sensConvTimeToCode(0,resolution_mode,idle_time_us)
assert(xw_status == 0, "ERROR: API failed")
xw_status, tx_start_time_code = mws.sensConvTimeToCode(0,1,tx_start_time_us)  -- parameter uses high resolution (20ns LSB) only
assert(xw_status == 0, "ERROR: API failed")
xw_status, w_slopeCode = mws.sensConvSlopeToCode(0,device_is_80ghz,slope_mhz_per_us)
assert(xw_status == 0, "ERROR: API failed")
xw_status, w_freqCode = mws.sensConvFreqToCode(0, resolution_mode, device_is_80ghz, lo_freq_mhz)
assert(xw_status == 0, "ERROR: API failed")
adc_start_time_code = adc_start_time_num_samples * 2^10  -- Set Num ADC Skip Samples (bits[15:10])
xw_status=mws.sensChirpPfTimeCfg(0,{h_ChirpIdleTime=idle_time_code,h_ChirpAdcStartTime=adc_start_time_code,
    xh_ChirpTxStartTime=tx_start_time_code,xh_ChirpRfFreqSlope=w_slopeCode,w_ChirpRfFreqStart=w_freqCode,
    h_ChirpTxEnSel=(enable_tx_channel_array[1] * 3) + (enable_tx_channel_array[2] * 12) + (enable_tx_channel_array[3] * 48) + (enable_tx_channel_array[4] * 192),
    h_ChirpTxBpmEnSel=0,
    h_ChirpRxEnSel=enable_rx_channel_array[1] + (enable_rx_channel_array[2] * 8) + (enable_rx_channel_array[3] * 16) + (enable_rx_channel_array[4] * 128),
    h_Reserved1=0,w_Reserved2=0,w_Reserved3=0,w_Reserved4=0,w_Reserved5=0})
assert(xw_status == 0, "ERROR: API failed")

-- Frame configuration
xw_status, burst_period_code = mws.sensConvTimeToCode(0,resolution_mode,burst_period_us)
assert(xw_status == 0, "ERROR: API failed")
xw_status, w_ftPeriodCode = mws.sensConvFtPeriodToCode(0, 10240, frame_period_us)
assert(xw_status == 0, "ERROR: API failed")
xw_status=mws.sensFrameCfg(0,{h_NumOfChirpsInBurst=num_chirps_per_burst,c_NumOfChirpsAccum=numChirpAccum,
c_MiscSetupMask=0,w_BurstPeriodicity=burst_period_code,h_NumOfBurstsInFrame=num_bursts_per_frame,
h_Reserved1=0,w_FramePeriodicity=w_ftPeriodCode,h_NumOfFrames=num_frames,h_Reserved2=0,w_FrameEvent0TimeCfg=0,w_FrameEvent1TimeCfg=0,w_Reserved3=0})
assert(xw_status == 0, "ERROR: mws.sensFrameCfg API failed")

-- Per chirp LUT
xw_status = mws.sensPerChirpLut(0,64,1,tx_en_file_dev1)
xw_status=mws.sensPerChirpCfg(0,{h_ParamArrayLenFreqStart=4,h_ParamArrayLenFreqSlope=4,
h_ParamArrayLenIdleTime=4,h_ParamArrayLenAdcStartTime=4,h_ParamArrayLenTxStartTime=4,
h_ParamArrayLenTxEna=4,h_ParamArrayLenBpmEna=4,h_ParamArrayLenRxEna=1,h_ParamArrayLen8=0,
h_ParamArrayLen9=0,h_ParamArrayLen10=0,h_ParamArrayLen11=0,h_ParamRptCountFreqStart=1,
h_ParamRptCountFreqSlope=1,h_ParamRptCountIdleTime=1,h_ParamRptCountAdcStartTime=1,
h_ParamRptCountTxStartTime=1,h_ParamRptCountTxEna=1,h_ParamRptCountBpmEna=1,
h_ParamRptCountRxEna=1,h_ParamRptCount8=0,h_ParamRptCount9=0,h_ParamRptCount10=0,
h_ParamRptCount11=0,w_Reserved1=0})

xw_status=mws.sensPerChirpCtrl(0,{h_PerChirpParamCtrl=32,h_Reserved1=0,h_ParamArrayStartAddFreqStart=0,
h_ParamArrayStartAddFreqSlope=32,h_ParamArrayStartAddIdleTime=40,h_ParamArrayStartAddAdcStartTime=48,
h_ParamArrayStartAddTxStartTime=56,h_ParamArrayStartAddTxEna=64,h_ParamArrayStartAddBpmEna=68,
h_ParamArrayStartAddRxEna=0,h_ParamArrayStartAdd8=0,h_ParamArrayStartAdd9=0,h_ParamArrayStartAdd10=0,
h_ParamArrayStartAdd11=0,w_Reserved2=0,w_Reserved3=0})



-- Capture data and open Studio Postproc window if desired
if (CAPTURE_DATA ~= 0) then
    
    -- Calculate total number of RX channels enabled
    local num_rx_channels = 0
    for rx_channel_index = 1,#enable_rx_channel_array do
        if (enable_rx_channel_array[rx_channel_index] == 1) then
            num_rx_channels = num_rx_channels + 1
        end
    end

    -- Calculate simple RX channel enable mask
    local rx_chan_en_simple_mask = 0
    for rx_channel_index = 1,#enable_rx_channel_array do
        if (enable_rx_channel_array[rx_channel_index] == 1) then
            rx_chan_en_simple_mask = rx_chan_en_simple_mask + 2^(rx_channel_index - 1)
        end
    end

    -- Calculate number of bytes to capture (6432 only supports real data which is two bytes per sample)
    local num_bytes_to_capture
    xw_status, num_bytes_to_capture = mws.GetNumOfCaptureBytes()
    assert(xw_status == 0, "mws.GetNumOfCaptureBytes failed")
    print("Expected number of bytes in ADC bin file: "..num_bytes_to_capture)

    -- Remove old ADC bin file if it exists (DCA1000 adds "_Raw_0" to filename so remove it as well if it exists)
    os.remove(adc_filename_dev1)
    local adc_filename_dev1_without_ext = string.match(adc_filename_dev1, "(.+)%..*")
    local adc_filename_dev1_with_raw_added = adc_filename_dev1_without_ext .. "_Raw_0.bin"
    os.remove(adc_filename_dev1_with_raw_added)

    -- Config LVDS streaming
    xw_status = mws.rfevalDevRxDataStreamAdvCfgSet(0,{c_LaneEnMask=3,c_LaneFmtMap=0,h_LaneParamCfg=1,c_StreamSampleWidth=stream_sample_width_code,c_Reserved0=0,c_Reserved1=0,c_Reserved2=0})  -- Enable MSB first option
    assert(xw_status == 0, "ERROR: API failed")
    

    xw_status = mws.rfevalDevRxDataStreamCfgSet(0,{h_RxChanEnMask=rx_chan_en_simple_mask,
        c_Reserved0=0,c_StreamMode=0,c_SidebandDataEn=enable_sideband_info,c_DitherEn=0,h_DitherDelayMax=0,w_Reserved1=0,w_Reserved2=0})
    assert(xw_status == 0, "ERROR: API failed")
   
    -- Enable LVDS streaming
    xw_status = mws.rfevalDevRxDataStreamCtrl(0,{c_StreamEn=1,c_Reserved0=0,c_Reserved1=0,c_Reserved2=0})
    assert(xw_status == 0, "ERROR: API failed")

    -- Arm DCA1000 for capture (using Infinite stop mode to automatically stop capture after data stops)
    xw_status=mws.captureCardStartRecord(adc_filename_dev1,1,1,4096)
    assert(xw_status == 0, "ERROR: API failed")
    p(1000)

    -- Trigger frame start
    xw_status=mws.sensorStart(0,{c_FrameTrigMode=0,c_ChirpStartSigLbEn=0,c_FrameLivMonEn=0,c_Reserved=0,w_FrameTrigTimerVal=0,w_Reserved1=0})
    assert(xw_status == 0, "ERROR: API failed")
    p(8000)

    -- <<<  CAPTURE HAPPENS HERE >>>

    -- Open Studio Postproc window if desired
    if (open_post_proc == 1) then
        -- Start Matlab Postproc in chirp mode
        xw_status = mws.StartMatlabPostProc(adc_filename_dev1,0)
        assert(xw_status == 0, "ERROR: API failed")
    end

end

