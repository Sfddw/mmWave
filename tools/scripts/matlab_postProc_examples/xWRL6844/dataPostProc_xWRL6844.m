%--------------------------------------------------------------------------
% Raw ADC data parsing example script for xWRL6844 low power device 
%--------------------------------------------------------------------------
%clear all
PLOT_2D_FFT = 1;

%--------------------------------------------------------------------------
% Modify the parameter to match the ADC datafile directoryName, filename, and
% profile/chirp configurations 
%--------------------------------------------------------------------------
finalAdcDataFileName = 'adc_data_Raw_0.bin'; %'C:\ti\mmwave_studio_04_03_01_00\mmWaveStudio\PostProc\adc_data_Raw_0.bin'; 
ADCBits = 16;                         % Tested for 16 bits or 12 bits LVDS interface

% configuration setting used in capture_TDM_58G_2GHz.lua
numRXChannel = 4;                     % 4 RX channels
numTXChannel = 4;                     % 4 TX channels
numADCSamples = 256;                  % 256 ADC samples per chirp
numChirps = 64;                       % 64 chirps per frame 

% the number of frames to process
numFrameToProc = 1;                

%--------------------------------------------------------------------------
% Data Parsing, range-doppler FFT process, and results display
%--------------------------------------------------------------------------
samples = numADCSamples * numRXChannel * numChirps*numTXChannel; 
fid = fopen(finalAdcDataFileName,'r');
for frameID = 1: numFrameToProc
    dataChunk = fread(fid, samples,'uint16');
    ind = (dataChunk >= 2^(ADCBits-1));
    dataChunk(ind) = dataChunk(ind) - 2^ADCBits;   
    % data in the binary file are in the order of (numADCSamples, numRXChannel, numTXChannel, numChirps)
    out = reshape(dataChunk, numADCSamples, numRXChannel, numTXChannel, numChirps);
    out = permute(out, [1, 4, 2, 3]);
    % after permute final adcOut array is in the dimension of (numADCSamples, numChirps, numRXChannel* numTXChannel)
    adcOut = reshape(out,  numADCSamples, numChirps, numRXChannel* numTXChannel);

    % Simplfied radar signal processing
    % 1D FFT: range FFT; range FFT size is numADCSamples  
	% for simplicity, no windowing is applied
    fftSize1D = size(adcOut,1);
    radar_data_1dFFT = fft(adcOut,[], 1); 

    % 2D FFT: Doppler FFT; Doppler FFT size is numChirps. 
    % without fftshift, the zero Doppler bin is located at index 1. 
    fftSize2D = size(adcOut, 2);
    radar_data_2dFFT = fft(radar_data_1dFFT(:,1:end, :),[], 2); %.*window_2D
    % non-coherent combination cross antenna to get ready for peak detection.
    radar_data_2dFFTMag = sum(abs(radar_data_2dFFT(:,:,:)).^2, 3); 
    
	% result display
	if (PLOT_2D_FFT)
        % plot ADC raw data to check saturation or any abnormal behavior
        if (frameID >= 0)
		figure(5); plot(((adcOut(:,:,1))));
        title('ADC data for TX1-RX1 for all chirps in the frame')
        % plot the 2D FFT output for sanity check
        figure(6); plot(10*log10(fftshift(abs(radar_data_2dFFTMag), 2)));
        grid on;
        xlabel('Range Bins')
        ylabel('Amplitude (dB)')
        title('Range-Doppler Heatmap (diff curve represents diff Doppler Bins)')
        % plot the 2D FFT output for sanity check
        figure(7); imagesc(([0:fftSize2D-1]-fftSize2D/2), 1:fftSize1D, 10*log10(fftshift(abs(radar_data_2dFFTMag), 2)));
        ylabel('Range Bins')
        xlabel('Doppler Bins')
        title('Range Doppler Heatmap in (dB)')
        grid on;   
        end
    end    
end
fclose(fid);

