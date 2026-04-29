cd(fileparts(which(mfilename)))
fHistFile = '..\fHistFiles6432\fHistRT_0000.mat';
load(fHistFile)

trackerEnabled = 0;

numFrames = size(fHist,2);
numBenchmarkPts = length(fHist(1).benchmarksDescr);

% Ignore the header read
benchmarkResults = nan(numBenchmarkPts-1,numFrames);
benchmarksDescrs = strings(numBenchmarkPts-1,numFrames);

totalProcessingTime = nan(1,numFrames);
numPoints = zeros(1,numFrames);
if trackerEnabled == 1
    numTargets = zeros(1,numFrames);
end

for fr = 1:numFrames
    benchmarks = fHist(fr).benchmarks;
    benchmarksDescr = fHist(fr).benchmarksDescr;
    validBenchmarksIdx = find(~strcmp("",benchmarksDescr));
    
    benchmarksValid = benchmarks(validBenchmarksIdx);
    benchmarksDescrValid = benchmarksDescr(validBenchmarksIdx);
    assert(strcmp(benchmarksDescrValid(1),"Header read"));

    benchmarkResults(validBenchmarksIdx(2:end)-1,fr) = diff(benchmarksValid);
    benchmarksDescrs(validBenchmarksIdx(2:end)-1,fr) = benchmarksDescrValid(2:end);
    
    totalProcessingTime(fr) = benchmarksValid(end) - benchmarksValid(1);
    numPoints(fr) = fHist(fr).numPoints;
    if trackerEnabled == 1
        numTargets(fr) = fHist(fr).numTargets;
    end
end

% Plot benchmarks
for n = 1:numBenchmarkPts-1
    validBenchmarks = ~isnan(benchmarkResults(n,:));
    benchmarksDescrCurr = unique(benchmarksDescrs(n,validBenchmarks));
    if isempty(benchmarksDescrCurr)
        continue;
    end
    assert(length(benchmarksDescrCurr) == 1);
    
    figure('Position',[636,365,560,280]);
    plot(benchmarkResults(n,:),'.');
    yline(mean(benchmarkResults(n,:),'omitnan'),'r')
    xlabel('Frame Index');
    ylabel('Processing Time (ms)');
    title(benchmarksDescrCurr)
    legend({'Measured','Mean'})
end

% Plot total processing time
figure('Position',[636,365,560,280]);
plot(totalProcessingTime,'.');
yline(mean(totalProcessingTime,'omitnan'),'r')
xlabel('Frame Index');
ylabel('Processing Time (ms)');
title('Total Processing Time')
legend({'Measured','Mean'})