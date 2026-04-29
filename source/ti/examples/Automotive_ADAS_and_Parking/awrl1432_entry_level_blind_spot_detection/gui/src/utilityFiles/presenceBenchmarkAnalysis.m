cd(fileparts(which(mfilename)))
fHistFile = '..\fHistFiles6432\fHistRT_0000.mat';
load(fHistFile)

% Extract the number of zones
assert(length(fHist(1).motionStatePerZone) == length(fHist(1).motionStatePerZoneBenchmark));
numZones = length(fHist(1).motionStatePerZone);
numFrames = size(fHist,2);

% Extract the motion status
motionStatePerZone  = [fHist.motionStatePerZone];
motionStatus        = [fHist.motionStatus];
motionStatePerZoneBenchmark = [fHist.motionStatePerZoneBenchmark];
motionStatusBenchmark       = [fHist.motionStatusBenchmark];

% Reshape
motionStatePerZone = reshape(motionStatePerZone,numZones,numFrames);
motionStatePerZoneBenchmark = reshape(motionStatePerZoneBenchmark,numZones,numFrames);

% Check the difference
motionStatusDiff = motionStatus ~= motionStatusBenchmark;
motionStatePerZoneDiff = motionStatePerZone ~= motionStatePerZoneBenchmark;

% Display the match accuracy
for n = 1:numZones
    fprintf('Box %d match performance: %f\n',n,nnz(~motionStatePerZoneDiff(n,:))/numFrames*100);
end

% Plot benchmarks (difference overall)
figure('Position',[636,365,560,280]);
plot(motionStatusDiff);
xlim([1 numFrames])
xlabel('Frame Index');
ylabel('Error (O=Equal, 1=Different)');
title('Error in Overall Motion Status')

% Plot benchmarks (difference per zone)
figure('Position',[636,365,560,280]);
plot(motionStatePerZoneDiff.');
xlim([1 numFrames])
xlabel('Frame Index');
ylabel('Error (O=Equal, 1=Different)');
title('Error in Motion Status at Each Zone')
legend(strsplit(num2str(1:numZones)))

% Plot benchmarks (each zone separately)
for n = 1:numZones
    figure('Position',[636,365,560,560])

    subplot(2,1,1); plot(motionStatePerZone(n,:));
    xlim([1 numFrames])
    xlabel('Frame Index'); ylabel('Binary');
    title(sprintf('Target - Box %d', n))

    subplot(2,1,2); plot(motionStatePerZoneBenchmark(n,:));
    xlim([1 numFrames])
    xlabel('Frame Index'); ylabel('Binary');
    title(sprintf('MATLAB - Box %d', n))
end