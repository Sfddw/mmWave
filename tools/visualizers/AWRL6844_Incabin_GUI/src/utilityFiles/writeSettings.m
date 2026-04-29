function writeSettings(filename, configPathName, configFileName, playbackPathName, playbackFileName)
    fid = fopen(filename, 'w');
    if fid == -1
        fprintf('File %s not found!\n', filename);
        return;
    end

    fprintf(fid,'configPathName\t%s\n',configPathName);
    fprintf(fid,'configFileName\t%s\n',configFileName);
    fprintf(fid,'playbackPathName\t%s\n',playbackPathName);
    fprintf(fid,'playbackFileName\t%s\n',playbackFileName);    
    
    fclose(fid);
end