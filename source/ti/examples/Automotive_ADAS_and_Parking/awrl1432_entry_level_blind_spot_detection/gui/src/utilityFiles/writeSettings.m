function writeSettings(filename, configPathName, configFileName, cliComPortNum, dataComPortNum)
    fid = fopen(filename, 'w');
    if fid == -1
        fprintf('File %s not found!\n', filename);
        return;
    end

    fprintf(fid,'configPathName\t%s\n',configPathName);
    fprintf(fid,'configFileName\t%s\n',configFileName);

    fprintf(fid,'cliComPortNum\t%d\n',cliComPortNum);
    fprintf(fid,'dataComPortNum\t%d',dataComPortNum);
    
    fclose(fid);
end