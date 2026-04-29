function sphandle = configureControlPort(comPortNum,baudrate)
    comPortsAvailable = serialportlist("available");
    comPortString = ['COM' num2str(comPortNum)];
    if any(contains(comPortsAvailable,comPortString))
        sphandle = serialport(comPortString,baudrate,'Parity','none','Timeout',10);%REMOVE_THIS 10); 
        configureTerminator(sphandle,'CR/LF');
        flush(sphandle);
    else
        sphandle = [];
        fprintf('Serial port is already open. Power cycle the device and re-run the application...\n');
    end
end