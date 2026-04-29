function status = asserterrordlg(condition, message)
if condition == false
    uiwait(errordlg(message, 'Error'));
    fprintf("Error: %s\n", message);
    status = 0;
else
    status = 1;
end