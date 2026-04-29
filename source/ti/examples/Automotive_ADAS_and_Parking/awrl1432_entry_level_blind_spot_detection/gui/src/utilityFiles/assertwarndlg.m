function status = assertwarndlg(condition, message)
if condition == false
    warndlg(message, 'Warning');
    fprintf("Warning: %s\n", message);
    status = 0;
else
    status = 1;
end