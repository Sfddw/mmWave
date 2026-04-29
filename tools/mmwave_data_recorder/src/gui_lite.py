from os.path import abspath, join, pardir
from multiprocessing import Process, Queue
from time import sleep
from pynput import keyboard, mouse
import time
import json
import json_fix # import this anytime before the JSON.dumps gets called
import datetime
import math
import os
import sys
import csv
import numpy as np
import pandas as pd
# from gui_N_parser import uartParser
json.fallback_table[np.ndarray] = lambda array: array.tolist()
from parser_lib import get_coms_ports, readAndParseUartDoubleCOMPort, \
    parse_frame, sendCfg

global guii
global radarDone
global spacebar_toggle_recording

def set_working_directory():
    if getattr(sys, 'frozen', False):
        executable_path = os.path.dirname(sys.executable)
    else:
        executable_path = os.path.dirname(os.path.abspath(__file__))

    os.chdir(executable_path)

def guio_cli(kwargs):
    """ GUI OUTPUT CLI variant
    basic hack to overwrite the last line with latest status
    can be changed to any other cli combination of own preference
    """
    print(kwargs, end="\r", flush=True)

def guii_fs():
    """ GUI INPUT via File System. Key idea is to avoid blocking calls to keyboard reading in python.
    File is loaded regularly and parsed for "commands" which are then used at any needed points of execution flow
    """
    global guii
    with open("settings.txt", "r") as fi:
        fc = fi.read()
    guii = json.loads(fc)
    return guii


def init_boards(guii):
    """ calls get_comms_xxx to detect if 6843 or 6432 board attached
    and send default *.cfg from settings.txt
    """
    parserType, cliCom, dataCom = get_coms_ports(guii)
    
    if guii["alreadyStarted"] == "False":
        if parserType == "DoubleCOMPort":
            fp = os.path.abspath(os.path.join(os.getcwd(), "cfg", guii["cfg_sdk3"]))
            cfgName = guii["cfg_sdk3"]
            with open(fp) as fi:
                cfg = fi.readlines()
            # TODO: restore this this for 6844

        elif parserType == "DoubleCOMPort6844": 
            fp = os.path.abspath(os.path.join(os.getcwd(), "cfg", guii["cfg_sdk6"]))
            cfgName = guii["cfg_sdk6"]
            with open(fp) as fi:
                cfg = fi.readlines()

        elif parserType == "SingleCOMPort":        
            fp = os.path.abspath(os.path.join(os.getcwd(), "cfg", guii["cfg_sdk5"]))
            cfgName = guii["cfg_sdk5"]
            with open(fp) as fi:
                cfg = fi.readlines()

    if guii["alreadyStarted"] == "True":
        cfgName = "Unknown"
        
    if cliCom and dataCom is not None:
        if guii["alreadyStarted"] == "False": # not already started
            sendCfg(cliCom, cfg, guii)

    return parserType, cliCom, dataCom, cfgName

def on_press(key):
    global spacebar_pressed
    global enter_pressed
    global spacebar_toggle_recording
    if key == keyboard.Key.space:
        spacebar_pressed = True
        spacebar_toggle_recording = not spacebar_toggle_recording
    if key == keyboard.Key.enter:
        enter_pressed = True

def on_release(key):
    if key == keyboard.Key.enter:
        return False

def on_mouse_press(x, y, key, pressed):
    global mb5_pressed
    if pressed:
        if key == mouse.Button.x2:
            mb5_pressed = True

def gui():
    """ the main GUI - basically a print in a CLI window"""

    global radarDone
    global spacebar_pressed
    global mb5_pressed
    global enter_pressed
    global spacebar_toggle_recording

    spacebar_stamping_enabled = False
    spacebar_pressed = False
    mb5_pressed = False
    enter_pressed = False
    spacebar_toggle_recording = True

    # # Create a keyboard listener
    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    # Create a mouse listener
    mouse_listener = mouse.Listener(on_click=on_mouse_press)
    mouse_listener.start()

    # Get correct directories
    set_working_directory()

    # get gui config values
    guii = guii_fs()

    # Initialize board
    parserType, cliCom, dataCom, cfgName = init_boards(guii)

    # Initialize outputs
    binData = bytearray(0)
    jsonData = []
    frameData = []
    csvData = []
    data = {'cfg': cfgName}

    # Check settings.txt parameters
    numFrames = guii["numFrames"]
    if guii["hotkeySpacebarToToggleRecording"] == "True":
        spacebar_toggle_recording = False
        recording_stopped_printed = False

    if guii["hotkeySpacebarToStampFrame"] == "True":
        spacebar_stamping_enabled = True

    # Save logs based on current time
    current_time = datetime.datetime.now()
    filename = current_time.strftime("%Y-%m-%d_%H-%M-%S")

    i = 0
    while numFrames == 0 or i <= numFrames:
        # query User Input to be able to detect any input changes
        # today only detecting a `Quit` command
        # tomorrow could be used to change what is displayed by CLI
        guii = guii_fs()
        next_action = guii["next"]
        
        if guii["hotkeyEnterToExit"] == "True" and enter_pressed == True:
            break

        if next_action[0] == "Q":
            kwargs = [i, next_action]
            guio_cli(kwargs)
            break
        else:
            if guii["hotkeySpacebarToToggleRecording"] == "True":
                if spacebar_toggle_recording == False:
                    if not recording_stopped_printed:
                        print("Waiting for Spacebar to resume recording")
                        recording_stopped_printed = True
                if spacebar_toggle_recording == True:
                    if recording_stopped_printed:
                        print("Recording started!")
                        recording_stopped_printed = False
            
            if parserType == "DoubleCOMPort" or parserType == "DoubleCOMPort6844" or parserType == "Unknown":
                # SDK3 variant
                frameData = readAndParseUartDoubleCOMPort(dataCom,
                                                            parserType
                                                            )
            elif parserType == "SingleCOMPort":
                # SDK5 variant
                frameData = readAndParseUartDoubleCOMPort(cliCom,
                                                            parserType
                                                            )
            # parse frameData
            outputDict = parse_frame(frameData, parserType)

            if guii["hotkeySpacebarToToggleRecording"] == "False" or spacebar_toggle_recording == True:
                
                if guii["printInConsole"] == "True":
                    print(outputDict)


                if guii["JSONLog"] == "True":
                    frameJSON = {}
                    frameJSON['frameData'] = outputDict
                    frameJSON['timestamp'] = time.time() * 1000
                    if spacebar_stamping_enabled:
                        if spacebar_pressed or mb5_pressed:
                            frameJSON['stamp_button_pressed'] = True
                            spacebar_pressed = False
                            mb5_pressed = False
                    jsonData.append(frameJSON)
                    data['data'] = jsonData
                    if(os.path.exists('binData/') == False):
                        os.mkdir('binData/')
                    if(os.path.exists('binData/'+filename) == False):
                        os.mkdir('binData/'+filename)
                    json_file_path = './binData/'+filename+'/replay_' + filename + '.json'
                    if os.path.exists(json_file_path):
                        with open(json_file_path, 'r+') as fp:
                            json_data = json.load(fp)
                            json_data['data'].append(frameJSON)
                            fp.seek(0)
                            json.dump(json_data, fp, indent=4)
                            fp.truncate()
                    else:
                        data['data'] = [frameJSON]
                        with open(json_file_path, 'w') as fp:
                            json_object = json.dumps(data, indent=4)
                            fp.write(json_object)

                if guii["BINLog"] == "True":
                    
                    frameData = bytearray(frameData)
                    binData = frameData  # Only save the current frame
                    if(os.path.exists('binData/') == False):
                        os.mkdir('binData/')
                    if(os.path.exists('binData/'+filename) == False):
                        os.mkdir('binData/'+filename)
                    bin_file_path = 'binData/' + filename + '/pHistBytes_' + filename + '_' + '.bin'
                    if os.path.exists(bin_file_path):
                        with open(bin_file_path, 'ab') as bfile:
                            bfile.write(binData)
                    else:
                        with open(bin_file_path, 'wb') as bfile:
                            bfile.write(binData)

                if guii["CSVLog"] == "True":
                    if(os.path.exists('binData/') == False):
                        os.mkdir('binData/')
                    if(os.path.exists('binData/'+filename) == False):
                        os.mkdir('binData/'+filename)
                    
                    # Use replay_ prefix instead of log_
                    csv_file_path = 'binData/' + filename + '/replay_' + filename + '.csv'
                    
                    # Get JSON data to process similar to json_to_csv.py
                    json_file_path = './binData/'+filename+'/replay_' + filename + '.json'
                    
                    if os.path.exists(json_file_path):
                        # Load the JSON data
                        with open(json_file_path, 'r') as f:
                            data = json.load(f)
                        
                        # Get the keys from the JSON data
                        keys = set()
                        for frame in data['data']:
                            for key in frame:
                                keys.add(key)
                                if key == 'frameData':
                                    for k in frame[key]:
                                        keys.add(f'frameData_{k}')
                        
                        # Create a CSV writer
                        with open(csv_file_path, 'w', newline='') as csvfile:
                            writer = csv.DictWriter(csvfile, fieldnames=sorted(keys))
                            writer.writeheader()
                            
                            # Write each row to the CSV file
                            for frame in data['data']:
                                row = {}
                                for key in keys:
                                    if key in frame:
                                        row[key] = frame[key]
                                    elif key.startswith('frameData_'):
                                        k = key.split('_')[1]
                                        if 'frameData' in frame and k in frame['frameData']:
                                            if k == 'pointCloud':
                                                row[key] = str(frame['frameData'][k])
                                            else:
                                                row[key] = frame['frameData'][k]
                                        else:
                                            row[key] = ''
                                    else:
                                        row[key] = ''
                                writer.writerow(row)
                            
                # today hard coded, tomorrow what is displayed could
                # be defined by guii
                if "numDetectedPoints" in outputDict:
                    numDetectedPoints = outputDict["numDetectedPoints"]
                else:
                    numDetectedPoints = 0
                kwargs = [i, next_action, numDetectedPoints]
                guio_cli(kwargs)
            i += 1
        
    radarDone = True
    print("\n\nClosing COM ports\n")
    time.sleep(0.1)

    # Only connects to cliCom port if device was not started yet (to send CFG)
    if guii["alreadyStarted"] == "False":
        cliCom.close()
    dataCom.close()
    # Stop the keyboard listener
    listener.join()
    mouse_listener.stop()
    time.sleep(0.1)

if __name__ == "__main__":
    gui()
