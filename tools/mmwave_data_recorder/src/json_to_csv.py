import json
import csv
import os

# Specify the folder containing JSON files
folder_path = "C:/ti/Repo/RADAR_TOOLBOX_A/radar_toolbox/tools/mmwave_data_recorder/src/day4_dataset/walking"

# Iterate over all JSON files in the folder and subfolders
for root, dirs, files in os.walk(folder_path):
    for filename in files:
        if filename.endswith(".json"):
            # Load the JSON data
            with open(os.path.join(root, filename), 'r') as f:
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
            csv_filename = filename.replace(".json", ".csv")
            print("Creating: " + csv_filename)
            with open(os.path.join(root, csv_filename), 'w', newline='') as csvfile:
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