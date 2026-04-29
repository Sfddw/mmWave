import pandas as pd
import os

folder_path = "C:/insert/path/here"
file_substring = "replay"
add_substring = "swap"
combined_df = []  # Initialize empty DataFrame for combined results

sidewaysEVM = True

# 'frameData_pointCloud' is an array of points
# Each point is a 1D array that we want to split into its own columns
def split_point_cloud(point_cloud):
    num_points = len(eval(point_cloud))
    columns = []
    for i in range(num_points):
        point = eval(point_cloud)[i]
        columns.extend([point[0], point[1], point[2], point[3], point[4]])
    return columns

# Iterate over all JSON files in the folder and subfolders
for root, dirs, files in os.walk(folder_path):
    for filename in files:
        if filename.endswith(".csv") and file_substring in filename and add_substring not in filename:

            result_df = pd.read_csv(os.path.join(root, filename))

            # Drop columns that are entirely NaN (i.e. the ones created by trailing commas)
            result_df = result_df.dropna(axis=1, how='all')

            # Remove any row without track data via empty/NaN
            result_df = result_df[result_df['frameData_trackData'].apply(lambda x: bool(x) if isinstance(x, (list, str, dict)) else pd.notna(x))]

            # Split out important track data into separate columns
            try:
                # First check if the column exists
                if 'frameData_trackData' not in result_df.columns:
                    print(f"Warning: 'frameData_trackData' column not found in {filename}")
                else:
                    # Define a function to safely extract track data
                    def extract_track_data(x):
                        try:
                            if pd.isna(x) or not x:
                                return pd.Series([None] * 10)
                            
                            # Convert string representation to actual data structure
                            data = eval(str(x))
                            
                            # Handle case where data might not be a list of lists
                            if not isinstance(data, list) or not data:
                                return pd.Series([None] * 10)
                            
                            # Extract first track and ensure it has at least 10 elements
                            track = data[0]
                            if len(track) < 10:
                                # Pad with None for missing elements
                                track = track + [None] * (10 - len(track))
                            
                            return pd.Series(track[:10])
                        except Exception as e:
                            print(f"Error processing track data: {e}")
                            return pd.Series([None] * 10)
                    
                    # Apply the extraction function and assign to columns
                    result_df[['tid', 'posx', 'posy', 'posz', 'velx', 'vely', 'velz', 'accx', 'accy', 'accz']] = \
                        result_df['frameData_trackData'].apply(extract_track_data)
                    
                    # Convert numeric columns to float, handling NaN values
                    numeric_cols = ['posx', 'posy', 'posz', 'velx', 'vely', 'velz', 'accx', 'accy', 'accz']
                    result_df[numeric_cols] = result_df[numeric_cols].apply(pd.to_numeric, errors='coerce')

            except Exception as e:
                print(f"Error occurred during track data extraction: {e}")
                print(f"For file: {filename}")
                print("\nEnsure a valid value is in every field of 'frameData_trackData'\n")
         
            # Drop the original 'frameData_trackData' column
            result_df = result_df.drop('frameData_trackData', axis=1)

            # Apply the function to the 'frameData_pointCloud' column
            point_cloud_values = result_df['frameData_pointCloud'].apply(split_point_cloud)

            # Create a DataFrame from the point cloud values
            point_cloud_df = pd.DataFrame(point_cloud_values.tolist())

            # Rename the columns
            num_points = len(point_cloud_df.columns) // 5
            column_names = []

            for i in range(num_points):
                column_names.extend([f'pointx{i+1}', f'pointy{i+1}', f'pointz{i+1}', f'doppler{i+1}', f'snr{i+1}'])
            point_cloud_df.columns = column_names

            if sidewaysEVM:
                for i in range(num_points):
                    point_cloud_df[[f'pointx{i+1}', f'pointz{i+1}']] = point_cloud_df[[f'pointz{i+1}', f'pointx{i+1}']]
                
                    # Swap X and Z for position, velocity, and acceleration data
                    result_df[['posx', 'posz']] = result_df[['posz', 'posx']]
                    result_df[['velx', 'velz']] = result_df[['velz', 'velx']]
                    result_df[['accx', 'accz']] = result_df[['accz', 'accx']]

                # # Remove all columns with 'x' in their names
                # x_columns = [col for col in result_df.columns if 'x' in col]
                # result_df = result_df.drop(columns=x_columns)

            # Concatenate the original DataFrame with the point cloud DataFrame
            result_df = pd.concat([result_df, point_cloud_df], axis=1)

            # Removing all columns up until column name 'tid' which is the first needed data column
            result_df = result_df.loc[:, 'tid':]

            # Get the file name and extension as substrings
            new_filename, ext = os.path.splitext(filename)

            # Create the output CSV with the original file name and the 'add_substring' variable defined at the top
            output_csv_file = os.path.join(root, new_filename + add_substring + ext)

            # Save the resulting DataFrame as a new CSV file
            result_df.to_csv(output_csv_file, index=False)

            # Append this file's df to the superset df that will be saved as a separate file at the end
            combined_df.append(result_df)

            print(f"Saved rows written to {output_csv_file}")

print("Saving combined dataframe")
combined_df = pd.concat(combined_df, ignore_index=True)
combined_df.to_csv(os.path.join(folder_path + 'combined.csv'), index=False)
