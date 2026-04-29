"""
Read in the data from the CSV files and concatenate into single dataframe
"""

import matplotlib.patches as mpatches

START_BIN = 3
END_BIN = 14
class_data = {'DRY':'0', 'WET':'1'}

## Read in the CSV files and concatenate into one large dataset. 
df_csv_append = pd.DataFrame()
for file in file_names:
    df = pd.read_csv(file)
    df_csv_append = pd.concat([df_csv_append, df], ignore_index=True)

# sort the rows by classification column. 
df_data = df_csv_append.sort_values(by = 'classification') 

# separate the classes, and count how many of each classification are present. 
df0_data, df1_data = df_data.query('classification == 0').copy(), df_data.query('classification == 1').copy()
print(f"Class: DRY records: {len(df0_data)}")
print(f"Class: WET records: {len(df1_data)}")
print(f"Total: {len(df_data)}")

# subsample the range bins and transpose the table in order to plot by column. 
df0_data = df0_data.iloc[:,START_BIN:END_BIN].T
df1_data = df1_data.iloc[:,START_BIN:END_BIN].T

# Visualise the datasets. 
## DRY data 
df0_data.plot(legend=False, title=f"DRY datasets  {df0_data.shape}")
plt.xlabel('Range bin')
plt.ylabel('Amplitude')
plt.grid()

## WET data 
df1_data.plot(legend=False, title=f"WET datasets {df1_data.shape}")
plt.xlabel('Range bin')
plt.ylabel('Amplitude')
plt.grid()

# Overlay the plots. 
fig, (ax3, ax4) = plt.subplots(1,2, figsize=(15, 5))
fig.suptitle('DRY versus WET')
ax3.plot(df1_data, color='green')
ax3.plot(df0_data, color='blue', alpha=0.4)
ax4.plot(df0_data, color='blue')
ax4.plot(df1_data, color='green', alpha=0.4)
plt.xlabel('Range bin')
plt.ylabel('Amplitude')

# Create manual legend. 
handles, labels = ax3.get_legend_handles_labels()
patch = mpatches.Patch(color='blue', label='DRY data')
handles.append(patch)
patch = mpatches.Patch(color='green', label='WET data')
handles.append(patch)
plt.legend(handles=handles)
plt.tight_layout()

