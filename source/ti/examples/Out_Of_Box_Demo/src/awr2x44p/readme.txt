AWR2x44p Projectspec Steps to Run

software versions needed
- CCS 12.8
- sysconfig 1.22
- mmwave_mcuplus_SDK 4.7.0.1

Steps
1) First in order to get CCS compatible with the device one must navigate to the AWR2944P_CSP folder in the SDK at this path

C:/ti/mmwave_mcuplus_sdk_04_07_00_01\mmwave_mcuplus_sdk_04_07_00_01\tools\AWR2X44P_CSP\AWR2944P CSP

2) Take the individual files in these folders and place then in the CCS folder

3) For example, take the following linker file "AWR2944P CSP\ccs_base\arm\include\awr2x44p_r5f.cmd" and place it in the same respective folder in CCS like so "ccs1281\ccs\ccs_base\arm\include\awr2x44p_r5f.cmd". Do this for all the files present the CSP folder.

4) There now should be CCS support for 2x44p. Build the projectspec files and the demo can be run.
	Note* If running on CCS start the cores in the respective order (R5, M4, DSP)

5) To flash the board refer to section 4.2 in the SDK user guide here

C:/ti/mmwave_mcuplus_sdk_04_07_00_01/mmwave_mcuplus_sdk_04_07_00_01/docs/mmwave_mcuplus_sdk_user_guide.pdf

6) To load config and visualize one can use the mmWave Demo Visualizer. For details on utilizing the user guide refer to the SDK user guide as well.

https://dev.ti.com/gallery/view/mmwave/mmWave_Demo_Visualizer/ver/4.7.0/

7) Profiles to load are available in the SDK at this path

C:/ti/mmwave_mcuplus_sdk_04_07_00_01\mmwave_mcuplus_sdk_04_07_00_01\ti\demo\awr2x44P\mmw_ddm\profiles

Note* There is a possibility that an error will be returned by CCS that says

"Device 'Cortex R.AWR2x44P' is not current recognized"

Follow the instructions and access Help -> Check for Updates. This should resolve the error.
