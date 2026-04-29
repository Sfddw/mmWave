
# 2944 demo names
DEMO_NAME_OOB_2944 = 'AWR2944 Object detection'
DEMO_NAME_HECR = "High end Corner Radar"

AWR2944_DEMO_TYPES = [DEMO_NAME_OOB_2944, DEMO_NAME_HECR]
AWR2544_DEMO_TYPES = ['AWR2544 OOB Demo']
AM273x_DEMO_TYPES = ['AM273x Cascade Demo']

OS_TYPES = ["Windows", "Linux"]

# Hold array of all the demos to check against in previous file
OBJECT_TYPES = ["STATIONARY", "MOVING", "TRACKING"]

#Device List
DEVICE_LIST = ["AWR2944", "AWR2544", ""]

PCAN_DEVICE_LIST = []

# Streaming Interface List
AWR2944_INTERFACE_LIST = ['UART', 'CAN-FD', 'ENET']
AWR2544_INTERFACE_LIST = ['ENET']

# Different methods to color the points 
COLOR_MODE_SNR = 'SNR'
COLOR_MODE_HEIGHT = 'Height'
COLOR_MODE_DOPPLER = 'Doppler'
COLOR_MODE_TRACK = 'Associated Track'


# Com Port names
CLI_XDS_SERIAL_PORT_NAME = 'XDS110 Class Application/User UART'
DATA_XDS_SERIAL_PORT_NAME = 'XDS110 Class Auxiliary Data Port'
CLI_SIL_SERIAL_PORT_NAME = 'Enhanced COM Port'
DATA_SIL_SERIAL_PORT_NAME = 'Standard COM Port'

#Magic word
UART_MAGIC_WORD = bytearray(b'\x02\x01\x04\x03\x06\x05\x08\x07')


# Configurables
MAX_POINTS = 1000
MAX_PERSISTENT_FRAMES = 10

# Classifier Configurables
MAX_NUM_TRACKS = 20 # This could vary depending on the configuration file. Use 20 here as a safe likely maximum to ensure there's enough memory for the classifier


# Defined TLV's
MMWDEMO_OUTPUT_MSG_DETECTED_POINTS                      = 1
MMWDEMO_OUTPUT_MSG_RANGE_PROFILE                        = 2
MMWDEMO_OUTPUT_MSG_NOISE_PROFILE                        = 3
MMWDEMO_OUTPUT_MSG_AZIMUT_STATIC_HEAT_MAP               = 4
MMWDEMO_OUTPUT_MSG_RANGE_DOPPLER_HEAT_MAP               = 5
MMWDEMO_OUTPUT_MSG_STATS                                = 6
MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO            = 7
MMWDEMO_OUTPUT_MSG_AZIMUT_ELEVATION_STATIC_HEAT_MAP     = 8
MMWDEMO_OUTPUT_MSG_TEMPERATURE_STATS                    = 9
MMWDEMO_OUTPUT_MSG_TRACKER                              = 10
MMWDEMO_OUTPUT_MSG_RANSAC_FILTER_MASK                   = 11
MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_COMPACT              = 12
MMWDEMO_OUTPUT_SNR                                      = 13

# Expected minimums and maximums to bound the range of colors used for coloring points
SNR_EXPECTED_MIN = 5
SNR_EXPECTED_MAX = 40
SNR_EXPECTED_RANGE = SNR_EXPECTED_MAX - SNR_EXPECTED_MIN
DOPPLER_EXPECTED_MIN = -30
DOPPLER_EXPECTED_MAX = 30
DOPPLER_EXPECTED_RANGE = DOPPLER_EXPECTED_MAX - DOPPLER_EXPECTED_MIN
