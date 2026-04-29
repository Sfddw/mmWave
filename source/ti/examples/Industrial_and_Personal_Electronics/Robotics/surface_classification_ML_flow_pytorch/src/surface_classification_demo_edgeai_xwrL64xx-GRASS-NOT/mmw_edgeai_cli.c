/*  
    Main TICloudAgent serial communication driver code for EdgeAI Studio's Model Composer

    "CLI_MMWaveGetCapabilitiesEdgeAi" function is fully commented and can be used as a reference to how the command/response structure works
*/


#include "mmw_edgeai_cli.h"
#include "mmw_edgeai_packet_define.h"


const char sensor_index1_info[] = "{\"name\":\"IWRL6432\",\"type\":3,\"dataFormat\":8,\"labels\":\"x\"}";

const char *classIdToName[] = {"Intended Surface", "Unintended Surface"};

const char model_index1_info[] = "{\"name\":\"Linear_3l\",\"task\":\"Radar_Surface_Classification\",\"projectID\":\"Project_Name\",\"classIdToName\":{\"0\": \"Intended Surface\",\"1\": \"Unintended Surface\"}}";
const char model_index2_info[] = "{\"name\":\"Linear_4l\",\"task\":\"Radar_Surface_Classification\",\"projectID\":\"Project_Name\",\"classIdToName\":{\"0\": \"Intended Surface\",\"1\": \"Unintended Surface\"}}";
const char* model_array[] = {model_index1_info, model_index2_info};

const char inference_index1_info[] = "inference_result";
const char inference_index2_info[] = "class0_probability";
const char inference_index3_info[] = "class1_probability";
const char* inference_array[] = {inference_index1_info, inference_index2_info, inference_index3_info};

const char property_index1_info[] = "samples";
const char* property_array[] = { property_index1_info};

void CLI_write_EdgeAI(UART_Handle uartHandle, UART_Transaction trans, void* buf, uint32_t count)
{
    UART_Transaction trans2;
    UART_Transaction_init(&trans2);
    trans2.buf = buf;
    trans2.count = count;
    UART_write(uartHandle, &trans2);
}

int32_t CLI_readLine_EdgeAI(UART_Handle uartHandle, char *lineBuf, uint32_t bufSize)
{
    int32_t status = SystemP_FAILURE;

    if(uartHandle!=NULL)
    {
        uint32_t done = 0;
        UART_Transaction trans;
        uint8_t responseString[64];
        int32_t  transferOK;
        while(!done)
        {
            memset(&responseString, 0, sizeof(responseString));
            status = SystemP_SUCCESS;
            while(done == 0)
            {
                UART_Transaction_init(&trans);
                // Bug with UART driver missing bytes alleviated via initializing the transaction twice
                UART_Transaction_init(&trans);
                trans.buf   = &responseString;
                trans.count = 4;
                transferOK = UART_read(uartHandle, &trans);
                // DebugP_log("Reading %x\n", responseString);

                /*
                    Code below can sometimes help with UART driver bug and prevent communication timeouts between sensor and Model Composer 
                */
                if(responseString[0] == 0x9e)
                {
                    // shift every value over to the left
                    memmove(responseString, responseString + 1, 63);
                    // set the last element to 0 to avoid undefined behavior
                    responseString[63] = 0;
                    // find the first 0 value and replace it with 0x9e
                    for (int i = 0; i < 64; i++) {
                        if (responseString[i] == 0) {
                            responseString[i] = 0x9e;
                            break; // stop searching after finding the first 0
                        }
                    }
                    memcpy(&lineBuf[0], &responseString[0], 64);
                    done = 1;
                }
                if((SystemP_SUCCESS != (transferOK)) || (UART_TRANSFER_STATUS_SUCCESS != trans.status))
                {
                    done = 1;
                    status = SystemP_FAILURE;
                }
                /* 
                    Configure Pipeline is a special command of type "0x03" that comes from Model Composer 
                    as it has a payload of its own. For this reason, follow special logic here
                */
                if(responseString[1] == 0x03)
                {
                    done = 1;
                    memcpy(&lineBuf[0], &responseString[0], 4);
                    UART_Transaction_init(&trans);
                    // Bug with UART driver missing bytes alleviated via initializing the transaction twice
                    UART_Transaction_init(&trans);
                    memset(&responseString, 0, sizeof(responseString));
                    trans.buf   = &responseString;
                    trans.count = 3;
                    transferOK = UART_read(uartHandle, &trans);
                    memcpy(&lineBuf[4], &responseString[0], 3);
                }
                if(responseString[3] == 0x9e && done == 0)
                {
                    done = 1;
                    memcpy(&lineBuf[0], &responseString[0], 4);
                }
                // DebugP_log("Reading %02x\n", responseString[0]);
                // DebugP_log("Reading address %02x\n", &responseString[0]);
                if(responseString[0] == 0x9e && done == 0)
                {
                    done = 1;
                    memcpy(&lineBuf[0], &responseString[1], 4);
                }
            }
        }
    }
    return status;
}

void CLI_PayloadLengthCalcAndWrite(UART_Handle uartHandle, UART_Transaction trans, uint32_t original_data_length)
{
    uint32_t modified_data_length = 0x0;
    uint32_t payload_length_byte_size = 1;
    
    if(original_data_length<=0x7f)
    {
        modified_data_length = original_data_length;
        payload_length_byte_size = 1;
    }
    else if((original_data_length>=0x80) && (original_data_length<=0x3ff))
    {
        modified_data_length = 0x8000 + original_data_length;
        payload_length_byte_size = 2;
    }
    else if(original_data_length>=0x4000)
    {
        modified_data_length = 0xc00000 + original_data_length;
        payload_length_byte_size = 3;
    }
    // DebugP_log(" ========== original_data_length is %d ==========\n", original_data_length);
    // DebugP_log(" ========== modified_data_length is %d ==========\n", modified_data_length);

    if(payload_length_byte_size==1)
    {
        uint8_t data_byte1 = modified_data_length & 0xFF;
        //DebugP_log(" ========== One Byte ==========\n");
        CLI_write_EdgeAI(uartHandle, trans, &data_byte1, 1);
    }
    else if(payload_length_byte_size==2)
    {
        uint8_t data_byte1 = (modified_data_length>>8) & 0xFF;
        uint8_t data_byte2 = modified_data_length & 0xFF;
        //DebugP_log(" ========== Two Byte ==========\n");
        CLI_write_EdgeAI(uartHandle, trans, &data_byte1, 1);
        CLI_write_EdgeAI(uartHandle, trans, &data_byte2, 1);
    }
    else if(payload_length_byte_size==3)
    {
        uint8_t data_byte1 = (modified_data_length>>16) & 0xFF;
        uint8_t data_byte2 = (modified_data_length>>8) & 0xFF;
        uint8_t data_byte3 = modified_data_length & 0xFF;
        //DebugP_log(" ========== Three Byte ==========\n");
        CLI_write_EdgeAI(uartHandle, trans, &data_byte1, 1);
        CLI_write_EdgeAI(uartHandle, trans, &data_byte2, 1);
        CLI_write_EdgeAI(uartHandle, trans, &data_byte3, 1);
    }   


}

int32_t CLI_MMWaveGetCapabilitiesEdgeAi(int32_t argc, UART_Handle uartHandle)
{
    // Default return condition, can be used in order to add conditional error checks later
    int32_t retVal = SystemP_SUCCESS;

    // Below variables like "message_start" are assigned in mmw_edgeai_packet_define.h
    uint8_t msgStart = message_start;
    uint8_t msgCmd = get_capabilities_cmd;
    uint8_t msgAPI = API_version;
    uint8_t msgFlags = capability_bits_flag;
    uint8_t msgSdkMajor = sdk_major_version;
    uint8_t msgSdkMinor = sdk_minor_version;
    uint8_t msgEnd = message_end;

    /*
        The string is defined in the manner below in order to make absolute sure of string length. This is to avoid inclusion of null terminator \0 or other unwanted bytes
        Can be done in other ways as long as packet length is carefully tracked
    */
    char deviceName[8];
    memcpy(deviceName, "IWRL6432", 8);
    
    // This UART_Transaction is not actually used, and is merely made to workaround a current bug involving the UART driver which is fixed via doing UART_Transaction_init twice
    UART_Transaction trans;
    UART_Transaction_init(&trans);

    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);

    uint32_t get_capability_payload_length = sizeof(deviceName);
    // The length below has +4 because we are sending 4 extra bytes worth of data longside the deviceName. These 4 bytes are msgAPI, msgFlags, msgSdkMajor, mand sgSdkMinor
    CLI_PayloadLengthCalcAndWrite(uartHandle, trans, get_capability_payload_length+4);

    CLI_write_EdgeAI(uartHandle, trans, &msgAPI, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgFlags, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgSdkMajor, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgSdkMinor, 1);
    CLI_write_EdgeAI(uartHandle, trans, &deviceName, sizeof(deviceName));
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
    return retVal;
}

int32_t CLI_MMWaveListSensorsEdgeAi (int32_t argc, UART_Handle uartHandle)
{
    int32_t retVal = SystemP_SUCCESS;

    uint8_t msgStart = message_start;
    uint8_t msgCmd = list_sensors;
    uint8_t msgCount = sensor_count1;
    uint8_t msgIndex = sensor_index1;
    uint8_t msgEnd = message_end;

    UART_Transaction trans;
    UART_Transaction_init(&trans);

    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    int sensor_info_length = (strlen(sensor_index1_info));
    CLI_PayloadLengthCalcAndWrite(uartHandle, trans,sensor_info_length+2);
    CLI_write_EdgeAI(uartHandle, trans, &msgCount, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgIndex, 1);
    CLI_write_EdgeAI(uartHandle, trans, (void*) &sensor_index1_info, sensor_info_length);
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
    return retVal;
}

int32_t CLI_MMWaveListModelsEdgeAi (int32_t argc, UART_Handle uartHandle, uint8_t modelNum)
{
    int32_t retVal = SystemP_SUCCESS;

    uint8_t msgStart = message_start;
    uint8_t msgCmd = list_models;
    uint8_t msgCount = model_count1;
    uint8_t msgIndex = model_index1;
    uint8_t msgEnd = message_end;
    UART_Transaction trans;
    UART_Transaction_init(&trans);

    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    int model_info_length = (strlen(model_array[modelNum]));
    CLI_PayloadLengthCalcAndWrite(uartHandle, trans,model_info_length+2);
    CLI_write_EdgeAI(uartHandle, trans, &msgCount, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgIndex, 1);
    CLI_write_EdgeAI(uartHandle, trans, (void*) model_array[modelNum], model_info_length);
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
    return retVal;
}

int32_t CLI_MMWaveListInferencingValuesEdgeAi (int32_t argc, UART_Handle uartHandle, uint8_t inferenceValue)
{
    int32_t retVal = SystemP_SUCCESS;
    uint8_t msgStart = message_start;
    uint8_t msgCmd = list_inferencing_values;
    uint8_t msgDataformat = inference_dataformat8;
    uint8_t msgEnd = message_end;
    UART_Transaction trans;
    UART_Transaction_init(&trans);
    uint8_t inferenceElement = 0;
    uint8_t msgCount = sizeof(inference_array) / sizeof(inference_array[0]);
    
    while (inferenceElement < msgCount)
    {
        CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
        CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
        int inference_info_length = (strlen(inference_array[inferenceElement]));
        CLI_PayloadLengthCalcAndWrite(uartHandle, trans,inference_info_length+3);
        CLI_write_EdgeAI(uartHandle, trans, &msgCount, 1);
        CLI_write_EdgeAI(uartHandle, trans, &inferenceElement, 1);
        CLI_write_EdgeAI(uartHandle, trans, &msgDataformat, 1);
        CLI_write_EdgeAI(uartHandle, trans, (void*) inference_array[inferenceElement], inference_info_length);
        CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
        inferenceElement++;
    }
    return retVal;
}

int32_t CLI_MMWaveListPropertiesEdgeAi (int32_t argc, UART_Handle uartHandle)
{
    int32_t retVal = SystemP_SUCCESS;
    uint8_t msgStart = message_start;
    uint8_t msgCmd = list_properties;
    uint8_t msgCount = property_count1;
    uint8_t msgIndex = property_index1;
    uint8_t msgDataformat = inference_dataformat8;
    uint8_t msgEnd = message_end;
    UART_Transaction trans;
    UART_Transaction_init(&trans);

    while (msgIndex < msgCount)
    {
        CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
        CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
        int property_info_length = (strlen(property_array[msgIndex]));
        CLI_PayloadLengthCalcAndWrite(uartHandle, trans,property_info_length+3);
        CLI_write_EdgeAI(uartHandle, trans, &msgCount, 1);
        CLI_write_EdgeAI(uartHandle, trans, &msgIndex, 1);
        CLI_write_EdgeAI(uartHandle, trans, &msgDataformat, 1);
        CLI_write_EdgeAI(uartHandle, trans, (void*) property_array[msgIndex], property_info_length);
        CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
        msgIndex++;
    }
    

    return retVal;
}

int32_t CLI_MMWaveConfigurePipelineEdgeAi (int32_t argc, UART_Handle uartHandle)
{
    int32_t retVal = SystemP_SUCCESS;
    uint8_t msgStart = message_start;
    uint8_t msgCmd = configure_pipeline;
    uint8_t msgLength = 0x0;
    uint8_t msgEnd = message_end;
    UART_Transaction trans;
    UART_Transaction_init(&trans);

    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgLength, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
    
    return retVal;
}

int32_t CLI_MMWaveStartStreamingEdgeAi (int32_t argc, UART_Handle uartHandle)
{
    int32_t retVal = SystemP_SUCCESS;
    uint8_t msgStart = message_start;
    uint8_t msgCmd = start_streaming;
    uint8_t msgLength = 0x0;
    uint8_t msgEnd = message_end;
    UART_Transaction trans;
    UART_Transaction_init(&trans);

    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgLength, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);

    return retVal;
}

int32_t CLI_MMWaveStopStreamingEdgeAi (int32_t argc, UART_Handle uartHandle)
{
    int32_t retVal = SystemP_SUCCESS;
    uint8_t msgStart = message_start;
    uint8_t msgCmd = stop_streaming;
    uint8_t msgLength = 0x0;
    uint8_t msgEnd = message_end;
    UART_Transaction trans;
    UART_Transaction_init(&trans);

    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgLength, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);

    return retVal;
}

int32_t CLI_MMWaveSendDataEdgeAi (int32_t argc, UART_Handle uartHandle, MmwDemo_output_message_surface classificationResultStruct)
{
    int32_t retVal = SystemP_SUCCESS;
    uint8_t msgStart = message_start;
    unsigned char msgCmdType = 0x1; //why 0x1? has to be 4 bits
    unsigned char msgChannelType = 0x5;
    uint8_t result = (msgCmdType << 4) | (msgChannelType & 0x0F);
    uint8_t msgCmd = result;
    uint8_t msgEnd = message_end;
    
    float classificationResult_class1 = 1 - classificationResultStruct.classificationResult;

    // Model outputs a 0 for intended surface with current setup, flipping it here 
    float float_array[] = {classificationResultStruct.surfaceClassified, classificationResult_class1, classificationResultStruct.classificationResult};
    uint8_t msgCount = 3;
    uint8_t inferenceElement = 0;

    UART_Transaction trans;
    UART_Transaction_init(&trans);
    CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    int property_info_length = sizeof(float) * msgCount;
    CLI_PayloadLengthCalcAndWrite(uartHandle, trans, property_info_length);
    while (inferenceElement < msgCount)
    {
        DebugP_log(" ========== value %d is %f ==========\n", inferenceElement, float_array[inferenceElement]);
        CLI_write_EdgeAI(uartHandle, trans, &float_array[inferenceElement], 4);
        inferenceElement++;
    }
    CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);
    return retVal;
}

int32_t CLI_MMWavePropertyWrittenEdgeAi (int32_t argc, char* cmdString, UART_Handle uartHandle)
{
    
    /*

    Currently not being used. Planned for future release which includes dynamic thresholding

    */    
    
    int32_t retVal = SystemP_SUCCESS;
    // uint8_t msgStartReceived = cmdString[0];
    // uint8_t msgCmdReceived = cmdString[1];
    // uint8_t msgLengthReceived = cmdString[2];
    // uint8_t msgIndexReceived = cmdString[3];
    // uint8_t msgValueReceived = cmdString[4];
    // uint8_t msgStart = message_start;
    // uint8_t msgCmd = property_written;
    // uint8_t msgLength = 0x01;
    // uint8_t msgID = 0x00;
    // uint8_t msgEnd = message_end;
    // uint8_t msgCount = property_count2;
    // uint8_t msgIndex = property_index1;
    // uint8_t msgToSend = result;
    // DebugP_log(" ========== Received property write ==========\n");
    // UART_Transaction trans;
    // UART_Transaction_init(&trans);
    // CLI_write_EdgeAI(uartHandle, trans, &msgStart, 1);
    // CLI_write_EdgeAI(uartHandle, trans, &msgCmd, 1);
    // CLI_write_EdgeAI(uartHandle, trans, &msgLength, 1);
    // CLI_write_EdgeAI(uartHandle, trans, &msgID, 1);
    // CLI_write_EdgeAI(uartHandle, trans, &msgEnd, 1);

    return retVal;

}