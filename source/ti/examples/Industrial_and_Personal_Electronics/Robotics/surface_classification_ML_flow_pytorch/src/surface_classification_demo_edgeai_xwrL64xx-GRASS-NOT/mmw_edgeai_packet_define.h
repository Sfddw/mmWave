/**************************************************************************
 ***** Model Composer Serial Packet Types and Values Data Structures ******
 **************************************************************************/

enum command_cmd { //Commands sent by host to target MCU
    get_capabilities_cmd = 0x01,
    list_sensors_cmd = 0x02,
    configure_pipeline_cmd = 0x03,
    list_models_cmd = 0x04,
    remove_model_cmd = 0x05,
    start_of_model_upload_cmd = 0x06,
    end_of_model_upload_cmd = 0x07,
    start_streaming_cmd = 0x08,
    stop_streaming_cmd = 0x09,
    list_inferencing_values_cmd = 0x0a,
    read_property_cmd = 0x0c,
    write_property_cmd = 0x0d,
    list_properties_cmd = 0x0e,
    message_start_cmd = 0xed,
    message_end_cmd = 0x9e
};

enum response_cmd { //Responses to be sent by target or received from GUI and understood by target
    //bidirectional
    error = 0x00,
    //received commands
    get_capabilities = 0x01,
    list_sensors = 0x02,
    configure_pipeline = 0x03,
    list_models = 0x04,
    remove_model = 0x05,
    start_of_model_upload = 0x06,
    end_of_model_upload = 0x07,
    start_streaming = 0x08,
    stop_streaming = 0x09,
    list_inferencing_values = 0x0a,
    property_read = 0x0c,
    property_written = 0x0d,
    list_properties = 0x0e,
    message_start = 0xed,
    message_end = 0x9e
};

enum payload_length {
    error_length = 0x03,                    //check
    get_capability_cmd_length = 0x00,           //check
    get_capability_length = 0x0b,             // "Device_name" + 4 = 7 + 4 = 11
    list_sensors_cmd_length = 0x00,             //check
    configure_pipeline_cmd_length = 0x02,
    configure_pipeline_length = 0x00,
    list_models_cmd_length = 0x00,
    list_models_length = 0x03,
    remove_model_length = 0x00,
    start_of_model_upload_length = 0x00,
    end_of_model_upload_length = 0x00,
    start_streaming_cmd_length = 0x00,
    start_streaming_length = 0x00,
    stop_streaming_cmd_length = 0x00,
    stop_streaming_length = 0x00,
    reserved_length = 0x00,
    read_property_cmd_length = 0x01,
    write_property_cmd_length = 0x04,
    property_read_length = 0x05,
    property_written_length = 0x01,
    list_properties_cmd_length = 0x00,
    list_properties_length = 0x0e           //check

};

enum error_payload_comp { //Response payload components
    command = 0x01,              //dummy
    error_number = 0x0f,      //dummy
    error_meassage = 0x37     //dummy (Optional now)
};

enum get_capabilities_payload_comp { //Response payload components
    API_version = 0x01,
    capability_bits_flag = 0b00000001,      //0-2 bits:-reserved=000, 3rd bit:-crc checksum=0, 4th bit:-bi-directional=1(enabled), 5th bit:-big endian=1(yes, else little endian), 6th bit:- upload=1(enabled), 7th bit:-inference=1(enabled)
    sdk_major_version = 0x05,         // mmwave_l_sdk_major_version = 5
    sdk_minor_version = 0x05         // mmwave_l_sdk_minor_version = 4
};

enum list_sensor_payload_comp { //Response payload components
    sensor_count1 = 0x01,           //dummy
    sensor_count2 = 0x02,           //dummy
    sensor_count3 = 0x03,           //dummy
    sensor_count4 = 0x04,           //dummy
    sensor_count5 = 0x05,           //dummy
    sensor_index1 = 0x00,           //dummy
    sensor_index2 = 0x01,           //dummy
    sensor_index3 = 0x02,           //dummy
    sensor_index4 = 0x03,           //dummy
    sensor_index5 = 0x04,           //dummy
    sensor1_info = 0x37,      //dummy (Optional now)
    sensor2_info = 0x37,      //dummy (Optional now)
    sensor3_info = 0x37,      //dummy (Optional now)
    sensor4_info = 0x37,      //dummy (Optional now)
};


enum configure_pipeline_cmd_payload_mode { //Response payload components
    data_acquisition = 0x01,
    sensor_inferencing = 0x02,
    host_inferencing = 0x03,
    loopback = 0x04
};


enum list_models_payload_comp { //Response payload components
    model_index1 = 0x00,
    model_index2 = 0x01,
    model_index3 = 0x02,
    model_count1 = 0x01,
    model_count2 = 0x02,
    model_count3 = 0x03,
};

enum list_properiess_payload_comp { //Response payload components
    property_index1 = 0x00,
    property_index2 = 0x01,
    property_index3 = 0x02,
    property_index4 = 0x03,
    property_index5 = 0x04,
    property_index6 = 0x05,
    property_index7 = 0x06,
    property_index8 = 0x07,
    property_count1 = 0x01,
    property_count2 = 0x02,
    property_count3 = 0x03,
    property_count4 = 0x04,
    property_count5 = 0x05,
    property_count6 = 0x06,
    property_count7 = 0x07,
    property_count8 = 0x08,
    property_dataformat1 = 0x01,        //data format: Int8
    property_dataformat2 = 0x02,        //data format: Int16
    property_dataformat3 = 0x03,        //data format: Int32
    property_dataformat4 = 0x04,        //data format: Uint8
    property_dataformat5 = 0x05,        //data format: Uint16
    property_dataformat6 = 0x06,        //data format: Uint32
    property_dataformat7 = 0x07,        //data format: Float16
    property_dataformat8 = 0x08,        //data format: Float32
    property_dataformat9 = 0x09,        //data format: Float64
};

enum list_inferences_payload_comp { //Response payload components
    inference_index1 = 0x00,
    inference_index2 = 0x01,
    inference_index3 = 0x02,
    inference_index4 = 0x03,
    inference_index5 = 0x04,
    inference_index6 = 0x05,
    inference_index7 = 0x06,
    inference_index8 = 0x07,
    inference_count1 = 0x01,
    inference_count2 = 0x02,
    inference_count3 = 0x03,
    inference_count4 = 0x04,
    inference_count5 = 0x05,
    inference_count6 = 0x06,
    inference_count7 = 0x07,
    inference_count8 = 0x08,
    inference_dataformat1 = 0x01,        //data format: Int8
    inference_dataformat2 = 0x02,        //data format: Int16
    inference_dataformat3 = 0x03,        //data format: Int32
    inference_dataformat4 = 0x04,        //data format: Uint8
    inference_dataformat5 = 0x05,        //data format: Uint16
    inference_dataformat6 = 0x06,        //data format: Uint32
    inference_dataformat7 = 0x07,        //data format: Float16
    inference_dataformat8 = 0x08,        //data format: Float32
    inference_dataformat9 = 0x09,        //data format: Float64
};
