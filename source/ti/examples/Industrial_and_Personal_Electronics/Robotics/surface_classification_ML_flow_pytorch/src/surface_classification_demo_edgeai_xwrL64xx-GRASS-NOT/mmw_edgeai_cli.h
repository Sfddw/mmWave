//#include "mmw_edgeai_packet_define.h"
#include "surface.h"
#include <stdint.h>
#include <string.h>

#include <drivers/uart.h>
#include <kernel/dpl/DebugP.h>
#include "FreeRTOS.h"
#include "task.h"


/**************************************************************************
 *************************** Extern Definitions ***************************
 **************************************************************************/

void    CLI_write_EdgeAI(UART_Handle uartHandle, UART_Transaction trans, void* buf, uint32_t count);
int32_t CLI_readLine_EdgeAI(UART_Handle uartHandle, char *lineBuf, uint32_t bufSize);
void CLI_PayloadLengthCalcAndWrite(UART_Handle uartHandle, UART_Transaction trans, uint32_t original_data_length);
int32_t CLI_MMWaveGetCapabilitiesEdgeAi (int32_t argc, UART_Handle uartHandle);
int32_t CLI_MMWaveListSensorsEdgeAi (int32_t argc, UART_Handle uartHandle);
int32_t CLI_MMWaveListModelsEdgeAi (int32_t argc, UART_Handle uartHandle, uint8_t modelNum);
int32_t CLI_MMWaveListInferencingValuesEdgeAi (int32_t argc, UART_Handle uartHandle, uint8_t inferenceValue);
int32_t CLI_MMWaveListPropertiesEdgeAi (int32_t argc, UART_Handle uartHandle);
int32_t CLI_MMWaveConfigurePipelineEdgeAi (int32_t argc, UART_Handle uartHandle);
int32_t CLI_MMWaveStartStreamingEdgeAi (int32_t argc, UART_Handle uartHandle);
int32_t CLI_MMWaveStopStreamingEdgeAi (int32_t argc, UART_Handle uartHandle);
int32_t CLI_MMWaveSendDataEdgeAi (int32_t argc, UART_Handle uartHandle, MmwDemo_output_message_surface classificationResultStruct);
int32_t CLI_MMWavePropertyWrittenEdgeAi (int32_t argc, char* cmdString, UART_Handle uartHandle);