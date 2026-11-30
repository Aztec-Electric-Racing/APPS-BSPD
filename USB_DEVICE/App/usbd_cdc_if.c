/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include <string.h>
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */

/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
uint8_t UserRxBuffer[USER_RX_BUFFER_SIZE];
volatile uint32_t UserRxLength = 0;
volatile uint8_t DataReceivedFlag = 0;
volatile uint8_t UsbPortOpen = 0;
volatile uint8_t UsbPortJustOpened = 0;

/* Terminals usually send one character per USB packet, so build up a line here */
static uint8_t LineBuffer[USER_RX_BUFFER_SIZE];
static uint32_t LineLength = 0;

#define CDC_TX_QUEUE_SIZE 4096U
static uint8_t TxQueue[CDC_TX_QUEUE_SIZE];
static volatile uint16_t TxQueueHead = 0U;
static volatile uint16_t TxQueueTail = 0U;
static volatile uint8_t TxTransferInFlight = 0U;
static volatile uint16_t TxTransferLength = 0U;

/* Line coding reported to the host: 115200 baud, 1 stop bit, no parity, 8 data bits */
static uint8_t LineCoding[7] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 };
/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceHS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_HS =
{
  CDC_Init_HS,
  CDC_DeInit_HS,
  CDC_Control_HS,
  CDC_Receive_HS,
  CDC_TransmitCplt_HS
};

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Initializes the CDC media low layer over the USB HS IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_HS(void)
{
  /* USER CODE BEGIN 8 */
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  TxTransferLength = 0U;
  TxTransferInFlight = 0U;
  UsbPortOpen = 0;
  return (USBD_OK);
  /* USER CODE END 8 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @param  None
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_HS(void)
{
  /* USER CODE BEGIN 9 */
  TxTransferLength = 0U;
  TxTransferInFlight = 0U;
  UsbPortOpen = 0;
  return (USBD_OK);
  /* USER CODE END 9 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 10 */
  switch(cmd)
  {
  case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

  case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

  case CDC_SET_COMM_FEATURE:

    break;

  case CDC_GET_COMM_FEATURE:

    break;

  case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
  case CDC_SET_LINE_CODING:
    /* Baud rate doesn't affect a virtual COM port, just remember it so GET returns what the host set */
    if (length >= sizeof(LineCoding))
    {
      memcpy(LineCoding, pbuf, sizeof(LineCoding));
    }
    break;

  case CDC_GET_LINE_CODING:
    /* pbuf is a shared scratch buffer, it must be filled or the host reads back garbage (e.g. 0 baud) */
    memcpy(pbuf, LineCoding, sizeof(LineCoding));
    break;

  case CDC_SET_CONTROL_LINE_STATE:
  {
    /* No data stage, pbuf is the setup request. Bit 0 of wValue is DTR, which terminals
     * assert when they open the port and clear when they close it. */
    USBD_SetupReqTypedef *req = (USBD_SetupReqTypedef*)pbuf;
    uint8_t dtr = (req->wValue & 0x01U) ? 1U : 0U;
    if (dtr && !UsbPortOpen)
    {
      UsbPortJustOpened = 1U;
    }
    UsbPortOpen = dtr;
    break;
  }

  case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 10 */
}

/**
  * @brief Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAILL
  */
static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 11 */
  for (uint32_t i = 0; i < *Len; i++)
  {
    uint8_t c = Buf[i];
    if (c == '\r' || c == '\n')
    {
      /* Only hand off a line if main has finished with the previous one, otherwise drop it */
      if (LineLength > 0 && !DataReceivedFlag)
      {
        memcpy(UserRxBuffer, LineBuffer, LineLength);
        UserRxBuffer[LineLength] = '\0';
        UserRxLength = LineLength;
        DataReceivedFlag = 1;
      }
      LineLength = 0;
    }
    else if (LineLength < sizeof(LineBuffer) - 1)
    {
      LineBuffer[LineLength++] = c;
    }
  }

  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceHS);
  return (USBD_OK);
  /* USER CODE END 11 */
}

/**
  * @brief  Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_HS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 12 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceHS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceHS);
  /* USER CODE END 12 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_HS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_HS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 14 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  if (TxTransferInFlight != 0U)
  {
    TxQueueTail = (uint16_t)((TxQueueTail + TxTransferLength) % CDC_TX_QUEUE_SIZE);
    TxTransferLength = 0U;
    TxTransferInFlight = 0U;
  }
  /* USER CODE END 14 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
void CDC_ProcessTx(void)
{
  uint16_t start;
  uint16_t length;
  uint16_t head;
  uint16_t tail;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if ((TxTransferInFlight != 0U) ||
      (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) ||
      (hUsbDeviceHS.pClassData == NULL) || (TxQueueHead == TxQueueTail))
  {
    if (primask == 0U) __enable_irq();
    return;
  }

  head = TxQueueHead;
  tail = TxQueueTail;
  uint32_t queuedBytes = (head >= tail) ?
                         (uint32_t)(head - tail) :
                         (CDC_TX_QUEUE_SIZE - (uint32_t)tail + head);
  length = (uint16_t)queuedBytes;
  if (length > APP_TX_DATA_SIZE) length = APP_TX_DATA_SIZE;
  start = tail;
  TxTransferLength = length;
  TxTransferInFlight = 1U;
  if (primask == 0U) __enable_irq();

  for (uint16_t i = 0U; i < length; ++i)
  {
    UserTxBufferHS[i] = TxQueue[(start + i) % CDC_TX_QUEUE_SIZE];
  }

  if (CDC_Transmit_HS(UserTxBufferHS, length) != USBD_OK)
  {
    primask = __get_PRIMASK();
    __disable_irq();
    TxTransferLength = 0U;
    TxTransferInFlight = 0U;
    if (primask == 0U) __enable_irq();
  }
}

/**
  * @brief  Sends a null-terminated string over USB CDC.
  *         The string is copied into the persistent queue before returning.
  * @param  str: String to send
  * @retval USBD_OK if queued, USBD_BUSY if the queue is full,
  *         USBD_FAIL if the input is invalid or USB isn't configured.
  */
uint8_t CDC_SendString(const char* str)
{
  if ((str == NULL) || (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) ||
      (hUsbDeviceHS.pClassData == NULL))
  {
    return USBD_FAIL;
  }

  size_t len = strlen(str);
  if (len == 0U) return USBD_OK;
  if (len > APP_TX_DATA_SIZE) return USBD_FAIL;

  uint16_t head = TxQueueHead;
  uint16_t tail = TxQueueTail;
  uint32_t used = (head >= tail) ?
                  (uint32_t)(head - tail) :
                  (CDC_TX_QUEUE_SIZE - (uint32_t)tail + head);
  uint32_t freeBytes = CDC_TX_QUEUE_SIZE - 1U - used;
  if (len > freeBytes)
  {
    return USBD_BUSY;
  }

  for (size_t i = 0U; i < len; ++i)
  {
    TxQueue[head] = (uint8_t)str[i];
    head = (uint16_t)((head + 1U) % CDC_TX_QUEUE_SIZE);
  }
  TxQueueHead = head;
  return USBD_OK;
}
/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
