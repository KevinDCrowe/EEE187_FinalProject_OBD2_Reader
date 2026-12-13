/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "toyota_prius_2010_pt.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

#define CAN_BUFFER_SIZE 256
#define TRANSMIT_PERIOD_MS 100

// Used to set a bit mask to make sure I am getting all intended messages
#define RX_POWERTRAIN       (1U << 0)
#define RX_SPEED            (1U << 1)
#define RX_WHEEL_SPEEDS     (1U << 2)
#define RX_KINEMATICS       (1U << 3)
#define RX_STEER_ANGLE      (1U << 4)
#define RX_GEAR             (1U << 5)
#define RX_BRAKE            (1U << 6)
#define RX_GAS_PEDAL        (1U << 7)
#define RX_STEER_TORQUE     (1U << 8)
#define RX_HAZARD_LIGHTS    (1U << 11)
#define RX_SEATS_DOORS      (1U << 12)

#define RX_ALL_MESSAGES     0x19FFU

// Custom Frame ID and correction for wheel speed error
#define LEXUS_HAZARD_FRAME_ID 0x622U
#define LEXUS_WHEEL_SPEED_CORRECTION 25.71f

// Can message structure
typedef struct
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint32_t timestamp;
} CAN_Message_t;

// Buffer to store can messages until the main loop can parse them
CAN_Message_t canBuffer[CAN_BUFFER_SIZE];

// Tracking variables for last read can message (tail) and most recent received message (head)
volatile uint16_t canHead = 0;
volatile uint16_t canTail = 0;

// Counter of number of can messages received or lost due to a reading error
volatile uint32_t canReceived = 0;
volatile uint32_t canDropped = 0;

// Output message buffer
char txMsg[1024];

// Struct for storing specific pieces of data from the messages
typedef struct
{
    // POWERTRAIN - 0x1C4
    uint16_t engineRPM;

    // SPEED - 0x0B4
    float vehicleSpeed;

    // WHEEL_SPEEDS - 0x0AA
    float wheelSpeedFR;
    float wheelSpeedFL;
    float wheelSpeedRR;
    float wheelSpeedRL;

    // KINEMATICS - 0x024
    float steeringTorque;
    float accelY;

    // STEER_ANGLE_SENSOR - 0x025
    float steerAngle;

    // GEAR_PACKET - 0x127
    uint8_t gear;
    int8_t carMovement;

    // BRAKE_MODULE2 - 0x230
    uint8_t brakeLights;

    // GAS_PEDAL - 0x245
    float gasPedal;

    // STEER_TORQUE_SENSOR - 0x260
    float steerTorqueDriver;
    float steerTorqueEPS;

    // HAZARD_LIGHTS - 0x622
    uint8_t hazardLights;

    // SEATS_DOORS - 0x620
    uint8_t doorOpenFL;
    uint8_t doorOpenFR;
    uint8_t doorOpenRR;
    uint8_t doorOpenRL;
    uint8_t seatbeltDriverUnlatched;

    // Message reception tracking
    uint16_t receivedMask;

} VehicleData_t;

VehicleData_t vehicle = {0};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void CAN_ProcessMessage(const CAN_Message_t *msg);
void UART_PrintVehicleData(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // Declare the CAN filter
  CAN_FilterTypeDef canFilter = {0};

  // Configure filter
  canFilter.FilterBank = 0;
  canFilter.FilterMode = CAN_FILTERMODE_IDMASK;
  canFilter.FilterScale = CAN_FILTERSCALE_32BIT;

  canFilter.FilterIdHigh = 0x0000;
  canFilter.FilterIdLow = 0x0000;
  canFilter.FilterMaskIdHigh = 0x0000;
  canFilter.FilterMaskIdLow = 0x0000;

  canFilter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  canFilter.FilterActivation = ENABLE;

  // Initialize CAN
  HAL_CAN_ConfigFilter(&hcan1, &canFilter);
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification( &hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  // Timing variable
  uint32_t lastTransmit = 0;

  while (1)
  {
      /* USER CODE END WHILE */

      /* USER CODE BEGIN 3 */

	  // Run if there is a new message to parse
      if (canTail != canHead)
      {
          // Copy the current can message to a buffer
    	  CAN_Message_t msg = canBuffer[canTail];
    	  // Increment the most recent message counter
          canTail = (canTail + 1) % CAN_BUFFER_SIZE;
          // Process the message
          CAN_ProcessMessage(&msg);
      }
      // Run if period of time has elapsed since last message was sent to PC
      if ((uint32_t)(HAL_GetTick() - lastTransmit) >= TRANSMIT_PERIOD_MS)
      {
    	  // Update timing variable
          lastTransmit = HAL_GetTick();
          // Send current data to PC
          UART_PrintVehicleData();
      }
  }


  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure the main internal regulator output voltage 
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 4;
  hcan1.Init.Mode = CAN_MODE_SILENT;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 921600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

}

/* USER CODE BEGIN 4 */
// Function for parsing CAN message into vehicle data struct
void CAN_ProcessMessage(const CAN_Message_t *msg)
{
    // Only accept standard CAN data frames
    if (msg->header.IDE != CAN_ID_STD ||
        msg->header.RTR != CAN_RTR_DATA ||
        msg->header.DLC > 8)
    {
        return;
    }

    // Allow shorter brake and gas pedal messages
    if (msg->header.DLC != 8 &&
        msg->header.StdId != TOYOTA_PRIUS_2010_PT_BRAKE_MODULE2_FRAME_ID &&
        msg->header.StdId != TOYOTA_PRIUS_2010_PT_GAS_PEDAL_FRAME_ID)
    {
        return;
    }
    // Run the different parsing functions based on the current msg's ID
    switch (msg->header.StdId)
    {
        // =========================================
        // POWERTRAIN - 0x1C4
        // =========================================
        case TOYOTA_PRIUS_2010_PT_POWERTRAIN_FRAME_ID:
        {
            struct toyota_prius_2010_pt_powertrain_t m;

            if (toyota_prius_2010_pt_powertrain_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.engineRPM =
                    (uint16_t)
                    toyota_prius_2010_pt_powertrain_engine_rpm_decode(
                        m.engine_rpm);

                vehicle.receivedMask |= RX_POWERTRAIN;
            }

            break;
        }

        // =========================================
        // SPEED - 0x0B4
        // =========================================
        case TOYOTA_PRIUS_2010_PT_SPEED_FRAME_ID:
        {
            struct toyota_prius_2010_pt_speed_t m;

            if (toyota_prius_2010_pt_speed_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.vehicleSpeed =
                    toyota_prius_2010_pt_speed_speed_decode(
                        m.speed);

                vehicle.receivedMask |= RX_SPEED;
            }

            break;
        }

        // =========================================
        // WHEEL_SPEEDS - 0x0AA
        // =========================================
        case TOYOTA_PRIUS_2010_PT_WHEEL_SPEEDS_FRAME_ID:
        {
            struct toyota_prius_2010_pt_wheel_speeds_t m;

            if (toyota_prius_2010_pt_wheel_speeds_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.wheelSpeedFR =
                    toyota_prius_2010_pt_wheel_speeds_wheel_speed_fr_decode(
                        m.wheel_speed_fr)
                    + LEXUS_WHEEL_SPEED_CORRECTION;

                vehicle.wheelSpeedFL =
                    toyota_prius_2010_pt_wheel_speeds_wheel_speed_fl_decode(
                        m.wheel_speed_fl)
                    + LEXUS_WHEEL_SPEED_CORRECTION;

                vehicle.wheelSpeedRR =
                    toyota_prius_2010_pt_wheel_speeds_wheel_speed_rr_decode(
                        m.wheel_speed_rr)
                    + LEXUS_WHEEL_SPEED_CORRECTION;

                vehicle.wheelSpeedRL =
                    toyota_prius_2010_pt_wheel_speeds_wheel_speed_rl_decode(
                        m.wheel_speed_rl)
                    + LEXUS_WHEEL_SPEED_CORRECTION;

                vehicle.receivedMask |= RX_WHEEL_SPEEDS;
            }

            break;
        }

        // =========================================
        // KINEMATICS - 0x024
        // =========================================
        case TOYOTA_PRIUS_2010_PT_KINEMATICS_FRAME_ID:
        {
            struct toyota_prius_2010_pt_kinematics_t m;

            if (toyota_prius_2010_pt_kinematics_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.steeringTorque =
                    toyota_prius_2010_pt_kinematics_steering_torque_decode(
                        m.steering_torque);

                vehicle.accelY =
                    toyota_prius_2010_pt_kinematics_accel_y_decode(
                        m.accel_y);

                vehicle.receivedMask |= RX_KINEMATICS;
            }

            break;
        }

        // =========================================
        // STEER_ANGLE_SENSOR - 0x025
        // =========================================
        case TOYOTA_PRIUS_2010_PT_STEER_ANGLE_SENSOR_FRAME_ID:
        {
            struct toyota_prius_2010_pt_steer_angle_sensor_t m;

            if (toyota_prius_2010_pt_steer_angle_sensor_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.steerAngle =
                    toyota_prius_2010_pt_steer_angle_sensor_steer_angle_decode(
                        m.steer_angle);

                vehicle.receivedMask |= RX_STEER_ANGLE;
            }

            break;
        }

        // =========================================
        // GEAR_PACKET - 0x127
        // =========================================
        case TOYOTA_PRIUS_2010_PT_GEAR_PACKET_FRAME_ID:
        {
            struct toyota_prius_2010_pt_gear_packet_t m;

            if (toyota_prius_2010_pt_gear_packet_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.gear = m.gear;
                vehicle.carMovement = m.car_movement;

                vehicle.receivedMask |= RX_GEAR;
            }

            break;
        }

        // =========================================
        // BRAKE_MODULE2 - 0x230
        // Lexus DLC: 7 bytes
        // =========================================
        case TOYOTA_PRIUS_2010_PT_BRAKE_MODULE2_FRAME_ID:
        {
            struct toyota_prius_2010_pt_brake_module2_t m;

            if (msg->header.DLC == 7)
            {
                uint8_t data[8] = {0};

                memcpy(data, msg->data, msg->header.DLC);

                if (toyota_prius_2010_pt_brake_module2_unpack(
                        &m, data, sizeof(data)) == 0)
                {
                    vehicle.brakeLights = m.brake_lights;

                    vehicle.receivedMask |= RX_BRAKE;
                }
            }

            break;
        }

        // =========================================
        // GAS_PEDAL - 0x245
        // Lexus DLC: 5 bytes
        // =========================================
        case TOYOTA_PRIUS_2010_PT_GAS_PEDAL_FRAME_ID:
        {
            struct toyota_prius_2010_pt_gas_pedal_t m;

            if (msg->header.DLC == 5)
            {
                uint8_t data[8] = {0};

                memcpy(data, msg->data, msg->header.DLC);

                if (toyota_prius_2010_pt_gas_pedal_unpack(
                        &m, data, sizeof(data)) == 0)
                {
                    vehicle.gasPedal =
                        100.0f *
                        toyota_prius_2010_pt_gas_pedal_gas_pedal_decode(
                            m.gas_pedal);

                    vehicle.receivedMask |= RX_GAS_PEDAL;
                }
            }

            break;
        }

        // =========================================
        // STEER_TORQUE_SENSOR - 0x260
        // =========================================
        case TOYOTA_PRIUS_2010_PT_STEER_TORQUE_SENSOR_FRAME_ID:
        {
            struct toyota_prius_2010_pt_steer_torque_sensor_t m;

            if (toyota_prius_2010_pt_steer_torque_sensor_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.steerTorqueDriver =
                    toyota_prius_2010_pt_steer_torque_sensor_steer_torque_driver_decode(
                        m.steer_torque_driver);

                vehicle.steerTorqueEPS =
                    toyota_prius_2010_pt_steer_torque_sensor_steer_torque_eps_decode(
                        m.steer_torque_eps);

                vehicle.receivedMask |= RX_STEER_TORQUE;
            }

            break;
        }

        // =========================================
        // HAZARD_LIGHTS - 0x622
        // =========================================
        case LEXUS_HAZARD_FRAME_ID:
        {
            if (msg->header.DLC == 8)
            {
                vehicle.hazardLights =
                    (msg->data[4] >> 1) & 0x01U;

                vehicle.receivedMask |= RX_HAZARD_LIGHTS;
            }

            break;
        }

        // =========================================
        // SEATS_DOORS - 0x620
        // =========================================
        case TOYOTA_PRIUS_2010_PT_SEATS_DOORS_FRAME_ID:
        {
            struct toyota_prius_2010_pt_seats_doors_t m;

            if (toyota_prius_2010_pt_seats_doors_unpack(
                    &m, msg->data, msg->header.DLC) == 0)
            {
                vehicle.doorOpenFL = m.door_open_fl;
                vehicle.doorOpenFR = m.door_open_fr;
                vehicle.doorOpenRR = m.door_open_rr;
                vehicle.doorOpenRL = m.door_open_rl;

                vehicle.seatbeltDriverUnlatched =
                    m.seatbelt_driver_unlatched;

                vehicle.receivedMask |= RX_SEATS_DOORS;
            }

            break;
        }

        // =========================================
        // Unrecognized CAN messages
        // =========================================
        default:
        {
            break;
        }
    }
}

// Function for printing parsed CAN data
void UART_PrintVehicleData(void)
{
    const char *gearString;

    //switch statement for parsing vehicle gear
    switch (vehicle.gear)
    {
        case 0:
            gearString = "Park (P)";
            break;

        case 1:
            gearString = "Reverse (R)";
            break;

        case 2:
            gearString = "Neutral (N)";
            break;

        case 3:
            gearString = "Drive (D)";
            break;

        default:
            gearString = "UNKNOWN";
            break;
    }

    //Create message with current vehicle data
    int len = snprintf(
        txMsg,
        sizeof(txMsg),

        "\r\n"
        "========== VEHICLE DATA ==========\r\n"

        "Engine RPM: %u rpm\r\n"
        "Vehicle Speed: %.2f mph\r\n"

        "Wheel Speed FL: %.2f mph\r\n"
        "Wheel Speed FR: %.2f mph\r\n"
        "Wheel Speed RL: %.2f mph\r\n"
        "Wheel Speed RR: %.2f mph\r\n"

        "Kinematic Torque: %.2f (Units Not Known)\r\n"
        "Lateral Acceleration: %.2f (Units Not Known)\r\n"

        "Steering Angle: %.2f deg\r\n"

        "Gear: %s\r\n"
        "Car Movement: %d counts\r\n"

        "Brake Lights: %s\r\n"
        "Gas Pedal: %.1f%%\r\n"

        "Driver Torque: %.2f (Units Not Known)\r\n"
        "EPS Torque: %.2f (Units Not Known)\r\n"

        "Hazard Lights: %s\r\n"

        "Door FL: %s\r\n"
        "Door FR: %s\r\n"
        "Door RL: %s\r\n"
        "Door RR: %s\r\n"
        "Driver Seatbelt: %s\r\n"

        "CAN Received: %lu\r\n"
        "CAN Dropped: %lu\r\n"
        "Received Mask: 0x%04X\r\n"

        "==================================\r\n",

        (unsigned int)vehicle.engineRPM,
        vehicle.vehicleSpeed,

        vehicle.wheelSpeedFL,
        vehicle.wheelSpeedFR,
        vehicle.wheelSpeedRL,
        vehicle.wheelSpeedRR,

        vehicle.steeringTorque,
        vehicle.accelY,

        vehicle.steerAngle,

        (vehicle.receivedMask & RX_GEAR)
            ? gearString : "UNKNOWN",

        (int)vehicle.carMovement,

        !(vehicle.receivedMask & RX_BRAKE)
            ? "UNKNOWN"
            : (vehicle.brakeLights ? "ON" : "OFF"),

        vehicle.gasPedal,

        vehicle.steerTorqueDriver,
        vehicle.steerTorqueEPS,

        !(vehicle.receivedMask & RX_HAZARD_LIGHTS)
            ? "UNKNOWN"
            : (vehicle.hazardLights ? "ON" : "OFF"),

        !(vehicle.receivedMask & RX_SEATS_DOORS)
            ? "UNKNOWN"
            : (vehicle.doorOpenFL ? "OPEN" : "CLOSED"),

        !(vehicle.receivedMask & RX_SEATS_DOORS)
            ? "UNKNOWN"
            : (vehicle.doorOpenFR ? "OPEN" : "CLOSED"),

        !(vehicle.receivedMask & RX_SEATS_DOORS)
            ? "UNKNOWN"
            : (vehicle.doorOpenRL ? "OPEN" : "CLOSED"),

        !(vehicle.receivedMask & RX_SEATS_DOORS)
            ? "UNKNOWN"
            : (vehicle.doorOpenRR ? "OPEN" : "CLOSED"),

        !(vehicle.receivedMask & RX_SEATS_DOORS)
            ? "UNKNOWN"
            : (vehicle.seatbeltDriverUnlatched
                ? "UNBUCKLED" : "BUCKLED"),

        (unsigned long)canReceived,
        (unsigned long)canDropped,
        (unsigned int)vehicle.receivedMask
    );

    // Only print as many characters as are in the txMsg buffer
    if (len > 0)
    {
        if (len >= (int)sizeof(txMsg))
        {
            len = (int)sizeof(txMsg) - 1;
        }

        HAL_UART_Transmit(
            &huart2,
            (uint8_t *)txMsg,
            len,
            100);
    }
}

// Callback function called when a CAN message is received
void HAL_CAN_RxFifo0MsgPendingCallback(
    CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1)
        return;
    // Loop through all messages in the HAL CAN buffer
    while (HAL_CAN_GetRxFifoFillLevel(
               hcan, CAN_RX_FIFO0) > 0)
    {
        CAN_Message_t msg;

        // Fill msg with received CAN message
        if (HAL_CAN_GetRxMessage(
                hcan,
                CAN_RX_FIFO0,
                &msg.header,
                msg.data) != HAL_OK)
        {
            return;
        }

        // Timestamp message
        msg.timestamp = HAL_GetTick();

        canReceived++;

        // Increment most recent received message
        uint16_t nextHead =
            (canHead + 1) % CAN_BUFFER_SIZE;

        if (nextHead != canTail)
        {
        	//Add message to buffer
            canBuffer[canHead] = msg;
            //increment most recent received message
            canHead = nextHead;
        }
        else
        {
            canDropped++;
        }
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
    __disable_irq();

    while (1)
    {
    }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
