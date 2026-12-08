/* USER CODE BEGIN Header */
/**
  * @file main.c
  * @brief DreamHalo DS3231 RTC Diagnostic
  * @date December 8, 2026
  */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PD */

#define DS3231_ADDR       (0x68U << 1)
#define RTC_TIME_REG      0x00U
#define RTC_CONTROL_REG   0x0EU
#define RTC_STATUS_REG    0x0FU
#define RTC_TEMP_REG      0x11U

/* Set to 0 after initial programming */
#define SET_RTC_ON_BOOT   1

/* Initial date and time */

#define INITIAL_HOUR      13
#define INITIAL_MINUTE    25
#define INITIAL_SECOND    0

#define INITIAL_WEEKDAY   2
#define INITIAL_DATE      8
#define INITIAL_MONTH     12
#define INITIAL_YEAR      26

/* USER CODE END PD */

/* Peripheral handles */

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;

UART_HandleTypeDef huart2;

/* Function prototypes */

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);

/* USER CODE BEGIN 0 */

/* ========================================
   UART PRINT FUNCTION
   ======================================== */

static void UART_Print(const char *msg)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)msg,
        strlen(msg),
        100
    );
}

/* ========================================
   BCD CONVERSION FUNCTIONS
   ======================================== */

static uint8_t BCD_To_Dec(uint8_t value)
{
    return ((value >> 4) * 10U) +
           (value & 0x0FU);
}

static uint8_t Dec_To_BCD(uint8_t value)
{
    return ((value / 10U) << 4) |
           (value % 10U);
}

/* ========================================
   I2C BUS SCANNER
   ======================================== */

static void I2C_Scan(void)
{
    char msg[80];

    uint8_t found = 0;

    UART_Print("\r\nScanning I2C bus...\r\n");

    for (uint8_t addr = 0x08;
         addr <= 0x77;
         addr++)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c1,
                addr << 1,
                2,
                10) == HAL_OK)
        {
            snprintf(
                msg,
                sizeof(msg),
                "Device found: 0x%02X\r\n",
                addr
            );

            UART_Print(msg);

            if (addr == 0x68)
            {
                UART_Print("  -> DS3231 RTC\r\n");
            }
            else if (addr == 0x29)
            {
                UART_Print("  -> Possible VL53L1X\r\n");
            }
            else if (addr >= 0x50 &&
                     addr <= 0x57)
            {
                UART_Print("  -> Possible EEPROM\r\n");
            }

            found++;
        }
    }

    snprintf(
        msg,
        sizeof(msg),
        "Total I2C devices: %u\r\n",
        found
    );

    UART_Print(msg);

    if (found == 0)
    {
        UART_Print(
            "[FAIL] No I2C devices found\r\n"
        );
    }
}

/* ========================================
   RTC DEVICE DETECTION
   ======================================== */

static HAL_StatusTypeDef RTC_Detect(void)
{
    return HAL_I2C_IsDeviceReady(
        &hi2c1,
        DS3231_ADDR,
        3,
        100
    );
}

/* ========================================
   RTC OSCILLATOR CONFIGURATION
   ======================================== */

static HAL_StatusTypeDef RTC_EnableOscillator(void)
{
    uint8_t control;

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        RTC_CONTROL_REG,
        I2C_MEMADD_SIZE_8BIT,
        &control,
        1,
        100
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /* Clear EOSC bit */

    control &= 0x7FU;

    return HAL_I2C_Mem_Write(
        &hi2c1,
        DS3231_ADDR,
        RTC_CONTROL_REG,
        I2C_MEMADD_SIZE_8BIT,
        &control,
        1,
        100
    );
}

/* ========================================
   RTC STATUS CHECK
   ======================================== */

static HAL_StatusTypeDef RTC_CheckStatus(void)
{
    uint8_t statusReg;

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        RTC_STATUS_REG,
        I2C_MEMADD_SIZE_8BIT,
        &statusReg,
        1,
        100
    );

    if (status != HAL_OK)
    {
        UART_Print(
            "[FAIL] RTC status register read\r\n"
        );

        return status;
    }

    /* Check oscillator stop flag */

    if (statusReg & 0x80U)
    {
        UART_Print(
            "[WARNING] Oscillator stop flag set\r\n"
        );

        UART_Print(
            "RTC time may be invalid\r\n"
        );
    }
    else
    {
        UART_Print(
            "[PASS] Oscillator stop flag clear\r\n"
        );
    }

    return HAL_OK;
}

/* ========================================
   CLEAR OSCILLATOR STOP FLAG
   ======================================== */

static HAL_StatusTypeDef RTC_ClearOSF(void)
{
    uint8_t statusReg;

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        RTC_STATUS_REG,
        I2C_MEMADD_SIZE_8BIT,
        &statusReg,
        1,
        100
    );

    if (status != HAL_OK)
    {
        return status;
    }

    statusReg &= 0x7FU;

    return HAL_I2C_Mem_Write(
        &hi2c1,
        DS3231_ADDR,
        RTC_STATUS_REG,
        I2C_MEMADD_SIZE_8BIT,
        &statusReg,
        1,
        100
    );
}

/* ========================================
   SET RTC DATE AND TIME
   ======================================== */

static HAL_StatusTypeDef RTC_SetTime(
    uint8_t hour,
    uint8_t minute,
    uint8_t second,
    uint8_t weekday,
    uint8_t date,
    uint8_t month,
    uint8_t year)
{
    uint8_t data[7];

    data[0] = Dec_To_BCD(second);
    data[1] = Dec_To_BCD(minute);

    /* 24-hour mode */

    data[2] = Dec_To_BCD(hour);

    data[3] = Dec_To_BCD(weekday);
    data[4] = Dec_To_BCD(date);
    data[5] = Dec_To_BCD(month);
    data[6] = Dec_To_BCD(year);

    return HAL_I2C_Mem_Write(
        &hi2c1,
        DS3231_ADDR,
        RTC_TIME_REG,
        I2C_MEMADD_SIZE_8BIT,
        data,
        7,
        100
    );
}

/* ========================================
   READ RTC DATE AND TIME
   ======================================== */

static HAL_StatusTypeDef RTC_ReadTime(void)
{
    uint8_t data[7];

    char msg[120];

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        RTC_TIME_REG,
        I2C_MEMADD_SIZE_8BIT,
        data,
        7,
        100
    );

    if (status != HAL_OK)
    {
        UART_Print("[FAIL] RTC time read\r\n");

        return status;
    }

    uint8_t second =
        BCD_To_Dec(data[0] & 0x7FU);

    uint8_t minute =
        BCD_To_Dec(data[1] & 0x7FU);

    uint8_t hour;

    /* Handle 12-hour or 24-hour mode */

    if (data[2] & 0x40U)
    {
        hour = BCD_To_Dec(data[2] & 0x1FU);

        hour = (hour % 12U) +
               ((data[2] & 0x20U) ? 12U : 0U);
    }
    else
    {
        hour = BCD_To_Dec(data[2] & 0x3FU);
    }

    uint8_t date =
        BCD_To_Dec(data[4] & 0x3FU);

    uint8_t month =
        BCD_To_Dec(data[5] & 0x1FU);

    uint8_t year =
        BCD_To_Dec(data[6]);

    /* Convert to 12-hour display */

    uint8_t displayHour = hour % 12U;

    if (displayHour == 0)
    {
        displayHour = 12;
    }

    const char *period =
        (hour >= 12U) ? "PM" : "AM";

    snprintf(
        msg,
        sizeof(msg),
        "RTC: %02u/%02u/20%02u | "
        "%02u:%02u:%02u | "
        "%02u:%02u:%02u %s\r\n",
        month,
        date,
        year,
        hour,
        minute,
        second,
        displayHour,
        minute,
        second,
        period
    );

    UART_Print(msg);

    return HAL_OK;
}

/* ========================================
   READ DS3231 INTERNAL TEMPERATURE
   ======================================== */

static HAL_StatusTypeDef RTC_ReadTemperature(void)
{
    uint8_t data[2];

    char msg[80];

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        RTC_TEMP_REG,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        100
    );

    if (status != HAL_OK)
    {
        UART_Print(
            "[FAIL] RTC temperature read\r\n"
        );

        return status;
    }

    /* Temperature resolution: 0.25 C */

    int16_t tempQuarter =
        ((int16_t)(int8_t)data[0] * 4) +
        (data[1] >> 6);

    int16_t magnitude =
        (tempQuarter < 0) ?
        -tempQuarter : tempQuarter;

    snprintf(
        msg,
        sizeof(msg),
        "RTC internal temperature: %s%d.%02d C\r\n",
        (tempQuarter < 0) ? "-" : "",
        magnitude / 4,
        (magnitude % 4) * 25
    );

    UART_Print(msg);

    return HAL_OK;
}

/* USER CODE END 0 */

/* ========================================
   MAIN PROGRAM
   ======================================== */

int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();

    MX_I2C1_Init();

    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */

    HAL_Delay(1000);

    UART_Print("\r\n");
    UART_Print("================================\r\n");
    UART_Print("DreamHalo RTC Diagnostic\r\n");
    UART_Print("================================\r\n");

    UART_Print("MCU: STM32L476RG\r\n");
    UART_Print("RTC: DS3231\r\n");
    UART_Print("I2C address: 0x68\r\n");
    UART_Print("SDA: PB9 / D14\r\n");
    UART_Print("SCL: PB8 / D15\r\n");
    UART_Print("UART: 115200 baud\r\n");

    UART_Print("WS2812B bypassed\r\n");
    UART_Print("TIM1 bypassed\r\n");
    UART_Print("DMA bypassed\r\n");
    UART_Print("ToF bypassed\r\n");

    /* Scan I2C bus */

    I2C_Scan();

    /* Detect RTC */

    while (RTC_Detect() != HAL_OK)
    {
        UART_Print(
            "\r\n[FAIL] DS3231 not detected\r\n"
        );

        UART_Print("Check VCC and GND\r\n");
        UART_Print("Check SDA -> PB9\r\n");
        UART_Print("Check SCL -> PB8\r\n");

        HAL_Delay(3000);

        I2C_Scan();
    }

    UART_Print(
        "[PASS] DS3231 detected\r\n"
    );

    /* Check oscillator status */

    RTC_CheckStatus();

    /* Enable oscillator */

    if (RTC_EnableOscillator() == HAL_OK)
    {
        UART_Print(
            "[PASS] Oscillator enabled\r\n"
        );
    }
    else
    {
        UART_Print(
            "[FAIL] Oscillator configuration\r\n"
        );
    }

#if SET_RTC_ON_BOOT

    UART_Print("\r\nSetting RTC...\r\n");

    UART_Print(
        "Date: December 8, 2026\r\n"
    );

    UART_Print(
        "Time: 1:25:00 PM\r\n"
    );

    if (RTC_SetTime(
            INITIAL_HOUR,
            INITIAL_MINUTE,
            INITIAL_SECOND,
            INITIAL_WEEKDAY,
            INITIAL_DATE,
            INITIAL_MONTH,
            INITIAL_YEAR) == HAL_OK)
    {
        UART_Print(
            "[PASS] RTC time set\r\n"
        );

        if (RTC_ClearOSF() == HAL_OK)
        {
            UART_Print(
                "[PASS] Oscillator stop flag cleared\r\n"
            );
        }
        else
        {
            UART_Print(
                "[FAIL] Could not clear oscillator stop flag\r\n"
            );
        }
    }
    else
    {
        UART_Print(
            "[FAIL] RTC time set\r\n"
        );
    }

#else

    UART_Print(
        "Preserving existing RTC time\r\n"
    );

#endif

    UART_Print("\r\n");

    RTC_CheckStatus();

    RTC_ReadTemperature();

    UART_Print("\r\n");
    UART_Print("Starting live RTC readings...\r\n");
    UART_Print("================================\r\n");

    uint32_t readingCount = 0;

    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */

    while (1)
    {
        RTC_ReadTime();

        readingCount++;

        /* Display temperature every 10 readings */

        if (readingCount >= 10)
        {
            RTC_ReadTemperature();

            readingCount = 0;
        }

        HAL_Delay(1000);

        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
    }

    /* USER CODE END 3 */
}

/* ========================================
   SYSTEM CLOCK CONFIGURATION
   ======================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};

    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    if (HAL_PWREx_ControlVoltageScaling(
        PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSI;

    RCC_OscInitStruct.HSIState =
        RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState =
        RCC_PLL_ON;

    RCC_OscInitStruct.PLL.PLLSource =
        RCC_PLLSOURCE_HSI;

    RCC_OscInitStruct.PLL.PLLM = 1;

    RCC_OscInitStruct.PLL.PLLN = 10;

    RCC_OscInitStruct.PLL.PLLP =
        RCC_PLLP_DIV7;

    RCC_OscInitStruct.PLL.PLLQ =
        RCC_PLLQ_DIV2;

    RCC_OscInitStruct.PLL.PLLR =
        RCC_PLLR_DIV2;

    if (HAL_RCC_OscConfig(
        &RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider =
        RCC_SYSCLK_DIV1;

    RCC_ClkInitStruct.APB1CLKDivider =
        RCC_HCLK_DIV1;

    RCC_ClkInitStruct.APB2CLKDivider =
        RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
        &RCC_ClkInitStruct,
        FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ========================================
   I2C1 INITIALIZATION
   ======================================== */

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;

    hi2c1.Init.Timing = 0x10D19CE4;

    hi2c1.Init.OwnAddress1 = 0;

    hi2c1.Init.AddressingMode =
        I2C_ADDRESSINGMODE_7BIT;

    hi2c1.Init.DualAddressMode =
        I2C_DUALADDRESS_DISABLE;

    hi2c1.Init.OwnAddress2 = 0;

    hi2c1.Init.OwnAddress2Masks =
        I2C_OA2_NOMASK;

    hi2c1.Init.GeneralCallMode =
        I2C_GENERALCALL_DISABLE;

    hi2c1.Init.NoStretchMode =
        I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigAnalogFilter(
            &hi2c1,
            I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigDigitalFilter(
            &hi2c1,
            0) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ========================================
   USART2 INITIALIZATION
   ======================================== */

static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;

    huart2.Init.BaudRate = 115200;

    huart2.Init.WordLength =
        UART_WORDLENGTH_8B;

    huart2.Init.StopBits =
        UART_STOPBITS_1;

    huart2.Init.Parity =
        UART_PARITY_NONE;

    huart2.Init.Mode =
        UART_MODE_TX_RX;

    huart2.Init.HwFlowCtl =
        UART_HWCONTROL_NONE;

    huart2.Init.OverSampling =
        UART_OVERSAMPLING_16;

    huart2.Init.OneBitSampling =
        UART_ONE_BIT_SAMPLE_DISABLE;

    huart2.AdvancedInit.AdvFeatureInit =
        UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ========================================
   GPIO INITIALIZATION
   ======================================== */

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    __HAL_RCC_GPIOH_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
}

/* ========================================
   ERROR HANDLER
   ======================================== */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT

void assert_failed(
    uint8_t *file,
    uint32_t line)
{
    (void)file;
    (void)line;
}

#endif
