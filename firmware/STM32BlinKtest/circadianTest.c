/* DreamHalo - Circadian Lighting Controller v1.0 */

#include "main.h"
#include <stdio.h>
#include <string.h>

/* ========================================
   CONFIGURATION
   ======================================== */

#define DS3231_ADDR (0x68U << 1)

#define DEMO_MODE 1
#define SET_RTC_ON_BOOT 0

/* Normal operating schedule */

#define DREAM_START_HOUR 22U
#define SUNRISE_START_HOUR 6U
#define SUNRISE_DURATION_MIN 30U

/* Accelerated demonstration */

#define DEMO_DREAM_DURATION 15U
#define DEMO_SUNRISE_DURATION 30U
#define DEMO_TOTAL_DURATION 60U

/* Brightness percentages */

#define DREAM_BRIGHTNESS 10U
#define DAY_BRIGHTNESS 100U

/* ========================================
   PERIPHERAL HANDLES
   ======================================== */

I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* Retained for existing generated code */

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;

/* ========================================
   FUNCTION PROTOTYPES
   ======================================== */

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);

/* ========================================
   LIGHTING STATE MACHINE
   ======================================== */

typedef enum
{
    MODE_DREAM,
    MODE_SUNRISE,
    MODE_GESTURE

} DreamHaloMode;

typedef struct
{
    DreamHaloMode mode;

    uint8_t brightness;

    uint8_t red;
    uint8_t green;
    uint8_t blue;

    uint8_t progress;

} LightingState;

static LightingState lighting;

static uint32_t demoStartTick;

/* ========================================
   UART COMMUNICATION
   ======================================== */

static void UART_Print(const char *s)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)s,
        (uint16_t)strlen(s),
        100
    );
}

/* ========================================
   BCD CONVERSION
   ======================================== */

static uint8_t BCD_To_Dec(uint8_t v)
{
    return (v >> 4) * 10U + (v & 15U);
}

/* ========================================
   RTC REGISTER COMMUNICATION
   ======================================== */

static HAL_StatusTypeDef RTC_Read(
    uint8_t reg,
    uint8_t *data,
    uint16_t len)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        len,
        100
    );
}

static HAL_StatusTypeDef RTC_Write(
    uint8_t reg,
    uint8_t *data,
    uint16_t len)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        DS3231_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        len,
        100
    );
}

/* ========================================
   I2C DEVICE SCAN
   ======================================== */

static void I2C_Scan(void)
{
    char msg[48];

    UART_Print("Scanning I2C bus...\r\n");

    for (uint8_t a = 8; a <= 0x77; ++a)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c1,
                a << 1,
                2,
                10) == HAL_OK)
        {
            snprintf(
                msg,
                sizeof(msg),
                "Device found: 0x%02X\r\n",
                (unsigned)a
            );

            UART_Print(msg);
        }
    }
}

/* ========================================
   DS3231 INITIALIZATION
   ======================================== */

static void RTC_Init(void)
{
    uint8_t control;

    if (RTC_Read(0x0E, &control, 1) == HAL_OK)
    {
        control &= 0x7F;

        if (RTC_Write(
                0x0E,
                &control,
                1) != HAL_OK)
        {
            UART_Print(
                "[FAIL] Oscillator configuration\r\n"
            );
        }
    }

#if SET_RTC_ON_BOOT

    uint8_t status;

    /* December 8, 2026, 13:25:00 */

    uint8_t time[7] =
    {
        0x00,
        0x25,
        0x13,
        0x02,
        0x08,
        0x12,
        0x26
    };

    if (RTC_Write(0, time, 7) == HAL_OK)
    {
        UART_Print("[PASS] RTC time set\r\n");

        if (RTC_Read(
                0x0F,
                &status,
                1) == HAL_OK)
        {
            status &= 0x7F;

            if (RTC_Write(
                    0x0F,
                    &status,
                    1) != HAL_OK)
            {
                UART_Print(
                    "[FAIL] OSF clear\r\n"
                );
            }
        }
    }
    else
    {
        UART_Print("[FAIL] RTC time set\r\n");
    }

#else

    UART_Print(
        "Preserving existing RTC time\r\n"
    );

#endif
}

/* ========================================
   READ RTC CLOCK
   ======================================== */

static int RTC_GetClock(uint32_t *seconds)
{
    uint8_t d[7];
    uint8_t status;

    char msg[100];

    if (RTC_Read(0, d, 7) != HAL_OK ||
        RTC_Read(0x0F, &status, 1) != HAL_OK)
    {
        UART_Print("[FAIL] RTC read\r\n");

        return 0;
    }

    unsigned s = BCD_To_Dec(d[0] & 0x7F);

    unsigned m = BCD_To_Dec(d[1] & 0x7F);

    unsigned h;

    /* Handle both 12-hour and 24-hour formats */

    if (d[2] & 0x40)
    {
        h = BCD_To_Dec(d[2] & 0x1F) % 12U;

        if (d[2] & 0x20)
        {
            h += 12U;
        }
    }
    else
    {
        h = BCD_To_Dec(d[2] & 0x3F);
    }

    snprintf(
        msg,
        sizeof(msg),
        "RTC: %02u/%02u/20%02u | %02u:%02u:%02u\r\n",
        (unsigned)BCD_To_Dec(d[5] & 0x1F),
        (unsigned)BCD_To_Dec(d[4] & 0x3F),
        (unsigned)BCD_To_Dec(d[6]),
        h,
        m,
        s
    );

    UART_Print(msg);

    /* Verify oscillator and time validity */

    if ((status & 0x80) ||
        h > 23 ||
        m > 59 ||
        s > 59)
    {
        UART_Print(
            "[WARNING] RTC time invalid\r\n"
        );

        return 0;
    }

    /* Convert time to seconds since midnight */

    *seconds =
        h * 3600U +
        m * 60U +
        s;

    return 1;
}

/* ========================================
   LINEAR INTERPOLATION
   ======================================== */

static uint8_t Interpolate(
    uint8_t a,
    uint8_t b,
    float p)
{
    return (uint8_t)(
        a + ((float)b - a) * p
    );
}

/* ========================================
   DREAM MODE
   ======================================== */

static void SetDreamMode(void)
{
    lighting.mode = MODE_DREAM;

    lighting.brightness = DREAM_BRIGHTNESS;

    /* Dim purple lighting */

    lighting.red = 80;
    lighting.green = 0;
    lighting.blue = 180;

    lighting.progress = 0;
}

/* ========================================
   SUNRISE MODE
   ======================================== */

static void SetSunriseMode(float p)
{
    if (p < 0.0f)
    {
        p = 0.0f;
    }

    if (p > 1.0f)
    {
        p = 1.0f;
    }

    lighting.mode = MODE_SUNRISE;

    lighting.progress =
        (uint8_t)(p * 100.0f);

    /* Gradually increase brightness */

    lighting.brightness = Interpolate(
        DREAM_BRIGHTNESS,
        DAY_BRIGHTNESS,
        p
    );

    /* Transition from purple to warm amber */

    lighting.red = Interpolate(
        80,
        255,
        p
    );

    lighting.green = Interpolate(
        0,
        180,
        p
    );

    lighting.blue = Interpolate(
        180,
        80,
        p
    );
}

/* ========================================
   GESTURE MODE
   ======================================== */

static void SetGestureMode(void)
{
    lighting.mode = MODE_GESTURE;

    /* Placeholder until VL53L1X integration */

    lighting.brightness = DAY_BRIGHTNESS;

    lighting.red = 255;
    lighting.green = 180;
    lighting.blue = 80;

    lighting.progress = 100;
}

/* ========================================
   ACCELERATED DEMONSTRATION MODE
   ======================================== */

#if DEMO_MODE

static void UpdateDemoMode(void)
{
    uint32_t elapsedSeconds;

    elapsedSeconds =
        (HAL_GetTick() - demoStartTick) / 1000U;

    uint32_t t =
        elapsedSeconds % DEMO_TOTAL_DURATION;

    /* First 15 seconds: Dream Mode */

    if (t < DEMO_DREAM_DURATION)
    {
        SetDreamMode();
    }

    /* Next 30 seconds: Sunrise Mode */

    else if (
        t < DEMO_DREAM_DURATION +
        DEMO_SUNRISE_DURATION)
    {
        float progress;

        progress =
            (float)(t - DEMO_DREAM_DURATION) /
            DEMO_SUNRISE_DURATION;

        SetSunriseMode(progress);
    }

    /* Final 15 seconds: Gesture Mode */

    else
    {
        SetGestureMode();
    }
}

/* ========================================
   NORMAL RTC-BASED SCHEDULING
   ======================================== */

#else

static void UpdateNormalMode(uint32_t t)
{
    const uint32_t start =
        SUNRISE_START_HOUR * 3600U;

    const uint32_t duration =
        SUNRISE_DURATION_MIN * 60U;

    const uint32_t dreamStart =
        DREAM_START_HOUR * 3600U;

    /* Dream Mode: 22:00 - 06:00 */

    if (t >= dreamStart || t < start)
    {
        SetDreamMode();
    }

    /* Sunrise Mode: 06:00 - 06:30 */

    else if (t < start + duration)
    {
        float progress;

        progress =
            (float)(t - start) / duration;

        SetSunriseMode(progress);
    }

    /* Gesture Mode: 06:30 - 22:00 */

    else
    {
        SetGestureMode();
    }
}

#endif

/* ========================================
   UART LIGHTING DIAGNOSTICS
   ======================================== */

static void PrintLightingState(void)
{
    char msg[160];

    switch (lighting.mode)
    {
        case MODE_DREAM:

            UART_Print(
                "[DREAM MODE]\r\n"
            );

            break;

        case MODE_SUNRISE:

            UART_Print(
                "[SUNRISE MODE]\r\n"
            );

            snprintf(
                msg,
                sizeof(msg),
                "Sunrise progress: %u%%\r\n",
                (unsigned)lighting.progress
            );

            UART_Print(msg);

            break;

        case MODE_GESTURE:

            UART_Print(
                "[GESTURE MODE]\r\n"
            );

            UART_Print(
                "ToF integration pending\r\n"
            );

            break;
    }

    /* Print brightness command */

    snprintf(
        msg,
        sizeof(msg),
        "Brightness: %u%%\r\n",
        (unsigned)lighting.brightness
    );

    UART_Print(msg);

    /* Print unscaled RGB values */

    snprintf(
        msg,
        sizeof(msg),
        "Target RGB: %u, %u, %u\r\n",
        (unsigned)lighting.red,
        (unsigned)lighting.green,
        (unsigned)lighting.blue
    );

    UART_Print(msg);

    /* Apply brightness scaling */

    uint8_t outputRed =
        lighting.red *
        lighting.brightness / 100U;

    uint8_t outputGreen =
        lighting.green *
        lighting.brightness / 100U;

    uint8_t outputBlue =
        lighting.blue *
        lighting.brightness / 100U;

    snprintf(
        msg,
        sizeof(msg),
        "Output RGB: %u, %u, %u\r\n",
        (unsigned)outputRed,
        (unsigned)outputGreen,
        (unsigned)outputBlue
    );

    UART_Print(msg);

    UART_Print(
        "--------------------------------\r\n"
    );
}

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

    HAL_Delay(1000);

    UART_Print("\r\n");

    UART_Print(
        "================================\r\n"
    );

    UART_Print(
        "DreamHalo Circadian Controller\r\n"
    );

    UART_Print(
        "Firmware Version: 1.0\r\n"
    );

    UART_Print(
        "================================\r\n"
    );

    UART_Print("MCU: STM32L476RG\r\n");
    UART_Print("RTC: DS3231\r\n");
    UART_Print("I2C address: 0x68\r\n");
    UART_Print("SDA: PB9 / D14\r\n");
    UART_Print("SCL: PB8 / D15\r\n");
    UART_Print("UART: 115200 baud\r\n");

    UART_Print("WS2812B bypassed\r\n");
    UART_Print("ToF bypassed\r\n");

    UART_Print("\r\n");

    /* Detect I2C devices */

    I2C_Scan();

    /* Initialize RTC */

    if (HAL_I2C_IsDeviceReady(
            &hi2c1,
            DS3231_ADDR,
            3,
            100) == HAL_OK)
    {
        UART_Print(
            "[PASS] DS3231 detected\r\n"
        );

        RTC_Init();
    }
    else
    {
        UART_Print(
            "[FAIL] DS3231 not detected\r\n"
        );
    }

    UART_Print("\r\n");

#if DEMO_MODE

    UART_Print(
        "Accelerated demonstration enabled\r\n"
    );

    UART_Print(
        "Dream Mode: 15 seconds\r\n"
    );

    UART_Print(
        "Sunrise Mode: 30 seconds\r\n"
    );

    UART_Print(
        "Gesture Mode: 15 seconds\r\n"
    );

    UART_Print(
        "Total cycle: 60 seconds\r\n"
    );

#else

    UART_Print(
        "Normal RTC scheduling enabled\r\n"
    );

    UART_Print(
        "Dream Mode: 22:00 - 06:00\r\n"
    );

    UART_Print(
        "Sunrise Mode: 06:00 - 06:30\r\n"
    );

    UART_Print(
        "Gesture Mode: 06:30 - 22:00\r\n"
    );

#endif

    UART_Print(
        "================================\r\n"
    );

    demoStartTick = HAL_GetTick();

    /* Main application loop */

    while (1)
    {
        uint32_t seconds = 0;

        int valid = RTC_GetClock(&seconds);

#if DEMO_MODE

        (void)valid;

        UpdateDemoMode();

#else

        if (valid)
        {
            UpdateNormalMode(seconds);
        }
        else
        {
            UART_Print(
                "RTC invalid: fallback to Dream Mode\r\n"
            );

            SetDreamMode();
        }

#endif

        PrintLightingState();

        HAL_Delay(1000);
    }
}

/* ========================================
   SYSTEM CLOCK CONFIGURATION
   80 MHz
   ======================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};

    RCC_ClkInitTypeDef clk = {0};

    if (HAL_PWREx_ControlVoltageScaling(
            PWR_REGULATOR_VOLTAGE_SCALE1)
            != HAL_OK)
    {
        Error_Handler();
    }

    osc.OscillatorType =
        RCC_OSCILLATORTYPE_HSI;

    osc.HSIState = RCC_HSI_ON;

    osc.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    osc.PLL.PLLState = RCC_PLL_ON;

    osc.PLL.PLLSource =
        RCC_PLLSOURCE_HSI;

    osc.PLL.PLLM = 1;

    osc.PLL.PLLN = 10;

    osc.PLL.PLLP = RCC_PLLP_DIV7;

    osc.PLL.PLLQ = RCC_PLLQ_DIV2;

    osc.PLL.PLLR = RCC_PLLR_DIV2;

    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
    {
        Error_Handler();
    }

    clk.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    clk.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    clk.AHBCLKDivider =
        RCC_SYSCLK_DIV1;

    clk.APB1CLKDivider =
        RCC_HCLK_DIV1;

    clk.APB2CLKDivider =
        RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &clk,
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
            I2C_ANALOGFILTER_ENABLE)
            != HAL_OK)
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
