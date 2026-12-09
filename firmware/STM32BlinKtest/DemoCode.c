
/* =========================================
   DREAMHALO - Integrated Demo v3.0
   MCU: STM32L476RG
   LEDs: 60 WS2812B
   Data: PA8 / D7
   Timer: TIM1 Channel 1
   I2C: PB8 SCL, PB9 SDA

   Mode 1: Gesture Ambient
   Mode 2: Dream
   Mode 3: Sunrise
   ========================================= */

#include "main.h"
#include "VL53L1X_api.h"
#include <stdio.h>
#include <string.h>

/* LED configuration */

#define LED_COUNT           60U
#define BITS_PER_LED        24U
#define RESET_SLOTS         300U

#define PWM_PERIOD          100U
#define PWM_ZERO            32U
#define PWM_ONE             64U

#define PWM_BUFFER_SIZE \
    ((LED_COUNT * BITS_PER_LED) + RESET_SLOTS)

/* Sensor and RTC configuration */

#define TOF_ADDR            0x52U
#define RTC_ADDR            0xD0U

#define WAKE_MINUTE         (7U * 60U)
#define SUNRISE_MS          1800000UL
#define DEMO_MS             20000UL

#define MAX_LEVEL           64U

/* Peripheral handles */

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;
UART_HandleTypeDef huart2;
I2C_HandleTypeDef hi2c1;

/* Function prototypes */

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);

/* LED data structure */

typedef struct
{
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} LED_Color;

/* Global variables */

static LED_Color leds[LED_COUNT];
static uint16_t pwmData[PWM_BUFFER_SIZE];

static volatile uint8_t dmaComplete = 0;

static uint8_t tof_ok;
static uint8_t rtc_ok;

static uint8_t mode = 0;
static uint8_t level = 32;

static uint8_t demo_armed;
static uint8_t scheduled = 1;
static uint8_t fired;

static uint32_t sunrise_start;
static uint32_t sunrise_duration;
static uint32_t arm_start;

static uint16_t filtered;
static uint8_t tracking;

/* =========================================
   UART COMMUNICATION
   ========================================= */

static void UART_Print(const char *message)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)message,
        (uint16_t)strlen(message),
        100
    );
}

/* =========================================
   LED DRIVER
   ========================================= */

static void LED_SetPixel(
    uint16_t index,
    uint8_t red,
    uint8_t green,
    uint8_t blue)
{
    if (index >= LED_COUNT)
        return;

    leds[index].red = red;
    leds[index].green = green;
    leds[index].blue = blue;
}

static void LED_Clear(void)
{
    for (uint16_t i = 0; i < LED_COUNT; i++)
    {
        LED_SetPixel(i, 0, 0, 0);
    }
}

static void LED_EncodePWM(void)
{
    uint32_t index = 0;

    for (uint16_t i = 0; i < LED_COUNT; i++)
    {
        uint32_t color =
            ((uint32_t)leds[i].green << 16) |
            ((uint32_t)leds[i].red << 8) |
            ((uint32_t)leds[i].blue);

        for (int bit = 23; bit >= 0; bit--)
        {
            pwmData[index++] =
                (color & (1UL << bit))
                ? PWM_ONE
                : PWM_ZERO;
        }
    }

    for (uint16_t i = 0; i < RESET_SLOTS; i++)
    {
        pwmData[index++] = 0;
    }
}

static uint8_t LED_Show(void)
{
    LED_EncodePWM();

    dmaComplete = 0;

    __HAL_TIM_SET_COUNTER(&htim1, 0);

    __HAL_TIM_SET_COMPARE(
        &htim1,
        TIM_CHANNEL_1,
        0
    );

    if (HAL_TIM_PWM_Start_DMA(
            &htim1,
            TIM_CHANNEL_1,
            (uint32_t *)pwmData,
            PWM_BUFFER_SIZE) != HAL_OK)
    {
        UART_Print("[FAIL] PWM DMA start\r\n");
        return 0;
    }

    uint32_t startTick = HAL_GetTick();

    while (!dmaComplete)
    {
        if (HAL_GetTick() - startTick > 100U)
        {
            HAL_TIM_PWM_Stop_DMA(
                &htim1,
                TIM_CHANNEL_1
            );

            __HAL_TIM_SET_COMPARE(
                &htim1,
                TIM_CHANNEL_1,
                0
            );

            UART_Print("[FAIL] DMA timeout\r\n");

            return 0;
        }
    }

    HAL_TIM_PWM_Stop_DMA(
        &htim1,
        TIM_CHANNEL_1
    );

    __HAL_TIM_SET_COMPARE(
        &htim1,
        TIM_CHANNEL_1,
        0
    );

    HAL_Delay(1);

    return 1;
}

void HAL_TIM_PWM_PulseFinishedCallback(
    TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1 &&
        htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        dmaComplete = 1;
    }
}

/* =========================================
   I2C INITIALIZATION
   ========================================= */

static void Demo_I2C_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    hi2c1.Instance = I2C1;

    hi2c1.Init.Timing = 0x10909CECUL;

    hi2c1.Init.AddressingMode =
        I2C_ADDRESSINGMODE_7BIT;

    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.OwnAddress2 = 0;

    hi2c1.Init.DualAddressMode =
        I2C_DUALADDRESS_DISABLE;

    hi2c1.Init.GeneralCallMode =
        I2C_GENERALCALL_DISABLE;

    hi2c1.Init.NoStretchMode =
        I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }

    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF4_I2C1;

    HAL_GPIO_Init(GPIOB, &g);
}

/* =========================================
   VL53L1X INITIALIZATION
   ========================================= */

static uint8_t ToF_Init(void)
{
    uint8_t boot = 0;

    for (unsigned i = 0; i < 50; i++)
    {
        if (VL53L1X_BootState(
                TOF_ADDR, &boot) == 0 && boot)
        {
            break;
        }

        HAL_Delay(10);
    }

    if (!boot)
        return 0;

    return
        VL53L1X_SensorInit(TOF_ADDR) == 0 &&

        VL53L1X_SetDistanceMode(
            TOF_ADDR, 1) == 0 &&

        VL53L1X_SetTimingBudgetInMs(
            TOF_ADDR, 50) == 0 &&

        VL53L1X_SetInterMeasurementInMs(
            TOF_ADDR, 60) == 0 &&

        VL53L1X_StartRanging(
            TOF_ADDR) == 0;
}

/* =========================================
   GESTURE SENSING
   ========================================= */

static void Gesture_Update(void)
{
    uint8_t ready = 0;
    uint8_t status = 255;
    uint16_t mm = 0;

    if (!tof_ok)
        return;

    if (VL53L1X_CheckForDataReady(
            TOF_ADDR, &ready) || !ready)
    {
        return;
    }

    int err = VL53L1X_GetDistance(
        TOF_ADDR, &mm
    );

    err |= VL53L1X_GetRangeStatus(
        TOF_ADDR, &status
    );

    err |= VL53L1X_ClearInterrupt(
        TOF_ADDR
    );

    /* Hold last brightness outside 8-30 cm */

    if (err || status || mm < 80 || mm > 300)
    {
        tracking = 0;
        return;
    }

    /* Low-pass distance filter */

    filtered = tracking
        ? (3U * filtered + mm + 2U) / 4U
        : mm;

    tracking = 1;

    /* Nonlinear brightness mapping */

    uint32_t x = 300U - filtered;

    uint8_t target =
        4U + (MAX_LEVEL - 4U)
        * x * x / (220U * 220U);

    /* Brightness deadband */

    if (target > level + 1 ||
        level > target + 1)
    {
        level = target;
    }
}

/* =========================================
   DS3231 REAL TIME CLOCK
   ========================================= */

static uint8_t bcd(uint8_t v)
{
    return (v >> 4) * 10U + (v & 15U);
}

static uint8_t RTC_Read(uint32_t *seconds)
{
    uint8_t r[3];
    uint8_t status;

    if (HAL_I2C_Mem_Read(
            &hi2c1,
            RTC_ADDR,
            0,
            I2C_MEMADD_SIZE_8BIT,
            r,
            3,
            20) != HAL_OK)
    {
        return 0;
    }

    if (HAL_I2C_Mem_Read(
            &hi2c1,
            RTC_ADDR,
            0x0F,
            I2C_MEMADD_SIZE_8BIT,
            &status,
            1,
            20) != HAL_OK)
    {
        return 0;
    }

    /* Oscillator stop flag */

    if (status & 0x80)
        return 0;

    uint8_t h = (r[2] & 0x40)
        ? (bcd(r[2] & 0x1F) % 12U +
          ((r[2] & 0x20) ? 12U : 0U))
        : bcd(r[2] & 0x3F);

    uint8_t m = bcd(r[1] & 0x7F);
    uint8_t s = bcd(r[0] & 0x7F);

    if (h > 23 || m > 59 || s > 59)
        return 0;

    *seconds =
        h * 3600UL +
        m * 60UL +
        s;

    return 1;
}

/* =========================================
   SUNRISE MODE
   ========================================= */

static void Sunrise_Start(
    uint32_t duration,
    uint32_t elapsed)
{
    mode = 2;

    sunrise_duration = duration;

    sunrise_start = HAL_GetTick() - elapsed;

    UART_Print("SUNRISE started\r\n");
}

/* RGB interpolation */

static uint8_t mix(
    uint8_t a,
    uint8_t b,
    uint32_t p)
{
    return (uint8_t)(
        (a * (1000U - p) + b * p) / 1000U
    );
}

/* =========================================
   LIGHTING MODE STATE MACHINE
   ========================================= */

static void Render(uint32_t now)
{
    uint8_t r = 160;
    uint8_t g = 0;
    uint8_t b = 255;

    uint8_t brightness = level;

    /* MODE 0: AMBIENT */

    /* Default purple with gesture brightness */

    /* MODE 1: DREAM */

    if (mode == 1)
    {
        uint32_t phase = now % 6000U;

        uint32_t p =
            (phase < 3000U
            ? phase
            : 6000U - phase) / 3U;

        r = mix(160, 65, p);
        g = mix(0, 80, p);
        b = 255;

        brightness = (uint8_t)(
            level * (350U + 650U * p / 1000U)
            / 1000U
        );
    }

    /* MODE 2: SUNRISE */

    else if (mode == 2)
    {
        uint32_t elapsed =
            now - sunrise_start;

        uint32_t p =
            elapsed >= sunrise_duration
            ? 1000U
            : elapsed * 1000U / sunrise_duration;

        static const uint8_t colors[4][3] =
        {
            {255,   0,   0},
            {255,  75,   0},
            {255, 170,  30},
            {255, 220, 160}
        };

        uint32_t seg = p * 3U / 1000U;

        if (seg > 2)
            seg = 2;

        uint32_t f =
            p * 3U - seg * 1000U;

        r = mix(
            colors[seg][0],
            colors[seg + 1][0], f
        );

        g = mix(
            colors[seg][1],
            colors[seg + 1][1], f
        );

        b = mix(
            colors[seg][2],
            colors[seg + 1][2], f
        );

        brightness =
            2U + (MAX_LEVEL - 2U)
            * p * p / 1000000U;
    }

    /* MODE 3: OFF */

    else if (mode == 3)
    {
        brightness = 0;
    }

    /* Update all 60 LEDs */

    for (uint16_t i = 0; i < LED_COUNT; i++)
    {
        LED_SetPixel(
            i,
            r * brightness / 255U,
            g * brightness / 255U,
            b * brightness / 255U
        );
    }

    LED_Show();
}

/* =========================================
   MAIN PROGRAM
   ========================================= */

int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM1_Init();
    MX_USART2_UART_Init();

    Demo_I2C_Init();

    HAL_Delay(300);

    LED_Clear();
    LED_Show();

    tof_ok = ToF_Init();

    uint32_t sec = 0;

    rtc_ok = RTC_Read(&sec);

    UART_Print(
        "\r\n============================\r\n"
        "DREAMHALO INTEGRATED DEMO\r\n"
        "60 WS2812B LEDs\r\n"
        "============================\r\n"
    );

    UART_Print(
        tof_ok ? "ToF OK\r\n" : "ToF FAIL\r\n"
    );

    UART_Print(
        rtc_ok
        ? "RTC OK\r\n"
        : "RTC FAIL or clock not set\r\n"
    );

    UART_Print(
        "a = Ambient\r\n"
        "d = Dream\r\n"
        "s = 20-second Sunrise\r\n"
        "t = RTC-triggered demo\r\n"
        "n = Normal schedule\r\n"
        "o = Off\r\n"
    );

    uint32_t frame = 0;
    uint32_t poll = 0;
    uint32_t log = 0;
    uint32_t arm_rtc = 0;

    while (1)
    {
        uint8_t c;

        /* Serial mode selection */

        if (HAL_UART_Receive(
                &huart2, &c, 1, 1) == HAL_OK)
        {
            if (c == 'a' || c == 'd' ||
                c == 'o' || c == 's' ||
                c == 't')
            {
                scheduled = 0;
                demo_armed = 0;
            }

            if (c == 'a')
                mode = 0;

            if (c == 'd')
                mode = 1;

            if (c == 'o')
                mode = 3;

            if (c == 's')
            {
                Sunrise_Start(DEMO_MS, 0);
            }

            if (c == 'n')
            {
                scheduled = 1;
                demo_armed = 0;
                fired = 0;
            }

            if (c == 't')
            {
                if (RTC_Read(&arm_rtc))
                {
                    demo_armed = 1;
                    arm_start = HAL_GetTick();
                    mode = 1;

                    UART_Print(
                        "RTC demo armed: 5 seconds\r\n"
                    );
                }
                else
                {
                    UART_Print(
                        "RTC unavailable\r\n"
                    );
                }
            }
        }

        uint32_t now = HAL_GetTick();

        /* Gesture control in Ambient and Dream */

        if (mode < 2)
        {
            Gesture_Update();
        }

        /* RTC scheduling */

        if (now - poll >= 250U)
        {
            poll = now;

            rtc_ok = RTC_Read(&sec);

            if (rtc_ok)
            {
                if (demo_armed &&
                    (sec + 86400UL - arm_rtc)
                    % 86400UL >= 5U)
                {
                    demo_armed = 0;

                    Sunrise_Start(DEMO_MS, 0);
                }

                uint32_t elapsed =
                    (sec + 86400UL -
                    (WAKE_MINUTE * 60UL +
                    86400UL - 1800UL)
                    % 86400UL) % 86400UL;

                if (elapsed >= 1800U)
                {
                    fired = 0;
                }

                if (scheduled &&
                    !fired &&
                    elapsed < 1800U)
                {
                    fired = 1;

                    Sunrise_Start(
                        SUNRISE_MS,
                        elapsed * 1000U
                    );
                }
            }

            if (demo_armed &&
                now - arm_start > 15000U)
            {
                demo_armed = 0;

                UART_Print(
                    "RTC demo timeout\r\n"
                );
            }
        }

        /* Refresh lighting every 40 ms */

        if (now - frame >= 40U)
        {
            frame = now;

            Render(HAL_GetTick());
        }

        /* Serial diagnostic output */

        if (now - log >= 1000U)
        {
            log = now;

            char msg[100];

            snprintf(
                msg,
                sizeof(msg),
                "mode=%u distance=%u mm "
                "valid=%u brightness=%u "
                "RTC=%lu valid=%u\r\n",
                (unsigned)mode,
                (unsigned)filtered,
                (unsigned)tracking,
                (unsigned)level,
                (unsigned long)sec,
                (unsigned)rtc_ok
            );

            UART_Print(msg);
        }
    }
}

/* =========================================
   SYSTEM CLOCK: 80 MHz
   ========================================= */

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
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;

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

    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &clk,
            FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* =========================================
   TIM1 PWM INITIALIZATION
   ========================================= */

static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef clockConfig = {0};
    TIM_MasterConfigTypeDef masterConfig = {0};
    TIM_OC_InitTypeDef pwmConfig = {0};

    TIM_BreakDeadTimeConfigTypeDef
        breakConfig = {0};

    htim1.Instance = TIM1;

    htim1.Init.Prescaler = 0;

    htim1.Init.CounterMode =
        TIM_COUNTERMODE_UP;

    htim1.Init.Period = PWM_PERIOD - 1U;

    htim1.Init.ClockDivision =
        TIM_CLOCKDIVISION_DIV1;

    htim1.Init.RepetitionCounter = 0;

    htim1.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }

    clockConfig.ClockSource =
        TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(
            &htim1,
            &clockConfig) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }

    masterConfig.MasterOutputTrigger =
        TIM_TRGO_RESET;

    masterConfig.MasterOutputTrigger2 =
        TIM_TRGO2_RESET;

    masterConfig.MasterSlaveMode =
        TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim1,
            &masterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    pwmConfig.OCMode = TIM_OCMODE_PWM1;
    pwmConfig.Pulse = 0;

    pwmConfig.OCPolarity =
        TIM_OCPOLARITY_HIGH;

    pwmConfig.OCNPolarity =
        TIM_OCNPOLARITY_HIGH;

    pwmConfig.OCFastMode =
        TIM_OCFAST_DISABLE;

    pwmConfig.OCIdleState =
        TIM_OCIDLESTATE_RESET;

    pwmConfig.OCNIdleState =
        TIM_OCNIDLESTATE_RESET;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim1,
            &pwmConfig,
            TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    breakConfig.OffStateRunMode =
        TIM_OSSR_DISABLE;

    breakConfig.OffStateIDLEMode =
        TIM_OSSI_DISABLE;

    breakConfig.LockLevel =
        TIM_LOCKLEVEL_OFF;

    breakConfig.DeadTime = 0;

    breakConfig.BreakState =
        TIM_BREAK_DISABLE;

    breakConfig.BreakPolarity =
        TIM_BREAKPOLARITY_HIGH;

    breakConfig.BreakFilter = 0;

    breakConfig.Break2State =
        TIM_BREAK2_DISABLE;

    breakConfig.Break2Polarity =
        TIM_BREAK2POLARITY_HIGH;

    breakConfig.Break2Filter = 0;

    breakConfig.AutomaticOutput =
        TIM_AUTOMATICOUTPUT_DISABLE;

    if (HAL_TIMEx_ConfigBreakDeadTime(
            &htim1,
            &breakConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(&htim1);
}

/* =========================================
   DMA INITIALIZATION
   ========================================= */

static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    HAL_NVIC_SetPriority(
        DMA1_Channel2_IRQn, 0, 0
    );

    HAL_NVIC_EnableIRQ(
        DMA1_Channel2_IRQn
    );
}

/* =========================================
   UART INITIALIZATION
   ========================================= */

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

/* =========================================
   GPIO INITIALIZATION
   ========================================= */

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
}

/* =========================================
   ERROR HANDLER
   ========================================= */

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
