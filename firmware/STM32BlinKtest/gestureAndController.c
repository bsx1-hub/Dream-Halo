/* ========================================
   DREAMHALO
   Integrated Lighting Controller v2.0

   MCU: STM32L476RG
   RTC: DS3231
   ToF: VL53L1X

   WS2812B output bypassed for verification
   ======================================== */

#include "main.h"
#include "VL53L1X_api.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

/* ========================================
   I2C ADDRESSES
   ======================================== */

#define DS3231_ADDR (0x68U << 1)
#define TOF_ADDR    (0x29U << 1)

/* ========================================
   OPERATING CONFIGURATION
   ======================================== */

#define DEMO_MODE 1
#define SET_RTC_ON_BOOT 0

/* Normal operating schedule */

#define DREAM_START_HOUR       22U
#define SUNRISE_START_HOUR      6U
#define SUNRISE_DURATION_MIN   30U

/* Accelerated demonstration */

#define DEMO_DREAM_DURATION    15U
#define DEMO_SUNRISE_DURATION  30U
#define DEMO_GESTURE_DURATION  60U

#define DEMO_TOTAL_DURATION \
    (DEMO_DREAM_DURATION + \
     DEMO_SUNRISE_DURATION + \
     DEMO_GESTURE_DURATION)

/* ========================================
   LIGHTING CONFIGURATION
   ======================================== */

#define DREAM_BRIGHTNESS 10U
#define DAY_BRIGHTNESS  100U

/* ========================================
   GESTURE CONFIGURATION
   ======================================== */

#define GESTURE_MIN_MM 80U
#define GESTURE_MAX_MM 300U

#define GESTURE_ALPHA 0.20f
#define GESTURE_GAMMA 2.20f

#define GESTURE_INITIAL_BRIGHTNESS 50U

#define TOF_TIMING_BUDGET_MS     50U
#define TOF_INTERMEASUREMENT_MS 100U

#define TOF_STALE_TIMEOUT_MS 500U
#define UART_INTERVAL_MS 1000U

/* ========================================
   PERIPHERAL HANDLES
   ======================================== */

I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* Retained for generated project files */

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
   OPERATING MODES
   ======================================== */

typedef enum
{
    MODE_DREAM,
    MODE_SUNRISE,
    MODE_GESTURE

} DreamHaloMode;

/* ========================================
   LIGHTING STATE
   ======================================== */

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

/* ========================================
   GLOBAL VARIABLES
   ======================================== */

static uint32_t demoStartTick = 0;
static uint32_t lastPrintTick = 0;

static uint8_t tofAvailable = 0;
static uint8_t gestureDetected = 0;

static uint16_t gestureDistance = 0;
static uint8_t gestureRangeStatus = 255;

static uint32_t lastToFSampleTick = 0;

static float targetBrightness =
    GESTURE_INITIAL_BRIGHTNESS;

static float filteredBrightness =
    GESTURE_INITIAL_BRIGHTNESS;

static uint8_t gestureBrightness =
    GESTURE_INITIAL_BRIGHTNESS;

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
   I2C BUS SCAN
   ======================================== */

static void I2C_Scan(void)
{
    char msg[64];

    uint8_t count = 0;

    UART_Print("\r\nScanning I2C bus...\r\n");

    for (uint8_t address = 8;
         address <= 0x77;
         address++)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c1,
                address << 1,
                2,
                10) == HAL_OK)
        {
            count++;

            snprintf(
                msg,
                sizeof(msg),
                "Device found: 0x%02X\r\n",
                (unsigned)address
            );

            UART_Print(msg);

            if (address == 0x29)
            {
                UART_Print(
                    "  -> VL53L1X ToF\r\n"
                );
            }

            if (address == 0x68)
            {
                UART_Print(
                    "  -> DS3231 RTC\r\n"
                );
            }
        }
    }

    snprintf(
        msg,
        sizeof(msg),
        "Total I2C devices: %u\r\n",
        (unsigned)count
    );

    UART_Print(msg);
}

/* ========================================
   BCD CONVERSION
   ======================================== */

static uint8_t BCD_To_Dec(uint8_t value)
{
    return
        ((value >> 4) * 10U) +
        (value & 0x0FU);
}

/* ========================================
   RTC REGISTER READ
   ======================================== */

static HAL_StatusTypeDef RTC_Read(
    uint8_t reg,
    uint8_t *data,
    uint16_t length)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        DS3231_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        100
    );
}

/* ========================================
   RTC REGISTER WRITE
   ======================================== */

static HAL_StatusTypeDef RTC_Write(
    uint8_t reg,
    uint8_t *data,
    uint16_t length)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        DS3231_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        100
    );
}

/* ========================================
   DS3231 INITIALIZATION
   ======================================== */

static uint8_t RTC_Init(void)
{
    uint8_t control;
    uint8_t status;

    UART_Print("\r\nInitializing DS3231...\r\n");

    if (HAL_I2C_IsDeviceReady(
            &hi2c1,
            DS3231_ADDR,
            3,
            100) != HAL_OK)
    {
        UART_Print(
            "[FAIL] DS3231 not detected\r\n"
        );

        return 0;
    }

    UART_Print(
        "[PASS] DS3231 detected at 0x68\r\n"
    );

    /* Enable oscillator */

    if (RTC_Read(0x0E, &control, 1) != HAL_OK)
    {
        UART_Print(
            "[FAIL] RTC control register\r\n"
        );

        return 0;
    }

    control &= 0x7F;

    if (RTC_Write(0x0E, &control, 1) != HAL_OK)
    {
        UART_Print(
            "[FAIL] RTC oscillator configuration\r\n"
        );

        return 0;
    }

    UART_Print(
        "[PASS] RTC oscillator enabled\r\n"
    );

#if SET_RTC_ON_BOOT

    /* December 8, 2026, 13:25:00
       Change before enabling this option. */

    uint8_t timeData[7] =
    {
        0x00,
        0x25,
        0x13,
        0x02,
        0x08,
        0x12,
        0x26
    };

    if (RTC_Write(0x00, timeData, 7) != HAL_OK)
    {
        UART_Print("[FAIL] RTC time set\r\n");

        return 0;
    }

    if (RTC_Read(0x0F, &status, 1) != HAL_OK)
    {
        return 0;
    }

    status &= 0x7F;

    if (RTC_Write(0x0F, &status, 1) != HAL_OK)
    {
        return 0;
    }

    UART_Print("[PASS] RTC time set\r\n");

#else

    UART_Print(
        "Preserving existing RTC time\r\n"
    );

#endif

    if (RTC_Read(0x0F, &status, 1) != HAL_OK)
    {
        return 0;
    }

    if (status & 0x80)
    {
        UART_Print(
            "[WARNING] RTC oscillator stop flag set\r\n"
        );
    }
    else
    {
        UART_Print(
            "[PASS] RTC oscillator stop flag clear\r\n"
        );
    }

    return 1;
}

/* ========================================
   RTC TIME READING
   ======================================== */

static uint8_t RTC_GetClock(
    uint32_t *seconds)
{
    uint8_t data[7];
    uint8_t status;

    char msg[100];

    if (RTC_Read(0x00, data, 7) != HAL_OK ||
        RTC_Read(0x0F, &status, 1) != HAL_OK)
    {
        UART_Print("[FAIL] RTC read\r\n");

        return 0;
    }

    unsigned second =
        BCD_To_Dec(data[0] & 0x7F);

    unsigned minute =
        BCD_To_Dec(data[1] & 0x7F);

    unsigned hour;

    /* Support both RTC hour formats */

    if (data[2] & 0x40)
    {
        hour =
            BCD_To_Dec(data[2] & 0x1F) % 12U;

        if (data[2] & 0x20)
        {
            hour += 12U;
        }
    }
    else
    {
        hour =
            BCD_To_Dec(data[2] & 0x3F);
    }

    snprintf(
        msg,
        sizeof(msg),
        "RTC: %02u/%02u/20%02u | %02u:%02u:%02u\r\n",
        (unsigned)BCD_To_Dec(data[5] & 0x1F),
        (unsigned)BCD_To_Dec(data[4] & 0x3F),
        (unsigned)BCD_To_Dec(data[6]),
        hour,
        minute,
        second
    );

    UART_Print(msg);

    /* Validate RTC time */

    if ((status & 0x80) ||
        hour > 23 ||
        minute > 59 ||
        second > 59)
    {
        UART_Print(
            "[WARNING] RTC time invalid\r\n"
        );

        return 0;
    }

    *seconds =
        hour * 3600U +
        minute * 60U +
        second;

    return 1;
}

/* ========================================
   VL53L1X INITIALIZATION
   ======================================== */

static uint8_t TOF_Init(void)
{
    uint8_t bootState = 0;

    UART_Print(
        "\r\nInitializing VL53L1X...\r\n"
    );

    if (HAL_I2C_IsDeviceReady(
            &hi2c1,
            TOF_ADDR,
            3,
            100) != HAL_OK)
    {
        UART_Print(
            "[FAIL] VL53L1X not detected\r\n"
        );

        return 0;
    }

    UART_Print(
        "[PASS] VL53L1X detected at 0x29\r\n"
    );

    uint32_t startTick = HAL_GetTick();

    /* Wait for sensor boot */

    while (!bootState)
    {
        if (VL53L1X_BootState(
                TOF_ADDR,
                &bootState) != 0)
        {
            UART_Print(
                "[FAIL] ToF boot communication\r\n"
            );

            return 0;
        }

        if (HAL_GetTick() - startTick > 2000U)
        {
            UART_Print(
                "[FAIL] ToF boot timeout\r\n"
            );

            return 0;
        }

        HAL_Delay(10);
    }

    UART_Print(
        "[PASS] ToF boot complete\r\n"
    );

    /* Initialize sensor */

    if (VL53L1X_SensorInit(TOF_ADDR) != 0)
    {
        UART_Print(
            "[FAIL] ToF sensor initialization\r\n"
        );

        return 0;
    }

    UART_Print(
        "[PASS] ToF sensor initialized\r\n"
    );

    /* Short distance mode */

    if (VL53L1X_SetDistanceMode(
            TOF_ADDR,
            1) != 0)
    {
        UART_Print(
            "[FAIL] ToF distance mode\r\n"
        );

        return 0;
    }

    /* Measurement timing budget */

    if (VL53L1X_SetTimingBudgetInMs(
            TOF_ADDR,
            TOF_TIMING_BUDGET_MS) != 0)
    {
        UART_Print(
            "[FAIL] ToF timing budget\r\n"
        );

        return 0;
    }

    /* Measurement interval */

    if (VL53L1X_SetInterMeasurementInMs(
            TOF_ADDR,
            TOF_INTERMEASUREMENT_MS) != 0)
    {
        UART_Print(
            "[FAIL] ToF measurement period\r\n"
        );

        return 0;
    }

    /* Start continuous ranging */

    if (VL53L1X_StartRanging(
            TOF_ADDR) != 0)
    {
        UART_Print(
            "[FAIL] ToF start ranging\r\n"
        );

        return 0;
    }

    lastToFSampleTick = HAL_GetTick();

    UART_Print(
        "[PASS] VL53L1X ranging started\r\n"
    );

    UART_Print(
        "Distance mode: Short\r\n"
    );

    UART_Print(
        "Timing budget: 50 ms\r\n"
    );

    UART_Print(
        "Measurement interval: 100 ms\r\n"
    );

    return 1;
}

/* ========================================
   NONLINEAR BRIGHTNESS MAPPING
   ======================================== */

static float Gesture_MapBrightness(
    uint16_t distance)
{
    float normalized;

    normalized =
        ((float)GESTURE_MAX_MM -
         (float)distance) /
        ((float)GESTURE_MAX_MM -
         (float)GESTURE_MIN_MM);

    /* Clamp normalized value */

    if (normalized < 0.0f)
    {
        normalized = 0.0f;
    }

    if (normalized > 1.0f)
    {
        normalized = 1.0f;
    }

    /* Gamma-based nonlinear mapping */

    return 100.0f *
           powf(normalized, GESTURE_GAMMA);
}

/* ========================================
   GESTURE SENSOR UPDATE
   ======================================== */

static void Gesture_Update(uint8_t applyGesture)
{
    uint8_t ready = 0;
    uint8_t rangeStatus = 255;

    uint16_t distance = 0;

    if (!tofAvailable)
    {
        gestureDetected = 0;

        return;
    }

    /* Check for stale measurements */

    if (HAL_GetTick() - lastToFSampleTick >
        TOF_STALE_TIMEOUT_MS)
    {
        gestureDetected = 0;
    }

    /* Check whether new data is available */

    if (VL53L1X_CheckForDataReady(
            TOF_ADDR,
            &ready) != 0)
    {
        gestureDetected = 0;

        return;
    }

    if (!ready)
    {
        return;
    }

    /* Read distance */

    int distanceResult =
        VL53L1X_GetDistance(
            TOF_ADDR,
            &distance
        );

    /* Read measurement status */

    int statusResult =
        VL53L1X_GetRangeStatus(
            TOF_ADDR,
            &rangeStatus
        );

    /* Clear interrupt for next measurement */

    int clearResult =
        VL53L1X_ClearInterrupt(TOF_ADDR);

    if (distanceResult != 0 ||
        statusResult != 0 ||
        clearResult != 0)
    {
        gestureDetected = 0;

        return;
    }

    lastToFSampleTick = HAL_GetTick();

    gestureDistance = distance;
    gestureRangeStatus = rangeStatus;

    /* Keep consuming measurements in all modes,
       but only apply gestures in Gesture Mode. */

    if (!applyGesture)
    {
        gestureDetected = 0;

        return;
    }

    /* Validate interaction range */

    if (rangeStatus == 0 &&
        distance >= GESTURE_MIN_MM &&
        distance <= GESTURE_MAX_MM)
    {
        gestureDetected = 1;

        targetBrightness =
            Gesture_MapBrightness(distance);

        /* Exponential moving average */

        filteredBrightness =
            GESTURE_ALPHA * targetBrightness +
            (1.0f - GESTURE_ALPHA) *
            filteredBrightness;

        gestureBrightness =
            (uint8_t)(filteredBrightness + 0.5f);
    }
    else
    {
        /* Invalid measurement or hand removed */

        gestureDetected = 0;

        /* Preserve previous brightness */
    }
}

/* ========================================
   LINEAR INTERPOLATION
   ======================================== */

static uint8_t Interpolate(
    uint8_t start,
    uint8_t end,
    float progress)
{
    return (uint8_t)(
        start +
        ((float)end - start) * progress
    );
}

/* ========================================
   DREAM MODE
   ======================================== */

static void SetDreamMode(void)
{
    lighting.mode = MODE_DREAM;

    lighting.brightness = DREAM_BRIGHTNESS;

    lighting.red = 80;
    lighting.green = 0;
    lighting.blue = 180;

    lighting.progress = 0;
}

/* ========================================
   SUNRISE MODE
   ======================================== */

static void SetSunriseMode(float progress)
{
    if (progress < 0.0f)
    {
        progress = 0.0f;
    }

    if (progress > 1.0f)
    {
        progress = 1.0f;
    }

    lighting.mode = MODE_SUNRISE;

    lighting.progress =
        (uint8_t)(progress * 100.0f);

    /* Gradual brightness increase */

    lighting.brightness = Interpolate(
        DREAM_BRIGHTNESS,
        DAY_BRIGHTNESS,
        progress
    );

    /* Purple to warm amber transition */

    lighting.red = Interpolate(
        80,
        255,
        progress
    );

    lighting.green = Interpolate(
        0,
        180,
        progress
    );

    lighting.blue = Interpolate(
        180,
        80,
        progress
    );
}

/* ========================================
   GESTURE MODE
   ======================================== */

static void SetGestureMode(void)
{
    lighting.mode = MODE_GESTURE;

    lighting.brightness = gestureBrightness;

    /* DreamHalo signature purple */

    lighting.red = 80;
    lighting.green = 0;
    lighting.blue = 180;

    lighting.progress = 100;
}

/* ========================================
   ACCELERATED DEMONSTRATION
   ======================================== */

#if DEMO_MODE

static void UpdateDemoMode(void)
{
    uint32_t elapsedSeconds;

    elapsedSeconds =
        (HAL_GetTick() - demoStartTick) / 1000U;

    uint32_t cycleTime =
        elapsedSeconds % DEMO_TOTAL_DURATION;

    if (cycleTime < DEMO_DREAM_DURATION)
    {
        SetDreamMode();
    }
    else if (
        cycleTime <
        DEMO_DREAM_DURATION +
        DEMO_SUNRISE_DURATION)
    {
        float progress;

        progress =
            (float)(cycleTime -
            DEMO_DREAM_DURATION) /
            DEMO_SUNRISE_DURATION;

        SetSunriseMode(progress);
    }
    else
    {
        SetGestureMode();
    }
}

/* ========================================
   NORMAL RTC SCHEDULING
   ======================================== */

#else

static void UpdateNormalMode(
    uint32_t currentSeconds)
{
    uint32_t dreamStart =
        DREAM_START_HOUR * 3600U;

    uint32_t sunriseStart =
        SUNRISE_START_HOUR * 3600U;

    uint32_t sunriseDuration =
        SUNRISE_DURATION_MIN * 60U;

    uint32_t sunriseEnd =
        sunriseStart + sunriseDuration;

    /* Dream Mode: 22:00 - 06:00 */

    if (currentSeconds >= dreamStart ||
        currentSeconds < sunriseStart)
    {
        SetDreamMode();
    }

    /* Sunrise Mode: 06:00 - 06:30 */

    else if (currentSeconds < sunriseEnd)
    {
        float progress;

        progress =
            (float)(currentSeconds -
            sunriseStart) /
            sunriseDuration;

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

            UART_Print("[DREAM MODE]\r\n");

            break;

        case MODE_SUNRISE:

            UART_Print("[SUNRISE MODE]\r\n");

            snprintf(
                msg,
                sizeof(msg),
                "Sunrise progress: %u%%\r\n",
                (unsigned)lighting.progress
            );

            UART_Print(msg);

            break;

        case MODE_GESTURE:

            UART_Print("[GESTURE MODE]\r\n");

            if (!tofAvailable)
            {
                UART_Print(
                    "[WARNING] ToF unavailable\r\n"
                );
            }
            else
            {
                snprintf(
                    msg,
                    sizeof(msg),
                    "Distance: %u mm\r\n",
                    (unsigned)gestureDistance
                );

                UART_Print(msg);

                snprintf(
                    msg,
                    sizeof(msg),
                    "Range status: %u\r\n",
                    (unsigned)gestureRangeStatus
                );

                UART_Print(msg);

                if (gestureDetected)
                {
                    UART_Print(
                        "Hand detected: YES\r\n"
                    );

                    snprintf(
                        msg,
                        sizeof(msg),
                        "Target brightness: %u%%\r\n",
                        (unsigned)(
                            targetBrightness + 0.5f)
                    );

                    UART_Print(msg);

                    UART_Print(
                        "Brightness updating\r\n"
                    );
                }
                else
                {
                    UART_Print(
                        "Hand detected: NO\r\n"
                    );

                    UART_Print(
                        "Holding last brightness\r\n"
                    );
                }
            }

            break;
    }

    /* Print current brightness */

    snprintf(
        msg,
        sizeof(msg),
        "Brightness: %u%%\r\n",
        (unsigned)lighting.brightness
    );

    UART_Print(msg);

    /* Print target color */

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
        "DreamHalo Integrated Controller\r\n"
    );

    UART_Print(
        "Firmware Version: 2.0\r\n"
    );

    UART_Print(
        "================================\r\n"
    );

    UART_Print("MCU: STM32L476RG\r\n");
    UART_Print("RTC: DS3231\r\n");
    UART_Print("ToF: VL53L1X\r\n");

    UART_Print("RTC address: 0x68\r\n");
    UART_Print("ToF address: 0x29\r\n");

    UART_Print("SDA: PB9 / D14\r\n");
    UART_Print("SCL: PB8 / D15\r\n");

    UART_Print("UART: 115200 baud\r\n");

    UART_Print("Gesture range: 80-300 mm\r\n");

    UART_Print("WS2812B bypassed\r\n");
    UART_Print("TIM1 bypassed\r\n");
    UART_Print("DMA bypassed\r\n");

    /* Detect I2C devices */

    I2C_Scan();

    /* Initialize RTC */

    if (RTC_Init())
    {
        UART_Print(
            "[PASS] RTC subsystem ready\r\n"
        );
    }
    else
    {
        UART_Print(
            "[WARNING] RTC unavailable\r\n"
        );
    }

    /* Initialize ToF */

    tofAvailable = TOF_Init();

    if (tofAvailable)
    {
        UART_Print(
            "[PASS] Gesture subsystem ready\r\n"
        );
    }
    else
    {
        UART_Print(
            "[WARNING] Running without ToF\r\n"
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
        "Gesture Mode: 60 seconds\r\n"
    );

    UART_Print(
        "Total cycle: 105 seconds\r\n"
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

    /* Initialize operating state */

    SetDreamMode();

    demoStartTick = HAL_GetTick();

    lastPrintTick =
        HAL_GetTick() - UART_INTERVAL_MS;

    /* ====================================
       MAIN APPLICATION LOOP
       ==================================== */

    while (1)
    {
        uint32_t now = HAL_GetTick();

        uint8_t printDue =
            (now - lastPrintTick >=
             UART_INTERVAL_MS);

        /* Update operating mode */

#if DEMO_MODE

        UpdateDemoMode();

#endif

        /* Read RTC once per second */

        if (printDue)
        {
            lastPrintTick = now;

            uint32_t seconds = 0;

            uint8_t rtcValid =
                RTC_GetClock(&seconds);

#if DEMO_MODE

            (void)rtcValid;

#else

            if (rtcValid)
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
        }

        /* Continuously service ToF sensor */

        Gesture_Update(
            lighting.mode == MODE_GESTURE
        );

        /* Apply updated gesture brightness */

        if (lighting.mode == MODE_GESTURE)
        {
            SetGestureMode();
        }

        /* UART diagnostics once per second */

        if (printDue)
        {
            PrintLightingState();
        }

        /* Fast polling loop */

        HAL_Delay(10);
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
