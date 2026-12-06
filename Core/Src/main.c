
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Smart Home - LCD1602 + Den giao thong + Quat
  * @board          : STM32F103RB
  *
  * I2C1:
  * PB8 = SCL
  * PB9 = SDA
  *
  * DEN:
  * PB3 = D3
  * PB5 = D4
  *
  * QUAT:
  * PB4  = D5
  * PB10 = D6
  *
  * BUTTONS:
  * PA8 = BTN1
  * PA9 = BTN2
  * PC7 = BTN3
  * PB6 = BTN4
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "den_quat.h"

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>

/* Bien luu ket qua DHT20 */
typedef struct
{
    float temperature;
    float humidity;
} DHT20_Data_t;

/* Chi can mot bien luu ket qua */
DHT20_Data_t dht20_data;

/* =====================================================
                         HANDLES
   ===================================================== */

I2C_HandleTypeDef hi2c1;

/* =====================================================
                      CONFIGURATION
   ===================================================== */

#define LCD_RS          0x01
#define LCD_EN          0x04
#define LCD_BL          0x08

#define I2C_TIMEOUT     100

/* =====================================================
                    GLOBAL VARIABLES
   ===================================================== */

/* LCD address: 7-bit */
static uint8_t lcd_addr = 0;
static uint8_t dht20_error_stage = 0;
static uint8_t lcd_initialized = 0;
static uint8_t lcd_found = 0;
static uint8_t dht20_found = 0;
static uint8_t dht20_ready = 0;
static uint32_t dht20_last_time = 0;
volatile uint8_t dht20_crc_calculated = 0;
volatile uint8_t dht20_crc_received = 0;
static uint32_t dht20_i2c_error = 0;
static uint8_t dht20_read_step = 0;

/* =====================================================
                  FUNCTION PROTOTYPES
   ===================================================== */

void SystemClock_Config(void);
void Error_Handler(void);

static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);

/* I2C */
static uint8_t I2C_Check(uint8_t address);
static void I2C_Scan_LCD(void);
static uint8_t I2C_Check_DHT20(void);

/* LCD */
static void LCD_Write(uint8_t data);
static void LCD_Enable(uint8_t data);
static void LCD_Send4Bit(uint8_t data);
static void LCD_Send(uint8_t data, uint8_t mode);

static void LCD_Command(uint8_t cmd);
static void LCD_Data(uint8_t data);
static void LCD_Init(void);
static void LCD_Clear(void);
static void LCD_SetCursor(uint8_t row, uint8_t col);
static void LCD_Print(const char *str);
static void LCD_PrintLine(uint8_t row, const char *str);
/* Smart Home LCD */
static void LCD_UpdateStatus(void);

/* DHT20 */
static uint8_t DHT20_CalculateCRC(uint8_t *data, uint8_t length);
static HAL_StatusTypeDef DHT20_Init(void);
static HAL_StatusTypeDef DHT20_Read(DHT20_Data_t *data);
static void LCD_Display_DHT20(void);
static void LCD_Show_CRC_Debug(void);
/* =====================================================
                       I2C CHECK
   ===================================================== */

static uint8_t I2C_Check(uint8_t address)
{
    return (HAL_I2C_IsDeviceReady(
        &hi2c1,
        (uint16_t)(address << 1),
        3,
        I2C_TIMEOUT
    ) == HAL_OK);
}

static uint8_t I2C_Check_DHT20(void)
{
    if (HAL_I2C_IsDeviceReady(&hi2c1,
                              (0x38 << 1),
                              3,
                              I2C_TIMEOUT) == HAL_OK)
    {
        return 1;
    }

    return 0;
}

/* =====================================================
                       DHT20 SENSOR
   ===================================================== */

#define DHT20_ADDR       (0x38 << 1)

/* CRC8 */
static uint8_t DHT20_CalculateCRC(uint8_t *data, uint8_t length)
{
    uint8_t crc = 0xFF;

    for (uint8_t i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x31;
            else
                crc <<= 1;
        }
    }

    return crc;
}
static HAL_StatusTypeDef DHT20_ResetRegister(uint8_t reg)
{
    uint8_t buffer[3];
    uint8_t command[3];

    if (HAL_I2C_Mem_Read(
            &hi2c1,
            DHT20_ADDR,
            reg,
            I2C_MEMADD_SIZE_8BIT,
            buffer,
            3,
            I2C_TIMEOUT) != HAL_OK)
    {
        return HAL_ERROR;
    }

    command[0] = 0xB0 | reg;
    command[1] = buffer[1];
    command[2] = buffer[2];

    return HAL_I2C_Master_Transmit(
        &hi2c1,
        DHT20_ADDR,
        command,
        3,
        I2C_TIMEOUT
    );
}
static HAL_StatusTypeDef DHT20_ReadStatus(uint8_t *status)
{
    uint8_t command = 0x71;

    if (status == NULL)
    {
        return HAL_ERROR;
    }

    /* Gui lenh doc trang thai */
    if (HAL_I2C_Master_Transmit(
            &hi2c1,
            DHT20_ADDR,
            &command,
            1,
            I2C_TIMEOUT) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(1);

    /* Doc byte trang thai */
    return HAL_I2C_Master_Receive(
        &hi2c1,
        DHT20_ADDR,
        status,
        1,
        I2C_TIMEOUT
    );
}
static HAL_StatusTypeDef DHT20_Init(void)
{
    uint8_t status;

    HAL_Delay(100);

    if (HAL_I2C_IsDeviceReady(
            &hi2c1,
            DHT20_ADDR,
            3,
            I2C_TIMEOUT) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Doc trang thai hieu chuan
    if (DHT20_ReadStatus(&status) != HAL_OK)
        return HAL_ERROR;

    // Neu chua hieu chuan, reset cac thanh ghi
    if ((status & 0x18) != 0x18)
    {
        if (DHT20_ResetRegister(0x1B) != HAL_OK)
            return HAL_ERROR;

        if (DHT20_ResetRegister(0x1C) != HAL_OK)
            return HAL_ERROR;

        if (DHT20_ResetRegister(0x1E) != HAL_OK)
            return HAL_ERROR;

        HAL_Delay(10);
    }

    return HAL_OK;
}
/* Doc nhiet do va do am */



static HAL_StatusTypeDef DHT20_Read(DHT20_Data_t *data)
{
    uint8_t command[3] = {0xAC, 0x33, 0x00};
    uint8_t buffer[7];
    HAL_StatusTypeDef status;

    dht20_error_stage = 0;
    dht20_read_step = 0;
    dht20_i2c_error = 0;

    if (data == NULL)
        return HAL_ERROR;

    /* BUOC 1: Gui lenh do */
    dht20_read_step = 1;

    status = HAL_I2C_Master_Transmit(
        &hi2c1,
        DHT20_ADDR,
        command,
        3,
        I2C_TIMEOUT
    );

    if (status != HAL_OK)
    {
        dht20_error_stage = 1;
        dht20_i2c_error = HAL_I2C_GetError(&hi2c1);
        return status;
    }

    /* BUOC 2: Cho cam bien do */
    HAL_Delay(100);

    /* BUOC 3: Nhan 7 byte */
    dht20_read_step = 2;

    status = HAL_I2C_Master_Receive(
        &hi2c1,
        DHT20_ADDR,
        buffer,
        7,
        I2C_TIMEOUT
    );

    if (status != HAL_OK)
    {
        dht20_error_stage = 2;
        dht20_i2c_error = HAL_I2C_GetError(&hi2c1);
        return status;
    }

    /* BUOC 4: Kiem tra BUSY */
    dht20_read_step = 3;

    if (buffer[0] & 0x80)
    {
        dht20_error_stage = 3;
        return HAL_BUSY;
    }

    /* BUOC 5: Kiem tra CRC */
    dht20_read_step = 4;

    dht20_crc_calculated =
        DHT20_CalculateCRC(buffer, 6);

    dht20_crc_received = buffer[6];

    if (dht20_crc_calculated != dht20_crc_received)
    {
        dht20_error_stage = 4;
        return HAL_ERROR;
    }

    /* BUOC 6: Tach du lieu */
    uint32_t raw_humidity =
        ((uint32_t)buffer[1] << 12) |
        ((uint32_t)buffer[2] << 4) |
        ((uint32_t)buffer[3] >> 4);

    uint32_t raw_temperature =
        (((uint32_t)buffer[3] & 0x0F) << 16) |
        ((uint32_t)buffer[4] << 8) |
        buffer[5];

    data->humidity =
        (float)raw_humidity * 100.0f / 1048576.0f;

    data->temperature =
        (float)raw_temperature * 200.0f / 1048576.0f - 50.0f;

    return HAL_OK;
}


/* Hien thi ket qua len LCD */
static void LCD_Display_DHT20(void)
{
    char line1[17];
    char line2[17];

    snprintf(line1, sizeof(line1),
             "TEMP: %4.1f C",
             dht20_data.temperature);

    snprintf(line2, sizeof(line2),
             "HUMI: %4.1f %% ",
             dht20_data.humidity);

    LCD_PrintLine(0, line1);
    LCD_PrintLine(1, line2);
}

/* =====================================================
                    LCD ADDRESS SCAN
   ===================================================== */

static void I2C_Scan_LCD(void)
{
    uint8_t address;

    lcd_addr = 0;
    lcd_found = 0;
    dht20_found = 0;

    HAL_Delay(100);

    /* Tim LCD PCF8574 */
    for (address = 0x20; address <= 0x27; address++)
    {
        if (I2C_Check(address))
        {
            lcd_addr = address;
            break;
        }
    }

    /* Tim LCD PCF8574A, bo qua 0x38 */
    for (address = 0x39; address <= 0x3F; address++)
    {
        if (lcd_addr == 0 && I2C_Check(address))
        {
            lcd_addr = address;
            break;
        }
    }

    if (lcd_addr != 0)
    {
        lcd_found = 1;
    }

    /* Kiem tra DHT20 */
    dht20_found = I2C_Check_DHT20();
}

/* =====================================================
                       LCD LOW LEVEL
   ===================================================== */

static void LCD_Write(uint8_t data)
{
    uint8_t value = data | LCD_BL;

    if (lcd_addr == 0)
    {
        return;
    }

    HAL_I2C_Master_Transmit(
        &hi2c1,
        (uint16_t)(lcd_addr << 1),
        &value,
        1,
        I2C_TIMEOUT
    );
}

static void LCD_Enable(uint8_t data)
{
    LCD_Write(data | LCD_EN);
    HAL_Delay(1);

    LCD_Write(data & (uint8_t)(~LCD_EN));
    HAL_Delay(1);
}

static void LCD_Send4Bit(uint8_t data)
{
    uint8_t value = (data & 0xF0) | LCD_BL;

    LCD_Write(value);
    LCD_Enable(value);
}

static void LCD_Send(uint8_t data, uint8_t mode)
{
    uint8_t high;
    uint8_t low;

    high = (data & 0xF0) | mode | LCD_BL;

    low = ((data << 4) & 0xF0) | mode | LCD_BL;

    LCD_Write(high);
    LCD_Enable(high);

    LCD_Write(low);
    LCD_Enable(low);
}

/* =====================================================
                       LCD COMMANDS
   ===================================================== */

static void LCD_Command(uint8_t cmd)
{
    LCD_Send(cmd, 0);
}

static void LCD_Data(uint8_t data)
{
    LCD_Send(data, LCD_RS);
}

static void LCD_Clear(void)
{
    LCD_Command(0x01);
    HAL_Delay(3);
}

static void LCD_SetCursor(uint8_t row, uint8_t col)
{
    if (row > 1 || col > 15)
    {
        return;
    }

    if (row == 0)
    {
        LCD_Command(0x80 + col);
    }
    else
    {
        LCD_Command(0xC0 + col);
    }
}

static void LCD_Print(const char *str)
{
    while (*str != '\0')
    {
        LCD_Data((uint8_t)*str);
        str++;
    }
}

static void LCD_PrintLine(uint8_t row, const char *str)
{
    char line[17];

    snprintf(line, sizeof(line), "%-16.16s", str);

    LCD_SetCursor(row, 0);
    LCD_Print(line);
}

/* =====================================================
                    LCD INITIALIZATION
   ===================================================== */

static void LCD_Init(void)
{
    HAL_Delay(100);

    LCD_Send4Bit(0x30);
    HAL_Delay(5);

    LCD_Send4Bit(0x30);
    HAL_Delay(5);

    LCD_Send4Bit(0x30);
    HAL_Delay(5);

    LCD_Send4Bit(0x20);
    HAL_Delay(5);

    LCD_Command(0x28);
    LCD_Command(0x08);

    LCD_Clear();

    LCD_Command(0x06);
    LCD_Command(0x0C);

    HAL_Delay(5);

    lcd_initialized = 1;
}

/* =====================================================
                  LCD SMART HOME STATUS
   ===================================================== */


static void LCD_UpdateStatus(void)
{
    char line1[17];
    char line2[17];

    ScreenState_t screen = DenQuat_GetScreen();

    switch (screen)
    {
        case SCREEN_HOME:

            snprintf(line1, sizeof(line1), "SMART HOME");
            snprintf(line2, sizeof(line2), "HELLO!");

            break;

        case SCREEN_DEN:
        {
            DenState_t den = DenQuat_GetDenState();

            if (den == DEN_DO)
            {
                snprintf(line1, sizeof(line1), "DEN: DO");
                snprintf(line2, sizeof(line2), "DO %s",
                         DenQuat_IsDenOn() ? "ON" : "OFF");
            }
            else if (den == DEN_VANG)
            {
                snprintf(line1, sizeof(line1), "DEN: VANG");
                snprintf(line2, sizeof(line2), "VANG %s",
                         DenQuat_IsDenOn() ? "ON" : "OFF");
            }
            else
            {
                snprintf(line1, sizeof(line1), "DEN: XANH");
                snprintf(line2, sizeof(line2), "XANH %s",
                         DenQuat_IsDenOn() ? "ON" : "OFF");
            }

            break;
        }

        case SCREEN_QUAT:

            snprintf(line1, sizeof(line1), "QUAT GIO");

            if (DenQuat_GetQuatLevel() == QUAT_100)
                snprintf(line2, sizeof(line2), "TRANG THAI: ON");
            else
                snprintf(line2, sizeof(line2), "TRANG THAI: OFF");

            break;

        case SCREEN_SENSOR:

            if (dht20_ready)
            {
                snprintf(line1, sizeof(line1),
                         "TEMP: %4.1f C",
                         dht20_data.temperature);

                snprintf(line2, sizeof(line2),
                         "HUMI: %4.1f %% ",
                         dht20_data.humidity);
            }
            else
            {
                snprintf(line1, sizeof(line1), "DHT20 ERROR");
                snprintf(line2, sizeof(line2), "CHECK SENSOR");
            }

            break;

        default:

            snprintf(line1, sizeof(line1), "SMART HOME");
            snprintf(line2, sizeof(line2), "HELLO!");

            break;
    }

    LCD_PrintLine(0, line1);
    LCD_PrintLine(1, line2);
}

static void LCD_Show_I2C_Result(void)
{
    char line1[17];

    LCD_Clear();

    if (lcd_found)
    {
        snprintf(line1, sizeof(line1),
                 "LCD: 0x%02X FOUND",
                 lcd_addr);
    }
    else
    {
        snprintf(line1, sizeof(line1), "LCD: NOT FOUND");
    }

    LCD_PrintLine(0, line1);

    if (dht20_found)
        LCD_PrintLine(1, "DHT20: FOUND");
    else
        LCD_PrintLine(1, "DHT20: NOT FOUND");

    HAL_Delay(2000);
}

static void LCD_Show_CRC_Debug(void)
{
    char line[17];

    LCD_Clear();

    snprintf(line, sizeof(line), "CRC CALC:%02X",
             dht20_crc_calculated);
    LCD_PrintLine(0, line);

    snprintf(line, sizeof(line), "CRC RECV:%02X",
             dht20_crc_received);
    LCD_PrintLine(1, line);

    HAL_Delay(3000);
}

static void LCD_Test_DHT20(void)
{
    HAL_StatusTypeDef result;
    LCD_Clear();

    if (!dht20_found)
    {
        dht20_ready = 0;

        LCD_PrintLine(0, "DHT20 NOT FOUND");
        LCD_PrintLine(1, "CHECK I2C 0x38");

        HAL_Delay(2000);
        return;
    }

    LCD_PrintLine(0, "DHT20 ADDRESS");
    LCD_PrintLine(1, "0x38 ACK OK");
    HAL_Delay(1500);

    /* Khoi tao cam bien */
    LCD_Clear();
    LCD_PrintLine(0, "DHT20 INIT...");

    result = DHT20_Init();

    if (result != HAL_OK)
    {
        dht20_ready = 0;

        LCD_PrintLine(1, "INIT FAILED");
        HAL_Delay(2000);
        return;
    }

    dht20_ready = 1;

    LCD_PrintLine(1, "INIT OK");
    HAL_Delay(1000);

    /* Doc thu lan dau */
    LCD_Clear();
    LCD_PrintLine(0, "READING DHT20");

    result = DHT20_Read(&dht20_data);

    if (result == HAL_OK)
    {
        LCD_Display_DHT20();
    }
    else
    {
        LCD_Clear();

        if (dht20_error_stage == 4)
        {
            LCD_Show_CRC_Debug();
        }
        else
        {
            char line[17];

            snprintf(line, sizeof(line),
                     "READ STEP:%u", dht20_read_step);
            LCD_PrintLine(0, line);

            snprintf(line, sizeof(line),
                     "I2C ERR:%08lX",
                     (unsigned long)dht20_i2c_error);
            LCD_PrintLine(1, line);

            HAL_Delay(3000);
        }
    }
}

/* =====================================================
                         MAIN
   ===================================================== */

int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();

    MX_I2C1_Init();

    HAL_Delay(300);

    /* Khoi tao dieu khien den va quat */
    DenQuat_Init();

    /* Quet cac thiet bi I2C */
    I2C_Scan_LCD();

    /* =================================================
                 KHOI TAO LCD VA DHT20
       ================================================= */

    if (lcd_found)
    {
        /* Khoi tao LCD */
        LCD_Init();

        /* Hien thi ket qua quet I2C */
        LCD_Show_I2C_Result();

        /* Khoi tao va kiem tra DHT20 mot lan */
        LCD_Test_DHT20();

        /* Hien thi trang thai Smart Home */
        LCD_Clear();
        LCD_PrintLine(0, "SMART HOME");
        LCD_PrintLine(1, "INITIALIZING...");

        HAL_Delay(1000);

        LCD_UpdateStatus();
    }
    else
    {
        /* Khong co LCD, van cho phep he thong chay */
        HAL_GPIO_WritePin(
            LD2_GPIO_Port,
            LD2_Pin,
            GPIO_PIN_SET
        );

        /* Khoi tao DHT20 neu tim thay */
        if (dht20_found)
        {
            if (DHT20_Init() == HAL_OK)
            {
                dht20_ready = 1;
            }
            else
            {
                dht20_ready = 0;
            }
        }
    }

    /* Bat dau chu ky doc cam bien */
    dht20_last_time = HAL_GetTick();
    /* =================================================
                         MAIN LOOP
       ================================================= */

    while (1)
    {
        static DenState_t last_den = (DenState_t)255;
        static QuatLevel_t last_quat = (QuatLevel_t)255;
        static ScreenState_t last_screen = (ScreenState_t)255;
        static uint8_t last_den_on = 255;

        /* Xu ly nut nhan, den va quat */
        DenQuat_Process();

        /* Lay trang thai hien tai */
        DenState_t current_den =
            DenQuat_GetDenState();

        QuatLevel_t current_quat =
            DenQuat_GetQuatLevel();

        ScreenState_t current_screen =
            DenQuat_GetScreen();

        uint8_t current_den_on =
            DenQuat_IsDenOn();

        /* Cap nhat LCD khi trang thai thay doi */
        if ((current_den != last_den) ||
            (current_quat != last_quat) ||
            (current_screen != last_screen) ||
            (current_den_on != last_den_on))
        {
            if (lcd_found)
            {
                LCD_UpdateStatus();
            }

            last_den = current_den;
            last_quat = current_quat;
            last_screen = current_screen;
            last_den_on = current_den_on;
        }

        /* Doc DHT20 moi 3 giay */
        if (dht20_ready &&
            (HAL_GetTick() - dht20_last_time >= 3000))
        {
            dht20_last_time = HAL_GetTick();

            if (DHT20_Read(&dht20_data) == HAL_OK)
            {
                /* Chi cap nhat neu dang o trang SENSOR */
                if (lcd_found &&
                    DenQuat_GetScreen() == SCREEN_SENSOR)
                {
                    LCD_UpdateStatus();
                }
            }
            else
            {
                if (lcd_found &&
                    DenQuat_GetScreen() == SCREEN_SENSOR)
                {
                    LCD_PrintLine(0, "DHT20 READ ERROR");
                    LCD_PrintLine(1, "CHECK SENSOR");
                }
            }
        }
    }
}

/* =====================================================
                    I2C1 INITIALIZATION
   ===================================================== */

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;

    hi2c1.Init.ClockSpeed = 100000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;

    hi2c1.Init.AddressingMode =
        I2C_ADDRESSINGMODE_7BIT;

    hi2c1.Init.DualAddressMode =
        I2C_DUALADDRESS_DISABLE;

    hi2c1.Init.OwnAddress2 = 0;

    hi2c1.Init.GeneralCallMode =
        I2C_GENERALCALL_DISABLE;

    hi2c1.Init.NoStretchMode =
        I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* =====================================================
                    GPIO INITIALIZATION
   ===================================================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIO clocks */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /*
     * PB3 va PB4 duoc dung lam GPIO.
     * Tat JTAG nhung giu SWD cho ST-LINK.
     */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* Set output initial state */
    HAL_GPIO_WritePin(
        GPIOB,
        LED_1_Pin | LED_2_Pin |
        FAN_1_Pin | FAN_2_Pin,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        LD2_GPIO_Port,
        LD2_Pin,
        GPIO_PIN_RESET
    );

    /* LED and FAN outputs: PB3, PB4, PB5, PB10 */
    GPIO_InitStruct.Pin =
        LED_1_Pin | LED_2_Pin |
        FAN_1_Pin | FAN_2_Pin;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* BTN1 and BTN2: PA8, PA9 */
    GPIO_InitStruct.Pin = BTN_1_Pin | BTN_2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* BTN3: PC7 */
    GPIO_InitStruct.Pin = BTN_3_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;

    HAL_GPIO_Init(BTN_3_GPIO_Port, &GPIO_InitStruct);

    /* BTN4: PB6 */
    GPIO_InitStruct.Pin = BTN_4_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;

    HAL_GPIO_Init(BTN_4_GPIO_Port, &GPIO_InitStruct);

    /* LD2: PA5 */
    GPIO_InitStruct.Pin = LD2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

    /* B1: PC13 */
    GPIO_InitStruct.Pin = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* =====================================================
                    SYSTEM CLOCK
   ===================================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSI;

    RCC_OscInitStruct.HSIState = RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;

    RCC_OscInitStruct.PLL.PLLSource =
        RCC_PLLSOURCE_HSI_DIV2;

    RCC_OscInitStruct.PLL.PLLMUL =
        RCC_PLL_MUL16;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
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
        RCC_HCLK_DIV2;

    RCC_ClkInitStruct.APB2CLKDivider =
        RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
        &RCC_ClkInitStruct,
        FLASH_LATENCY_2
    ) != HAL_OK)
    {
        Error_Handler();
    }
}

/* =====================================================
                    ERROR HANDLER
   ===================================================== */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
    /* User can add implementation here */
}

#endif
