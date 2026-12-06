
#include "den_quat.h"

#define DEBOUNCE_TIME 30U

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState stable_state;
    GPIO_PinState last_raw_state;
    uint32_t last_change_time;
} Button_t;

static DenState_t den_state = DEN_DO;
static uint8_t den_enabled = 1;

static QuatLevel_t quat_level = QUAT_0;
static ScreenState_t screen_state = SCREEN_HOME;

static Button_t btn1, btn2, btn3, btn4;

/* Khoi tao nut nhan */
static void Button_Init(Button_t *btn,
                        GPIO_TypeDef *port,
                        uint16_t pin)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(port, pin);

    btn->port = port;
    btn->pin = pin;
    btn->stable_state = state;
    btn->last_raw_state = state;
    btn->last_change_time = HAL_GetTick();
}

/* Chong doi nut nhan */
static uint8_t Button_Update(Button_t *btn, uint32_t now)
{
    GPIO_PinState raw = HAL_GPIO_ReadPin(btn->port, btn->pin);

    if (raw != btn->last_raw_state)
    {
        btn->last_raw_state = raw;
        btn->last_change_time = now;
    }

    if ((now - btn->last_change_time) >= DEBOUNCE_TIME)
    {
        if (btn->stable_state != btn->last_raw_state)
        {
            btn->stable_state = btn->last_raw_state;

            if (btn->stable_state == GPIO_PIN_RESET)
                return 1;
        }
    }

    return 0;
}

/* Dieu khien den - GIU NGUYEN LOGIC CU */

/* Dieu khien den - giu trang thai ON/OFF khi doi mau */
static void Den_UpdateOutput(void)
{
    GPIO_PinState d3 = GPIO_PIN_RESET;
    GPIO_PinState d4 = GPIO_PIN_RESET;

    if (den_enabled)
    {
        switch (den_state)
        {
            case DEN_DO:
                d3 = GPIO_PIN_SET;
                d4 = GPIO_PIN_SET;
                break;

            case DEN_VANG:
                d3 = GPIO_PIN_RESET;
                d4 = GPIO_PIN_SET;
                break;

            case DEN_XANH:
                d3 = GPIO_PIN_SET;
                d4 = GPIO_PIN_RESET;
                break;

            default:
                break;
        }
    }

    HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, d3);
    HAL_GPIO_WritePin(LED_2_GPIO_Port, LED_2_Pin, d4);
}


/* Dieu khien quat:
 * 0%   : D5 = LOW,  D6 = LOW
 * 100% : D5 = HIGH, D6 = HIGH
 */
static void Fan_UpdateOutput(void)
{
    GPIO_PinState state;

    state = (quat_level == QUAT_100)
            ? GPIO_PIN_SET
            : GPIO_PIN_RESET;

    HAL_GPIO_WritePin(FAN_1_GPIO_Port, FAN_1_Pin, state);
    HAL_GPIO_WritePin(FAN_2_GPIO_Port, FAN_2_Pin, state);
}

/* Chuyen trang thai quat 0% <-> 100% */
static void Fan_Toggle(void)
{
    if (quat_level == QUAT_0)
        quat_level = QUAT_100;
    else
        quat_level = QUAT_0;

    Fan_UpdateOutput();
}

/* Khoi tao */
void DenQuat_Init(void)
{
    Button_Init(&btn1, BTN_1_GPIO_Port, BTN_1_Pin);
    Button_Init(&btn2, BTN_2_GPIO_Port, BTN_2_Pin);
    Button_Init(&btn3, BTN_3_GPIO_Port, BTN_3_Pin);
    Button_Init(&btn4, BTN_4_GPIO_Port, BTN_4_Pin);

    den_state = DEN_DO;
    den_enabled = 1;

    quat_level = QUAT_0;
    screen_state = SCREEN_HOME;

    Fan_UpdateOutput();
    Den_UpdateOutput();
}

/* Xu ly nut nhan */
void DenQuat_Process(void)
{
    uint32_t now = HAL_GetTick();

    /* BTN1: Chuyen mau den */
    if (Button_Update(&btn1, now))
    {
        if (den_state == DEN_DO)
            den_state = DEN_VANG;
        else if (den_state == DEN_VANG)
            den_state = DEN_XANH;
        else
            den_state = DEN_DO;

        Den_UpdateOutput();
    }

    /* BTN2: Bat/tat den */
    if (Button_Update(&btn2, now))
    {
        den_enabled = !den_enabled;
        Den_UpdateOutput();
    }

    /* BTN3: Chuyen man hinh LCD */
    if (Button_Update(&btn3, now))
    {
        screen_state++;

        if (screen_state > SCREEN_SENSOR)
            screen_state = SCREEN_HOME;
    }

    /* BTN4: Chuyen quat 0% <-> 100% */
    if (Button_Update(&btn4, now))
    {
        Fan_Toggle();
    }
}

/* Getter */
DenState_t DenQuat_GetDenState(void)
{
    return den_state;
}

uint8_t DenQuat_IsDenOn(void)
{
    return den_enabled;
}

QuatLevel_t DenQuat_GetQuatLevel(void)
{
    return quat_level;
}

ScreenState_t DenQuat_GetScreen(void)
{
    return screen_state;
}
