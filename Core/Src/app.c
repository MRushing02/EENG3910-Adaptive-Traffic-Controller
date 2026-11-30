/*
 * EENG 3910 - Final Project
 * Adaptive Four-Way Traffic Light Controller
 */

#include "app.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* Peripheral handles */

extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart2;

/* Timing in 10 ms timer ticks */

#define MIN_GREEN   800U
#define MAX_GREEN   1500U
#define YELLOW_TIME 200U
#define ALL_RED_TIME 100U

#define SENSOR_SAMPLES 3U

/* Change if sensor polarity is reversed */

#define BEAM_BLOCKED GPIO_PIN_RESET

/* Sensor bit masks */

#define NORTH 0x01U
#define SOUTH 0x02U
#define EAST  0x04U
#define WEST  0x08U

#define NS_MASK (NORTH | SOUTH)
#define EW_MASK (EAST | WEST)

/* Traffic light states */

typedef enum
{
    NS_GREEN_STATE,
    NS_YELLOW_STATE,
    ALL_RED_TO_EW,
    EW_GREEN_STATE,
    EW_YELLOW_STATE,
    ALL_RED_TO_NS

} TrafficState;

/* Application variables */

static TrafficState state = ALL_RED_TO_NS;

static volatile uint32_t timerTicks = 0;

static uint32_t stateStart = 0;
static uint32_t lastSample = 0;

static uint8_t occupied = 0;
static uint8_t waiting = 0;

static uint8_t sensorCount[4] = {0};

static uint8_t rxData;
static volatile uint8_t statusRequest = 0;

/* Sensor pin assignments */

static GPIO_TypeDef * const sensorPort[4] =
{
    SENSOR_N_GPIO_Port,
    SENSOR_S_GPIO_Port,
    SENSOR_E_GPIO_Port,
    SENSOR_W_GPIO_Port
};

static const uint16_t sensorPin[4] =
{
    SENSOR_N_Pin,
    SENSOR_S_Pin,
    SENSOR_E_Pin,
    SENSOR_W_Pin
};

/* State names for PuTTY */

static const char * const stateName[] =
{
    "NS GREEN",
    "NS YELLOW",
    "ALL RED",
    "EW GREEN",
    "EW YELLOW",
    "ALL RED"
};


/* Send text through UART */

static void UART_Send(const char *text)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)text,
        strlen(text),
        100
    );
}


/* Display system status */

static void ShowStatus(void)
{
    char message[160];

    snprintf(
        message,
        sizeof(message),

        "State: %s | N:%u S:%u E:%u W:%u"
        " | NS wait:%u EW wait:%u\r\n",

        stateName[state],

        (unsigned)((occupied & NORTH) != 0),
        (unsigned)((occupied & SOUTH) != 0),
        (unsigned)((occupied & EAST) != 0),
        (unsigned)((occupied & WEST) != 0),

        (unsigned)((waiting & NS_MASK) != 0),
        (unsigned)((waiting & EW_MASK) != 0)
    );

    UART_Send(message);
}


/* Apply LED outputs */

static void UpdateLights(void)
{
    /* Turn off all green and yellow lights first */

    HAL_GPIO_WritePin(
        NS_GREEN_GPIO_Port, NS_GREEN_Pin,
        GPIO_PIN_RESET);

    HAL_GPIO_WritePin(
        EW_GREEN_GPIO_Port, EW_GREEN_Pin,
        GPIO_PIN_RESET);

    HAL_GPIO_WritePin(
        NS_YELLOW_GPIO_Port, NS_YELLOW_Pin,
        GPIO_PIN_RESET);

    HAL_GPIO_WritePin(
        EW_YELLOW_GPIO_Port, EW_YELLOW_Pin,
        GPIO_PIN_RESET);

    /* Default condition: both directions red */

    HAL_GPIO_WritePin(
        NS_RED_GPIO_Port, NS_RED_Pin,
        GPIO_PIN_SET);

    HAL_GPIO_WritePin(
        EW_RED_GPIO_Port, EW_RED_Pin,
        GPIO_PIN_SET);

    switch (state)
    {
        case NS_GREEN_STATE:

            HAL_GPIO_WritePin(
                NS_RED_GPIO_Port, NS_RED_Pin,
                GPIO_PIN_RESET);

            HAL_GPIO_WritePin(
                NS_GREEN_GPIO_Port, NS_GREEN_Pin,
                GPIO_PIN_SET);

            break;

        case NS_YELLOW_STATE:

            HAL_GPIO_WritePin(
                NS_RED_GPIO_Port, NS_RED_Pin,
                GPIO_PIN_RESET);

            HAL_GPIO_WritePin(
                NS_YELLOW_GPIO_Port, NS_YELLOW_Pin,
                GPIO_PIN_SET);

            break;

        case EW_GREEN_STATE:

            HAL_GPIO_WritePin(
                EW_RED_GPIO_Port, EW_RED_Pin,
                GPIO_PIN_RESET);

            HAL_GPIO_WritePin(
                EW_GREEN_GPIO_Port, EW_GREEN_Pin,
                GPIO_PIN_SET);

            break;

        case EW_YELLOW_STATE:

            HAL_GPIO_WritePin(
                EW_RED_GPIO_Port, EW_RED_Pin,
                GPIO_PIN_RESET);

            HAL_GPIO_WritePin(
                EW_YELLOW_GPIO_Port, EW_YELLOW_Pin,
                GPIO_PIN_SET);

            break;

        default:

            /* Both directions remain red */

            break;
    }
}


/* Change traffic light state */

static void ChangeState(TrafficState next)
{
    state = next;
    stateStart = timerTicks;

    /* Clear requests when their road receives green */

    if (state == NS_GREEN_STATE)
    {
        waiting &= ~NS_MASK;
    }

    if (state == EW_GREEN_STATE)
    {
        waiting &= ~EW_MASK;
    }

    UpdateLights();
    ShowStatus();
}


/* Sample and stabilize the four sensor inputs */

static void ReadSensors(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        uint8_t mask = (uint8_t)(1U << i);

        GPIO_PinState input = HAL_GPIO_ReadPin(
            sensorPort[i],
            sensorPin[i]
        );

        if (input == BEAM_BLOCKED)
        {
            if (sensorCount[i] < SENSOR_SAMPLES)
            {
                sensorCount[i]++;
            }

            if (sensorCount[i] >= SENSOR_SAMPLES)
            {
                occupied |= mask;
            }
        }
        else
        {
            if (sensorCount[i] > 0)
            {
                sensorCount[i]--;
            }

            if (sensorCount[i] == 0)
            {
                occupied &= ~mask;
            }
        }
    }

    /* Remember vehicles that have not received green */

    if (state == NS_GREEN_STATE)
    {
        waiting |= occupied & EW_MASK;
    }
    else if (state == EW_GREEN_STATE)
    {
        waiting |= occupied & NS_MASK;
    }
    else
    {
        waiting |= occupied;
    }
}


/* Main traffic control state machine */

static void TrafficControl(void)
{
    uint32_t elapsed = timerTicks - stateStart;

    switch (state)
    {
        case NS_GREEN_STATE:

            if ((elapsed >= MAX_GREEN) ||

                ((elapsed >= MIN_GREEN) &&
                 (waiting & EW_MASK) &&
                 !(occupied & NS_MASK)))
            {
                ChangeState(NS_YELLOW_STATE);
            }

            break;

        case NS_YELLOW_STATE:

            if (elapsed >= YELLOW_TIME)
            {
                ChangeState(ALL_RED_TO_EW);
            }

            break;

        case ALL_RED_TO_EW:

            if (elapsed >= ALL_RED_TIME)
            {
                ChangeState(EW_GREEN_STATE);
            }

            break;

        case EW_GREEN_STATE:

            if ((elapsed >= MAX_GREEN) ||

                ((elapsed >= MIN_GREEN) &&
                 (waiting & NS_MASK) &&
                 !(occupied & EW_MASK)))
            {
                ChangeState(EW_YELLOW_STATE);
            }

            break;

        case EW_YELLOW_STATE:

            if (elapsed >= YELLOW_TIME)
            {
                ChangeState(ALL_RED_TO_NS);
            }

            break;

        case ALL_RED_TO_NS:

            if (elapsed >= ALL_RED_TIME)
            {
                ChangeState(NS_GREEN_STATE);
            }

            break;
    }
}


/* Application initialization */

void App_Init(void)
{
    UpdateLights();

    HAL_TIM_Base_Start_IT(&htim3);

    HAL_UART_Receive_IT(
        &huart2,
        &rxData,
        1
    );

    UART_Send(
        "\r\n"
        "EENG 3910 Final Project\r\n"
        "Adaptive Traffic Light Controller\r\n"
        "Press S to display system status\r\n"
        "1 = Vehicle detected\r\n"
        "0 = No vehicle detected\r\n\r\n"
    );

    ShowStatus();
}


/* Application main loop */

void App_MainLoop(void)
{
    uint32_t now = timerTicks;

    if (now != lastSample)
    {
        lastSample = now;

        uint8_t previous = occupied;
        uint8_t previousWaiting = waiting;

        ReadSensors();

        if ((occupied != previous) ||
            (waiting != previousWaiting))
        {
            ShowStatus();
        }

        TrafficControl();
    }

    if (statusRequest)
    {
        statusRequest = 0;
        ShowStatus();
    }
}


/* Timer interrupt callback */

void HAL_TIM_PeriodElapsedCallback(
    TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        timerTicks++;
    }
}


/* UART receive interrupt callback */

void HAL_UART_RxCpltCallback(
    UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        if ((rxData == 'S') || (rxData == 's'))
        {
            statusRequest = 1;
        }

        HAL_UART_Receive_IT(
            &huart2,
            &rxData,
            1
        );
    }
}
