/*
 * button.c
 *
 *  Created on: Aug 8, 2019
 *      Author: fishi
 */

#include "main.h"

uint8_t volatile buttonPressed;
static volatile uint16_t g_pendingButtonMask = 0;
#define DEBOUNCE_MS   25
#define NUM_BUTTONS (sizeof(buttonTable) / sizeof(buttonTable[0]))
static volatile uint16_t g_pendingMask[4] = {0, 0, 0, 0};  // P2, P3, P4, P5
typedef void (*ButtonHandler_t)(void);
extern uint8_t encoderCWCount, encoderCCWCount;
extern uint8_t txKeyState;
extern uint8_t keyStateChanged;

static void handle_menu_button(void);
static void handle_dit_key(void);
static void handle_dah_key(void);
static void handle_encoder_a(void);
static void handle_encoder_switch(void);
static void handle_memory_button(void);
static void handle_txmode_button(void);
static void handle_band_select_button(void);
static void handle_mute_button(void);
static void handle_filter_select_button(void);
static void handle_rxmode_button(void);
static void handle_digit_select_button(void);
static void handle_spot_button(void);
static void handle_straight_key_button(void);


typedef struct {
    uint8_t          port;       // driverlib port macro, e.g. GPIO_PORT_P2
    uint8_t          portIndex;  // index into g_pendingMask[]: 0=P2, 1=P3, 2=P4, 3=P5
    uint16_t         pin;        // GPIO_PINx
    ButtonHandler_t  handler;    // function to call on confirmed press
} ButtonConfig_t;

static const ButtonConfig_t buttonTable[] = {
    { GPIO_PORT_P4, 2, GPIO_PIN0, handle_menu_button  },
    { GPIO_PORT_P4, 2, GPIO_PIN1, handle_dit_key  },
    { GPIO_PORT_P4, 2, GPIO_PIN2, handle_dah_key  },
    { GPIO_PORT_P4, 2, GPIO_PIN5, handle_encoder_a  },
    { GPIO_PORT_P4, 2, GPIO_PIN6, handle_encoder_switch  },
    { GPIO_PORT_P5, 3, GPIO_PIN2, handle_memory_button  },
    { GPIO_PORT_P5, 3, GPIO_PIN7, handle_txmode_button  },
    { GPIO_PORT_P3, 1, GPIO_PIN1, handle_band_select_button  },
    { GPIO_PORT_P3, 1, GPIO_PIN3, handle_mute_button  },
    { GPIO_PORT_P3, 1, GPIO_PIN4, handle_filter_select_button  },
    { GPIO_PORT_P3, 1, GPIO_PIN7, handle_rxmode_button  },
    { GPIO_PORT_P2, 0, GPIO_PIN3, handle_digit_select_button  },
    { GPIO_PORT_P2, 0, GPIO_PIN4, handle_spot_button  },
    { GPIO_PORT_P2, 0, GPIO_PIN7, handle_straight_key_button  },
};

void startDebounceTimer(void)
{
    uint16_t compareValue = (uint16_t)(DEBOUNCE_MS * 32.768);

    Timer_A_stop(TIMER_A1_BASE);   // reclaim TA1 - safe per your timing guarantee

    Timer_A_initContinuousModeParam initContParam = {0};
    initContParam.clockSource              = TIMER_A_CLOCKSOURCE_ACLK;
    initContParam.clockSourceDivider       = TIMER_A_CLOCKSOURCE_DIVIDER_1;
    initContParam.timerInterruptEnable_TAIE = TIMER_A_TAIE_INTERRUPT_DISABLE;
    initContParam.timerClear               = TIMER_A_DO_CLEAR;
    initContParam.startTimer               = false;
    Timer_A_initContinuousMode(TIMER_A1_BASE, &initContParam);

    Timer_A_clearCaptureCompareInterrupt(TIMER_A1_BASE, TIMER_A_CAPTURECOMPARE_REGISTER_1);

    Timer_A_initCompareModeParam initCompParam = {0};
    initCompParam.compareRegister        = TIMER_A_CAPTURECOMPARE_REGISTER_1;
    initCompParam.compareInterruptEnable = TIMER_A_CAPTURECOMPARE_INTERRUPT_ENABLE;
    initCompParam.compareOutputMode      = TIMER_A_OUTPUTMODE_OUTBITVALUE;
    initCompParam.compareValue           = compareValue;
    Timer_A_initCompareMode(TIMER_A1_BASE, &initCompParam);

    Timer_A_startCounter(TIMER_A1_BASE, TIMER_A_CONTINUOUS_MODE);
}

static void ButtonPort_ISR_Common(uint8_t port, uint8_t portIndex)
{
    uint16_t status = GPIO_getInterruptStatus(port, 0xFFFF);

    if (status)
    {
        GPIO_disableInterrupt(port, status);
        GPIO_clearInterrupt(port, status);
        g_pendingMask[portIndex] |= status;

        startDebounceTimer();   // (re)start the shared TA1/CCR1 debounce window
    }
}

#pragma vector = PORT2_VECTOR
__interrupt void PORT2_ISR(void) { ButtonPort_ISR_Common(GPIO_PORT_P2, 0); }

#pragma vector = PORT3_VECTOR
__interrupt void PORT3_ISR(void) { ButtonPort_ISR_Common(GPIO_PORT_P3, 1); }

#pragma vector = PORT4_VECTOR
__interrupt void PORT4_ISR(void) { ButtonPort_ISR_Common(GPIO_PORT_P4, 2); }

#pragma vector = PORT5_VECTOR
__interrupt void PORT5_ISR(void) { ButtonPort_ISR_Common(GPIO_PORT_P5, 3); }

#if defined(__TI_COMPILER_VERSION__) || defined(__IAR_SYSTEMS_ICC__)
#pragma vector=TIMER1_A1_VECTOR
__interrupt
#elif defined(__GNUC__)
__attribute__((interrupt(TIMER1_A1_VECTOR)))
#endif
void TIMER1_A1_ISR(void)
{
    switch (__even_in_range(TA1IV, TA1IV_TAIFG))
    {
        case TA1IV_TACCR1:   // debounce timeout
        {
            Timer_A_stop(TIMER_A1_BASE);
            Timer_A_clearCaptureCompareInterrupt(TIMER_A1_BASE, TIMER_A_CAPTURECOMPARE_REGISTER_1);
            Timer_A_disableCaptureCompareInterrupt(TIMER_A1_BASE, TIMER_A_CAPTURECOMPARE_REGISTER_1);

            uint8_t i;
            for (i = 0; i < NUM_BUTTONS; i++)
            {
                const ButtonConfig_t *btn = &buttonTable[i];

                if (g_pendingMask[btn->portIndex] & btn->pin)
                {
                    if (GPIO_getInputPinValue(btn->port, btn->pin) == GPIO_INPUT_PIN_LOW)
                        btn->handler();

                    GPIO_clearInterrupt(btn->port, btn->pin);
                    GPIO_enableInterrupt(btn->port, btn->pin);
                }
            }

            g_pendingMask[0] = 0;
            g_pendingMask[1] = 0;
            g_pendingMask[2] = 0;
            g_pendingMask[3] = 0;
            break;
        }

        default:
            break;
    }
}

static void handle_menu_button(void)
{
    buttonPressed = BTN_PRESSED_MENU;
}
static void handle_dit_key(void)
{
    buttonPressed = BTN_PRESSED_DIT;
}
static void handle_dah_key(void)
{
    buttonPressed = BTN_PRESSED_DAH;
}
static void handle_encoder_a(void)
{
    if (GPIO_getInputPinValue(ENCODER_A) != GPIO_getInputPinValue(ENCODER_B))
    {
        encoderCWCount++;
    } else {
        encoderCCWCount++;
    }
    // now toggle interrupt edge
    P4IES ^= BIT5;
}
static void handle_encoder_switch(void)
{
    buttonPressed = BTN_PRESSED_ENCODER;
}
static void handle_memory_button(void)
{
    buttonPressed = BTN_PRESSED_MEMORY;
}
static void handle_txmode_button(void)
{
    buttonPressed = BTN_PRESSED_TXMODE;
}
static void handle_band_select_button(void)
{
    buttonPressed = BTN_PRESSED_BAND_SELECT;
}
static void handle_mute_button(void)
{
    buttonPressed = BTN_PRESSED_MUTE;
}
static void handle_filter_select_button(void)
{
    buttonPressed = BTN_PRESSED_FILTER_SELECT;
}
static void handle_rxmode_button(void)
{
    buttonPressed = BTN_PRESSED_RXMODE;
}
static void handle_digit_select_button(void)
{
    buttonPressed = BTN_PRESSED_DIGIT_SELECT;
}
static void handle_spot_button(void)
{
    buttonPressed = BTN_PRESSED_SPOT;
    P2IES ^= BIT4;  // change interrupt edge to detect when key has been pressed/released
}
static void handle_straight_key_button(void)
{
    keyStateChanged = 1;
    if (txKeyState == TX_KEY_UP)
    {
        // key must have been pressed
        txKeyState = TX_KEY_DOWN;  // to indicate key down
        P2IES ^= BIT7;  // change interrupt edge to detect when key has been released
    }
    else
    {
        // key was released
        txKeyState = TX_KEY_UP;  // to indicate key up
        P2IES ^= BIT7;  // change interrupt edge to detect when key has been pressed
    }

}

