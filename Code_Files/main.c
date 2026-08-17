/*=============================================================
  Smart Parking Garage Gate System
  Pin Mapping:
    PF4 SW1 = Driver   OPEN    PF3 = Green LED
    PF0 SW2 = Driver   CLOSE   PF1 = Red   LED
    PE0     = DRIVER OPEN    (TExaS ADC PE1-0)
    PE1     = DRIVER CLOSE
    PB0     = Open  Limit      (TExaS ADC PB1-0)
    PB1     = Close Limit
    PD0     = Obstacle         (TExaS ADC PD1-0)
=============================================================*/

#include "TM4C123GH6PM.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "basic_io.h""
#include <stdint.h>
#include <stdio.h>

/*-------------------------------------------------------------
  Pin Definitions
-------------------------------------------------------------*/
#define GREEN_LED       (1U << 3)   /* PF3 */
#define RED_LED         (1U << 1)   /* PF1 */
#define BTN_DRV_OPEN    (1U << 4)   /* PF4 SW1 */
#define BTN_DRV_CLOSE   (1U << 0)   /* PF0 SW2 */
#define BTN_SEC_OPEN    (1U << 0)   /* PE0     */
#define BTN_SEC_CLOSE   (1U << 1)   /* PE1     */
#define BTN_OPEN_LIMIT  (1U << 0)   /* PB0     */
#define BTN_CLOSE_LIMIT (1U << 1)   /* PB1     */
#define BTN_OBSTACLE    (1U << 0)   /* PD0     */

/*-------------------------------------------------------------
  Gate Events
-------------------------------------------------------------*/
typedef enum {
    DRIVER_OPEN_PRESS,
    DRIVER_OPEN_RELEASE,
    DRIVER_OPEN_AUTO,
    DRIVER_CLOSE_PRESS,
    DRIVER_CLOSE_RELEASE,
    DRIVER_CLOSE_AUTO,
    EVT_SEC_OPEN_PRESS,
    EVT_SEC_OPEN_RELEASE,
    EVT_SEC_OPEN_AUTO,
    EVT_SEC_CLOSE_PRESS,
    EVT_SEC_CLOSE_RELEASE,
    EVT_SEC_CLOSE_AUTO,
    EVT_OPEN_LIMIT,
    EVT_CLOSED_LIMIT,
    EVT_OBSTACLE
} GateEvent_t;

/*-------------------------------------------------------------
  Gate States
-------------------------------------------------------------*/
typedef enum {
    GATE_IDLE_CLOSED,      /* 0 */
    GATE_IDLE_OPEN,        /* 1 */
    GATE_OPENING,          /* 2 */
    GATE_CLOSING,          /* 3 */
    GATE_STOPPED_MIDWAY,   /* 4 */
    GATE_REVERSING         /* 5 */
} GateState_t;

/*-------------------------------------------------------------
  RTOS Handles
-------------------------------------------------------------*/
QueueHandle_t     xEventQueue;
SemaphoreHandle_t xObstacleSem;
SemaphoreHandle_t xStateMutex;

/*-------------------------------------------------------------
  Shared State
-------------------------------------------------------------*/
volatile GateState_t gGateState     = GATE_IDLE_CLOSED;
volatile uint32_t    gObstacleBlock = 0;

/*-------------------------------------------------------------
  TC-19 counters
-------------------------------------------------------------*/
volatile uint32_t gEventsSent     = 0;
volatile uint32_t gEventsReceived = 0;
volatile uint32_t gQueueCount     = 0;

/*-------------------------------------------------------------
  TC-20 counters
-------------------------------------------------------------*/
volatile uint32_t gMutexTakeCount = 0;
volatile uint32_t gRaceViolation  = 0;

/*-------------------------------------------------------------
  TC-21 counters
-------------------------------------------------------------*/
volatile uint32_t gSemGiveCount     = 0;
volatile uint32_t gSemTakeCount     = 0;
volatile uint32_t gObstacleResponse = 0;

/*-------------------------------------------------------------
  Helper: Set LEDs
-------------------------------------------------------------*/
static void setLEDs(uint8_t greenOn, uint8_t redOn) {
    if (greenOn) { GPIOF->DATA |=  GREEN_LED; }
    else         { GPIOF->DATA &= ~GREEN_LED; }
    if (redOn)   { GPIOF->DATA |=  RED_LED;   }
    else         { GPIOF->DATA &= ~RED_LED;   }
}

/*=============================================================
  Hardware Init
=============================================================*/
void Simulation_Init(void) {
    SYSCTL->RCGCGPIO |= (1U<<5)|(1U<<4)|(1U<<3)|(1U<<1);
    while ((SYSCTL->PRGPIO & 0x3A) != 0x3A);

    /* PORT F: PF1 PF3 = LED outputs, PF0 PF4 = switch inputs */
    GPIOF->LOCK = 0x4C4F434B;
    GPIOF->CR   = 0x1F;
    GPIOF->DIR  = 0x0E;
    GPIOF->DEN  = 0x1F;
    GPIOF->PUR  = 0x11;
    GPIOF->DATA &= ~(GREEN_LED | RED_LED);

    /* PORT E: PE0 PE1 = DRIVER panel inputs */
    GPIOE->DIR &= ~0x03;
    GPIOE->DEN |=  0x03;
    GPIOE->PUR |=  0x03;

    /* PORT B: PB0 PB1 = Limit switch inputs */
    GPIOB->DIR &= ~0x03;
    GPIOB->DEN |=  0x03;
    GPIOB->PUR |=  0x03;

    /* PORT D: PD0 = Obstacle input */
    GPIOD->DIR &= ~0x01;
    GPIOD->DEN |=  0x01;
    GPIOD->PUR |=  0x01;
}

void PrintState(GateState_t state) {
    switch(state) {
        case GATE_IDLE_CLOSED:
            vPrintString("STATE = IDLE_CLOSED\r\n");
            break;

        case GATE_IDLE_OPEN:
            vPrintString("STATE = IDLE_OPEN\r\n");
            break;

        case GATE_OPENING:
            vPrintString("STATE = OPENING\r\n");
            break;

        case GATE_CLOSING:
            vPrintString("STATE = CLOSING\r\n");
            break;

        case GATE_STOPPED_MIDWAY:
            vPrintString("STATE = STOPPED_MIDWAY\r\n");
            break;

        case GATE_REVERSING:
            vPrintString("STATE = REVERSING\r\n");
            break;

        default:
            vPrintString("STATE = UNKNOWN\r\n");
            break;
    }
}

/*=============================================================
  TASK 1 — Input Task (Priority 3)
=============================================================*/
void vInputTask(void *pvParameters) {
    uint8_t prev_drvOpen  = 1, prev_drvClose  = 1;
    uint8_t prev_secOpen  = 1, prev_secClose  = 1;
    uint8_t prev_openLim  = 1, prev_closeLim  = 1;
    uint8_t prev_obstacle = 1;
    TickType_t tDrvOpen   = 0, tDrvClose  = 0;
    TickType_t tSecOpen   = 0, tSecClose  = 0;
    uint8_t    cur;
    TickType_t held;
    GateEvent_t evt;

    for (;;) {

        /* -- Driver OPEN PF4 -- */
        cur = (GPIOF->DATA & BTN_DRV_OPEN) ? 1 : 0;
        if (cur != prev_drvOpen) {
            vTaskDelay(pdMS_TO_TICKS(20));
            cur = (GPIOF->DATA & BTN_DRV_OPEN) ? 1 : 0;
            if (cur != prev_drvOpen) {
                if (cur == 0) {
                    evt      = DRIVER_OPEN_PRESS;
                    tDrvOpen = xTaskGetTickCount();
                } else {
                    held = xTaskGetTickCount() - tDrvOpen;
                    evt  = (held < pdMS_TO_TICKS(300))
                           ? DRIVER_OPEN_AUTO
                           : DRIVER_OPEN_RELEASE;
                }
                xQueueSend(xEventQueue, &evt, 0);
                gEventsSent++;
                prev_drvOpen = cur;
            }
        }

        /* -- Driver CLOSE PF0 -- */
        cur = (GPIOF->DATA & BTN_DRV_CLOSE) ? 1 : 0;
        if (cur != prev_drvClose) {
            vTaskDelay(pdMS_TO_TICKS(20));
            cur = (GPIOF->DATA & BTN_DRV_CLOSE) ? 1 : 0;
            if (cur != prev_drvClose) {
                if (cur == 0) {
                    evt       = DRIVER_CLOSE_PRESS;
                    tDrvClose = xTaskGetTickCount();
                } else {
                    held = xTaskGetTickCount() - tDrvClose;
                    evt  = (held < pdMS_TO_TICKS(300))
                           ? DRIVER_CLOSE_AUTO
                           : DRIVER_CLOSE_RELEASE;
                }
                xQueueSend(xEventQueue, &evt, 0);
                gEventsSent++;
                prev_drvClose = cur;
            }
        }

        /* -- DRIVER OPEN PE0 -- */
        cur = (GPIOE->DATA & BTN_SEC_OPEN) ? 1 : 0;
        if (cur != prev_secOpen) {
            vTaskDelay(pdMS_TO_TICKS(20));
            cur = (GPIOE->DATA & BTN_SEC_OPEN) ? 1 : 0;
            if (cur != prev_secOpen) {
                if (cur == 0) {
                    evt      = EVT_SEC_OPEN_PRESS;
                    tSecOpen = xTaskGetTickCount();
                } else {
                    held = xTaskGetTickCount() - tSecOpen;
                    evt  = (held < pdMS_TO_TICKS(300))
                           ? EVT_SEC_OPEN_AUTO
                           : EVT_SEC_OPEN_RELEASE;
                }
                xQueueSend(xEventQueue, &evt, 0);
                gEventsSent++;
                prev_secOpen = cur;
            }
        }

        /* -- DRIVER CLOSE PE1 -- */
        cur = (GPIOE->DATA & BTN_SEC_CLOSE) ? 1 : 0;
        if (cur != prev_secClose) {
            vTaskDelay(pdMS_TO_TICKS(20));
            cur = (GPIOE->DATA & BTN_SEC_CLOSE) ? 1 : 0;
            if (cur != prev_secClose) {
                if (cur == 0) {
                    evt       = EVT_SEC_CLOSE_PRESS;
                    tSecClose = xTaskGetTickCount();
                } else {
                    held = xTaskGetTickCount() - tSecClose;
                    evt  = (held < pdMS_TO_TICKS(300))
                           ? EVT_SEC_CLOSE_AUTO
                           : EVT_SEC_CLOSE_RELEASE;
                }
                xQueueSend(xEventQueue, &evt, 0);
                gEventsSent++;
                prev_secClose = cur;
            }
        }

        /* -- Open Limit PB0 -- */
        cur = (GPIOB->DATA & BTN_OPEN_LIMIT) ? 1 : 0;
        if (cur == 0 && prev_openLim == 1) {
            evt = EVT_OPEN_LIMIT;
            xQueueSend(xEventQueue, &evt, 0);
            gEventsSent++;
        }
        prev_openLim = cur;

        /* -- Close Limit PB1 -- */
        cur = (GPIOB->DATA & BTN_CLOSE_LIMIT) ? 1 : 0;
        if (cur == 0 && prev_closeLim == 1) {
            evt = EVT_CLOSED_LIMIT;
            xQueueSend(xEventQueue, &evt, 0);
            gEventsSent++;
        }
        prev_closeLim = cur;

        /* -- Obstacle PD0 -- */
        cur = (GPIOD->DATA & BTN_OBSTACLE) ? 1 : 0;
        if (cur == 0 && prev_obstacle == 1) {
            evt = EVT_OBSTACLE;
            xQueueSend(xEventQueue, &evt, 0);
            gEventsSent++;
            gSemGiveCount++;
            xSemaphoreGive(xObstacleSem);
        }
        prev_obstacle = cur;

        gQueueCount = (uint32_t)uxQueueMessagesWaiting(xEventQueue);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/*=============================================================
  TASK 2 — Safety Task (Priority 4 = HIGHEST)
=============================================================*/
void vSafetyTask(void *pvParameters) {
    GateState_t current;

    for (;;) {
        xSemaphoreTake(xObstacleSem, portMAX_DELAY);
        gSemTakeCount++;

        xSemaphoreTake(xStateMutex, portMAX_DELAY);
        current = gGateState;
			  PrintState(current);
        xSemaphoreGive(xStateMutex);

        if (current == GATE_CLOSING) {
            gObstacleBlock = 1;

            xSemaphoreTake(xStateMutex, portMAX_DELAY);
            gGateState = GATE_REVERSING;
					  PrintState(gGateState);
            xSemaphoreGive(xStateMutex);
            setLEDs(1, 0);

            vTaskDelay(pdMS_TO_TICKS(500));

            xSemaphoreTake(xStateMutex, portMAX_DELAY);
            gGateState = GATE_STOPPED_MIDWAY;
					  PrintState(gGateState);
            xSemaphoreGive(xStateMutex);
            setLEDs(0, 0);

            gObstacleBlock    = 0;
            gObstacleResponse = 1;
        }
        /* TC-09: not CLOSING — ignored */
    }
}

/*=============================================================
  TASK 3 — Gate Control Task (Priority 2 = MEDIUM)
=============================================================*/
void vGateControlTask(void *pvParameters) {
    GateEvent_t evt;
    GateState_t s;
    GateState_t stateBeforeMutex;
    uint8_t drvOpenHeld  = 0;
    uint8_t drvCloseHeld = 0;
    uint8_t secOpenHeld  = 0;
    uint8_t secCloseHeld = 0;
    uint8_t autoMode     = 0;
    uint8_t secInitiated = 0; /* 1 = DRIVER started current motion */

    for (;;) {
        if (xQueueReceive(xEventQueue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        gEventsReceived++;
        stateBeforeMutex = gGateState;

        xSemaphoreTake(xStateMutex, portMAX_DELAY);
        gMutexTakeCount++;
        s = gGateState;

        if (stateBeforeMutex != s) {
            gRaceViolation++;
        }

        switch (evt) {

        /* ------------------------------------------------
           AUTO MODE — tap < 300ms
           TC-04 TC-05 TC-06
        ------------------------------------------------ */

        case DRIVER_OPEN_AUTO:
            drvOpenHeld = 0;
            /* FIX-2: Driver auto ignored if DRIVER is active */
            if (secCloseHeld)  { break; }
            if (secInitiated)  { break; }
            if (s != GATE_IDLE_OPEN && s != GATE_OPENING) {
                gGateState   = GATE_OPENING;
							  PrintState(gGateState);
                autoMode     = 1;
                secInitiated = 0;
                setLEDs(1, 0);
            }
            break;

        case EVT_SEC_OPEN_AUTO:
            /* FIX-7: Clear stale opposite flags before switching */
            secOpenHeld  = 0;
            secCloseHeld = 0;   /* cancel DRIVER CLOSE */
            drvCloseHeld = 0;   /* cancel Driver CLOSE   */
            secInitiated = 1;   /* DRIVER now in control */
            if (s != GATE_IDLE_OPEN && s != GATE_OPENING) {
                gGateState = GATE_OPENING;
							  PrintState(gGateState);
                autoMode   = 1;
                setLEDs(1, 0);
            }
            break;

        case DRIVER_CLOSE_AUTO:
            drvCloseHeld = 0;
            /* FIX-4: Driver auto ignored if DRIVER is active */
            if (secOpenHeld)   { break; }
            if (secInitiated)  { break; }
            if (gObstacleBlock){ break; }
            if (s != GATE_IDLE_CLOSED && s != GATE_CLOSING) {
                gGateState   = GATE_CLOSING;
                PrintState(gGateState);
							  autoMode     = 1;
                secInitiated = 0;
                setLEDs(0, 1);
            }
            break;

        case EVT_SEC_CLOSE_AUTO:
            /* FIX-8: Clear stale opposite flags before switching */
            secCloseHeld = 0;
            secOpenHeld  = 0;   /* cancel DRIVER OPEN */
            drvOpenHeld  = 0;   /* cancel Driver OPEN   */
            secInitiated = 1;   /* DRIVER now in control */
            if (gObstacleBlock) { break; }
            if (s != GATE_IDLE_CLOSED && s != GATE_CLOSING) {
                gGateState = GATE_CLOSING;
							  PrintState(gGateState); 
                autoMode   = 1;
                setLEDs(0, 1);
            }
            break;

        /* ------------------------------------------------
           MANUAL PRESS
           TC-01 TC-02 TC-03 TC-13 TC-14 TC-15 TC-16
        ------------------------------------------------ */

        case DRIVER_OPEN_PRESS:
            drvOpenHeld = 1;
            /* TC-15: Driver same-panel conflict */
            if (drvCloseHeld) {
                gGateState   = GATE_STOPPED_MIDWAY;
                autoMode     = 0;
                secInitiated = 0;
                setLEDs(0, 0);
                break;
            }
            /* FIX-1 + TC-14: DRIVER CLOSE active — Driver OPEN ignored */
            if (secCloseHeld)  { break; }
            if (secInitiated)  { break; }
            if (s != GATE_IDLE_OPEN && s != GATE_OPENING) {
                gGateState   = GATE_OPENING;
                PrintState(gGateState); 
  							autoMode     = 0;
                secInitiated = 0;
                setLEDs(1, 0);
            }
            break;

        case EVT_SEC_OPEN_PRESS:
            /* FIX-5: Clear opposite flags so switching works */
            secOpenHeld  = 1;
            secCloseHeld = 0;   /* cancel DRIVER CLOSE */
            drvCloseHeld = 0;   /* cancel Driver CLOSE   */
            secInitiated = 1;
            autoMode     = 0;
            /* TC-13: DRIVER OPEN always overrides Driver CLOSE */
            gGateState = GATE_OPENING;
				    PrintState(gGateState); 
            setLEDs(1, 0);
            break;

        case DRIVER_CLOSE_PRESS:
            drvCloseHeld = 1;
            /* TC-15: Driver same-panel conflict */
            if (drvOpenHeld) {
                gGateState   = GATE_STOPPED_MIDWAY;
							  PrintState(gGateState); 
                autoMode     = 0;
                secInitiated = 0;
                setLEDs(0, 0);
                break;
            }
            /* FIX-3: DRIVER OPEN or DRIVER auto active — ignore */
            if (secOpenHeld)   { break; }
            if (secInitiated)  { break; }
            if (gObstacleBlock){ break; }
            if (s != GATE_IDLE_CLOSED && s != GATE_CLOSING) {
                gGateState   = GATE_CLOSING;
							  PrintState(gGateState);
                autoMode     = 0;
                secInitiated = 0;
                setLEDs(0, 1);
            }
            break;

        case EVT_SEC_CLOSE_PRESS:
            /* FIX-6: Clear opposite flags so switching works */
            secCloseHeld = 1;
            secOpenHeld  = 0;   /* cancel DRIVER OPEN */
            drvOpenHeld  = 0;   /* cancel Driver OPEN   */
            secInitiated = 1;
            autoMode     = 0;
            if (gObstacleBlock) { break; }
            /* TC-14: DRIVER CLOSE overrides Driver OPEN */
            gGateState = GATE_CLOSING;
						PrintState(gGateState);  
            setLEDs(0, 1);
            break;

        /* ------------------------------------------------
           MANUAL RELEASE
           TC-01 TC-02 TC-03
        ------------------------------------------------ */

        case DRIVER_OPEN_RELEASE:
            drvOpenHeld = 0;
            /* Only stop if manual mode and DRIVER not holding */
            if (!autoMode && !secOpenHeld
                && gGateState == GATE_OPENING) {
                gGateState   = GATE_STOPPED_MIDWAY;
								PrintState(gGateState);
                secInitiated = 0;
                setLEDs(0, 0);
            }
            break;

        case EVT_SEC_OPEN_RELEASE:
            secOpenHeld = 0;
            if (!autoMode && !drvOpenHeld
                && gGateState == GATE_OPENING) {
                gGateState   = GATE_STOPPED_MIDWAY;
								PrintState(gGateState);	
                secInitiated = 0;
                setLEDs(0, 0);
            }
            break;

        case DRIVER_CLOSE_RELEASE:
            drvCloseHeld = 0;
            if (!autoMode && !secCloseHeld
                && gGateState == GATE_CLOSING) {
                gGateState   = GATE_STOPPED_MIDWAY;
								PrintState(gGateState);	
                secInitiated = 0;
                setLEDs(0, 0);
            }
            break;

        case EVT_SEC_CLOSE_RELEASE:
            secCloseHeld = 0;
            if (!autoMode && !drvCloseHeld
                && gGateState == GATE_CLOSING) {
                gGateState   = GATE_STOPPED_MIDWAY;
								PrintState(gGateState);
                secInitiated = 0;
                setLEDs(0, 0);
            }
            break;

        /* ------------------------------------------------
           LIMIT SWITCHES
           TC-10 TC-11 TC-12
        ------------------------------------------------ */

        case EVT_OPEN_LIMIT:
            /* TC-10: stops OPENING -> IDLE_OPEN               */
            /* TC-12: ignored if gate not opening              */
            if (gGateState == GATE_OPENING) {
                gGateState   = GATE_IDLE_OPEN;
							  PrintState(gGateState);
                autoMode     = 0;
                secInitiated = 0;
                drvOpenHeld  = 0;
                secOpenHeld  = 0;
                setLEDs(0, 0);
            }
            break;

        case EVT_CLOSED_LIMIT:
            /* TC-11: stops CLOSING -> IDLE_CLOSED             */
            /* TC-12: ignored if gate not closing              */
            if (gGateState == GATE_CLOSING) {
                gGateState   = GATE_IDLE_CLOSED;
							  PrintState(gGateState);
                autoMode     = 0;
                secInitiated = 0;
                drvCloseHeld = 0;
                secCloseHeld = 0;
                setLEDs(0, 0);
            }
            break;

        /* Safety Task handles via semaphore */
        case EVT_OBSTACLE:
            secInitiated = 0;
            break;

        default:
            break;
        }

        xSemaphoreGive(xStateMutex);
    }
}

/*=============================================================
  TASK 4 — LED Task (Priority 2 = MEDIUM)
  TC-20: every gGateState read protected by xStateMutex
=============================================================*/
void vLEDTask(void *pvParameters) {
    GateState_t lastState = GATE_IDLE_CLOSED;
    GateState_t current;

    for (;;) {
        xSemaphoreTake(xStateMutex, portMAX_DELAY);
        current = gGateState;
        xSemaphoreGive(xStateMutex);

        if (current != lastState) {
            switch (current) {
                case GATE_OPENING:
                case GATE_REVERSING:  setLEDs(1, 0); break;
                case GATE_CLOSING:    setLEDs(0, 1); break;
                default:               setLEDs(0, 0); break;
            }
            lastState = current;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/*=============================================================
  MAIN
=============================================================*/
int main(void) {
    Simulation_Init();

    xEventQueue  = xQueueCreate(10, sizeof(GateEvent_t));
    xObstacleSem = xSemaphoreCreateBinary();
    xStateMutex  = xSemaphoreCreateMutex();

    if (!xEventQueue || !xObstacleSem || !xStateMutex) {
        while(1);
    }

    xTaskCreate(vSafetyTask,      "Safety",   128, NULL, 4, NULL);
    xTaskCreate(vInputTask,       "Input",    256, NULL, 3, NULL);
    xTaskCreate(vGateControlTask, "GateCtrl", 256, NULL, 2, NULL);
    xTaskCreate(vLEDTask,         "LED",      128, NULL, 2, NULL);

    vTaskStartScheduler();
    for (;;);
}