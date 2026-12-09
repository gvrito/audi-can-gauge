#include "acceleration_timer.h"

#include "esp_timer.h"
#include "ui.h"

#include <stdio.h>

typedef enum {
    TIMER_WAITING_FOR_STOP,
    TIMER_READY,
    TIMER_RUNNING,
    TIMER_COMPLETE
} acceleration_timer_state_t;

static acceleration_timer_state_t timer_state = TIMER_WAITING_FOR_STOP;
static bool timer_armed;
static bool speed_signal_lost;
static int64_t timer_start_us;
static int64_t timer_elapsed_us;

void acceleration_timer_update(bool speed_valid, float speed_kph)
{
    const int64_t now_us = esp_timer_get_time();

    // A valid stop arms the timer. Losing speed while timing cancels that run.
    if (!speed_valid) {
        if (timer_state == TIMER_RUNNING) {
            timer_state = TIMER_WAITING_FOR_STOP;
            timer_armed = false;
            timer_elapsed_us = 0;
            speed_signal_lost = true;
        } else if (timer_state != TIMER_COMPLETE) {
            timer_state = TIMER_WAITING_FOR_STOP;
            timer_armed = false;
        }
    } else if (timer_state == TIMER_WAITING_FOR_STOP) {
        speed_signal_lost = false;
        if (speed_kph < 1.0f) {
            timer_state = TIMER_READY;
            timer_armed = true;
        }
    } else if (timer_state == TIMER_READY) {
        speed_signal_lost = false;
        if (timer_armed && speed_kph >= 1.0f) {
            timer_start_us = now_us;
            timer_state = TIMER_RUNNING;
            timer_armed = false;
        }
    } else if (timer_state == TIMER_RUNNING) {
        speed_signal_lost = false;
        if (speed_kph >= 100.0f) {
            timer_elapsed_us = now_us - timer_start_us;
            timer_state = TIMER_COMPLETE;
        } else if (speed_kph < 1.0f) {
            timer_state = TIMER_READY;
            timer_armed = true;
            timer_elapsed_us = 0;
        }
    } else if (timer_state == TIMER_COMPLETE) {
        speed_signal_lost = false;
        // Keep the result visible until the vehicle stops and starts again.
        if (speed_kph < 1.0f) {
            timer_armed = true;
        } else if (timer_armed) {
            timer_start_us = now_us;
            timer_state = TIMER_RUNNING;
            timer_armed = false;
        }
    }

    char elapsed_text[16] = "--.--";
    char status_text[32];
    char speed_text[32];

    if (speed_valid) {
        snprintf(speed_text, sizeof(speed_text), "SPEED %.1f KM/H", speed_kph);
    } else {
        snprintf(speed_text, sizeof(speed_text), "SPEED --.- KM/H");
    }

    switch (timer_state) {
        case TIMER_WAITING_FOR_STOP:
            snprintf(status_text, sizeof(status_text),
                     speed_valid ? "STOP TO ARM" : "WAITING FOR SPEED");
            break;
        case TIMER_READY:
            snprintf(status_text, sizeof(status_text), "READY - ACCELERATE");
            break;
        case TIMER_RUNNING:
            timer_elapsed_us = now_us - timer_start_us;
            snprintf(elapsed_text, sizeof(elapsed_text), "%.2f",
                     (double)timer_elapsed_us / 1000000.0);
            snprintf(status_text, sizeof(status_text), "TIMING...");
            break;
        case TIMER_COMPLETE:
            snprintf(elapsed_text, sizeof(elapsed_text), "%.2f",
                     (double)timer_elapsed_us / 1000000.0);
            snprintf(status_text, sizeof(status_text),
                     timer_armed ? "100 KM/H - RE-ARMED" : "100 KM/H - RESULT");
            break;
    }

    if (!speed_valid && timer_state != TIMER_COMPLETE) {
        snprintf(status_text, sizeof(status_text), "%s",
                 speed_signal_lost ? "SPEED SIGNAL LOST" : "WAITING FOR SPEED");
    }

    ui_set_accel_timer(elapsed_text, status_text, speed_text);
}
