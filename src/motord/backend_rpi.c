/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Raspberry Pi DRV8833 backend (e.g. Pimoroni Trilobot), using the QNX
 * rpi_gpio resource manager client library from
 * https://github.com/qnx/Raspberry-Pi-Hardware-Component-Samples
 * Pin-out follows that repo's motor-controller sample.
 *
 * Every rpi_gpio_*() call is itself a MsgSend() to the GPIO resource
 * manager. Because QNX propagates the sender's priority along the message
 * chain, an emergency stop issued by vigild (priority 60) is serviced by
 * motord *and* by the GPIO manager at priority 60 - ahead of the AI and
 * any background load.
 */
#ifdef VIGIL_HAVE_RPI_GPIO
#include <stdio.h>
#include "rpi_gpio.h"
#include "backend.h"

#define MOTOR_EN_PIN  18   /* DRV8833 nSLEEP, hardware PWM  */
#define MOTOR_RP_PIN  10   /* right forward (AIN1)          */
#define MOTOR_RN_PIN   9   /* right reverse (AIN2)          */
#define MOTOR_LP_PIN   8   /* left  (BIN1), wired reversed  */
#define MOTOR_LN_PIN  11   /* left  (BIN2)                  */
#define PWM_FREQ_HZ 1000

enum { MODE_DRIVE, MODE_COAST, MODE_BRAKE };
static float g_cmd;
static int g_mode = MODE_BRAKE;

static int dir_forward(void)
{
    int rc = 0;
    rc |= rpi_gpio_output(MOTOR_RP_PIN, GPIO_HIGH);
    rc |= rpi_gpio_output(MOTOR_RN_PIN, GPIO_LOW);
    rc |= rpi_gpio_output(MOTOR_LP_PIN, GPIO_LOW);
    rc |= rpi_gpio_output(MOTOR_LN_PIN, GPIO_HIGH);
    return rc;
}

static int dir_brake(void)
{
    /* DRV8833: both inputs high = short brake (slow decay). */
    int rc = 0;
    rc |= rpi_gpio_output(MOTOR_RP_PIN, GPIO_HIGH);
    rc |= rpi_gpio_output(MOTOR_RN_PIN, GPIO_HIGH);
    rc |= rpi_gpio_output(MOTOR_LP_PIN, GPIO_HIGH);
    rc |= rpi_gpio_output(MOTOR_LN_PIN, GPIO_HIGH);
    return rc;
}

static int rpi_init(void)
{
    if (rpi_gpio_setup(MOTOR_EN_PIN, GPIO_OUT) ||
        rpi_gpio_setup_pwm(MOTOR_EN_PIN, PWM_FREQ_HZ, GPIO_PWM_MODE_MS) ||
        rpi_gpio_set_pwm_duty_cycle(MOTOR_EN_PIN, 0.0f)) {
        fprintf(stderr, "motord/rpi: PWM setup on GPIO%d failed\n", MOTOR_EN_PIN);
        return -1;
    }
    if (rpi_gpio_setup(MOTOR_RP_PIN, GPIO_OUT) || rpi_gpio_setup(MOTOR_RN_PIN, GPIO_OUT) ||
        rpi_gpio_setup(MOTOR_LP_PIN, GPIO_OUT) || rpi_gpio_setup(MOTOR_LN_PIN, GPIO_OUT)) {
        fprintf(stderr, "motord/rpi: direction pin setup failed\n");
        return -1;
    }
    return dir_brake();
}

static int rpi_apply(float speed, int brake, uint64_t now)
{
    (void)now;
    int rc = 0;
    int mode = brake ? MODE_BRAKE : (speed <= 0.0f ? MODE_COAST : MODE_DRIVE);

    if (mode != MODE_DRIVE) {
        if (mode != g_mode) {
            /* Cut the drive first, then short (brake) or release (coast). */
            rc |= rpi_gpio_set_pwm_duty_cycle(MOTOR_EN_PIN, 0.0f);
            rc |= dir_brake();
            if (mode == MODE_BRAKE) {
                /* nSLEEP high + both inputs high = active short brake */
                rc |= rpi_gpio_set_pwm_duty_cycle(MOTOR_EN_PIN, 100.0f);
            }
            g_mode = mode;
        }
        g_cmd = 0.0f;
        return rc ? -1 : 0;
    }
    if (g_mode != MODE_DRIVE) {
        rc |= rpi_gpio_set_pwm_duty_cycle(MOTOR_EN_PIN, 0.0f);
        rc |= dir_forward();
        g_mode = MODE_DRIVE;
        g_cmd = 0.0f;
    }
    if (speed > 1.0f) speed = 1.0f;
    if (speed != g_cmd) {
        rc |= rpi_gpio_set_pwm_duty_cycle(MOTOR_EN_PIN, speed * 100.0f);
        g_cmd = speed;
    }
    return rc ? -1 : 0;
}

static float rpi_applied(uint64_t now)
{
    (void)now;
    return g_mode == MODE_DRIVE ? g_cmd : 0.0f;   /* no wheel encoders: report the command */
}

static void rpi_shutdown(void)
{
    rpi_gpio_set_pwm_duty_cycle(MOTOR_EN_PIN, 0.0f);
    dir_brake();
    rpi_gpio_cleanup();
}

const motor_backend_t motor_backend_rpi = {
    "rpi-drv8833", rpi_init, rpi_apply, rpi_applied, rpi_shutdown
};
#endif /* VIGIL_HAVE_RPI_GPIO */
