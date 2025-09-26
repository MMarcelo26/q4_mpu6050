#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include <math.h>

#include "ssd1306.h"
#include "mpu6050_i2c.h"

#define I2C_PORT_OLED   i2c1
#define I2C_SDA_OLED    14
#define I2C_SCL_OLED    15
#define SERVO_PIN       2

#define WRAP_VALUE      19999

#define PULSE_MIN       600   //(aprox. 10 graus)
#define PULSE_MAX       2400  //(aprox. 170 graus)

#define ANGULO_ALERTA   45.0f

long map(long x, long in_min, long in_max, long out_min, long out_max);
void set_servo_position(uint slice_num, uint channel, int pulse_width);

int main() {
    int16_t accel[3], gyro[3], temp;
    float angulo_inclinacao;

    stdio_init_all();
    sleep_ms(1000);

    i2c_init(I2C_PORT_OLED, 400 * 1000);
    gpio_set_function(I2C_SDA_OLED, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_OLED, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_OLED);
    gpio_pull_up(I2C_SCL_OLED);

    mpu6050_setup_i2c();
    mpu6050_set_accel_range(0);

    gpio_set_function(SERVO_PIN, GPIO_FUNC_PWM);
    uint slice_num = pwm_gpio_to_slice_num(SERVO_PIN);
    uint channel = pwm_gpio_to_channel(SERVO_PIN);
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, 125.0f);
    pwm_config_set_wrap(&config, WRAP_VALUE);
    pwm_init(slice_num, &config, true);
    set_servo_position(slice_num, channel, (PULSE_MIN + PULSE_MAX) / 2);

    ssd1306_init(I2C_PORT_OLED);

    if (!mpu6050_test()) {
        ssd1306_clear();
        ssd1306_draw_string(0, 20, "Falha no MPU6050!");
        ssd1306_show();
        while (true);
    }

    ssd1306_clear();
    ssd1306_draw_string(20, 10, "Inicializado!");
    ssd1306_show();
    sleep_ms(1500);

    while (true) {
        mpu6050_read_raw(accel, gyro, &temp);

        float accel_g[3];
        accel_g[0] = accel[0] / ACCEL_SENS_2G;
        accel_g[1] = accel[1] / ACCEL_SENS_2G;
        accel_g[2] = accel[2] / ACCEL_SENS_2G;

        angulo_inclinacao = atan2(accel_g[1], accel_g[2]) * (180.0 / M_PI);
        int servo_pulse_value = map(angulo_inclinacao, -90, 90, PULSE_MIN, PULSE_MAX);
        set_servo_position(slice_num, channel, servo_pulse_value);

        char buffer[30];
        ssd1306_clear();
        
        ssd1306_draw_string(0, 5, "Monitor de Inclinacao");
        snprintf(buffer, sizeof(buffer), "Angulo: %.1f", angulo_inclinacao);
        ssd1306_draw_string(0, 25, buffer);
        
        //Desafio
        if (fabs(angulo_inclinacao) > ANGULO_ALERTA) {
            ssd1306_draw_string(37, 50, "ALERTA!");
        } else {
            ssd1306_draw_string(35, 50, "Status: OK");
        }

        ssd1306_show();

        printf("Angulo: %.1f graus, Pulso do Servo: %d us\n", angulo_inclinacao, servo_pulse_value);
        sleep_ms(50);
    }
}

long map(long x, long in_min, long in_max, long out_min, long out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void set_servo_position(uint slice_num, uint channel, int pulse_width) {
    if (pulse_width < PULSE_MIN) {
        pulse_width = PULSE_MIN;
    } else if (pulse_width > PULSE_MAX) {
        pulse_width = PULSE_MAX;
    }
    pwm_set_chan_level(slice_num, channel, pulse_width);
}