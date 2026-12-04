#include <initializer_list>
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "hardware/adc.h"

static void entrada(uint p) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_pull_up(p); }

void setup() {
  Serial.begin(115200);
  for (uint p : {2u, 3u, 4u}) entrada(p);
  adc_init(); adc_gpio_init(26);
}

void loop() {
  // nivel de las lineas I2C sin pull-up interno
  for (uint p : {6u, 7u}) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_disable_pulls(p); }
  delay(5);
  int sda = gpio_get(6), scl = gpio_get(7);
  i2c_init(i2c1, 50000);
  for (uint p : {6u, 7u}) { gpio_set_function(p, GPIO_FUNC_I2C); gpio_pull_up(p); }
  delay(5);
  Serial.printf("SDA=%d SCL=%d | I2C:", sda, scl);
  for (int a = 8; a < 0x78; a++) {
    uint8_t b;
    if (i2c_read_timeout_us(i2c1, a, &b, 1, false, 3000) >= 0) Serial.printf(" 0x%02X", a);
  }
  i2c_deinit(i2c1);
  adc_select_input(0);
  Serial.printf(" | GP2=%d GP3=%d GP4=%d | pot=%u\n", gpio_get(2), gpio_get(3), gpio_get(4), adc_read());
  delay(700);
}
