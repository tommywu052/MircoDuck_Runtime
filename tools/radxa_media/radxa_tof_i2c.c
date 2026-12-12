// SPDX-License-Identifier: GPL-2.0
/* Dedicated open-drain I2C adapter for Robot HAT on Radxa ZERO 3W.
 * IO4/5: SDA116 (pin7), SCL107 (pin29); unbind hardware i2c5 first.
 * IO8/9: SDA150 (pin24), SCL149 (pin21); both must be unclaimed.
 * Does not access motor/IMU/audio GPIOs. Uses the standard bit algorithm.
 */
#include <linux/module.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>
#include <linux/jiffies.h>
#include <linux/delay.h>

static int sda = 116, scl = 107, bus_number = 9, delay_us = 10;
module_param(sda, int, 0444);
module_param(scl, int, 0444);
module_param(bus_number, int, 0444);
module_param(delay_us, int, 0444);

/* Explicit direction changes provide open drain even on legacy GPIO APIs. */
static void set_sda(void *data, int value)
{
    if (value) gpio_direction_input(sda);
    else gpio_direction_output(sda, 0);
}
static void set_scl(void *data, int value)
{
    if (value) gpio_direction_input(scl);
    else gpio_direction_output(scl, 0);
}
static int get_sda(void *data) { return gpio_get_value(sda); }
static int get_scl(void *data) { return gpio_get_value(scl); }

static struct i2c_algo_bit_data bit = {
    .setsda = set_sda, .setscl = set_scl,
    .getsda = get_sda, .getscl = get_scl,
    .timeout = HZ / 5,
};
static struct i2c_adapter adapter = {
    .owner = THIS_MODULE,
    .name = "Robot HAT dedicated GPIO I2C",
    .algo_data = &bit,
};

static int __init tof_i2c_init(void)
{
    int ret, i;
    if (!((sda == 116 && scl == 107) || (sda == 150 && scl == 149)) ||
        bus_number < 6 || delay_us < 5 || delay_us > 50)
        return -EINVAL;
    ret = gpio_request_one(sda, GPIOF_IN, "tof-hat-sda");
    if (ret) return ret;
    ret = gpio_request_one(scl, GPIOF_IN, "tof-hat-scl");
    if (ret) { gpio_free(sda); return ret; }
    /* Clear an interrupted slave read before exposing this dedicated adapter. */
    if (!gpio_get_value(sda)) {
        for (i = 0; i < 9; ++i) {
            set_scl(NULL, 0); udelay(30);
            set_scl(NULL, 1); udelay(30);
        }
        set_scl(NULL, 0);
        set_sda(NULL, 0); udelay(30);
        set_scl(NULL, 1); udelay(30);
        set_sda(NULL, 1); udelay(30);
    }
    if (!gpio_get_value(sda) || !gpio_get_value(scl)) {
        gpio_free(scl); gpio_free(sda);
        return -EBUSY;
    }
    bit.udelay = delay_us;
    adapter.nr = bus_number;
    ret = i2c_bit_add_numbered_bus(&adapter);
    if (ret) { gpio_free(scl); gpio_free(sda); }
    return ret;
}

static void __exit tof_i2c_exit(void)
{
    i2c_del_adapter(&adapter);
    gpio_free(scl);
    gpio_free(sda);
}

module_init(tof_i2c_init);
module_exit(tof_i2c_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Radxa ZERO3 Robot HAT IO4/5 or IO8/9 open-drain I2C");
