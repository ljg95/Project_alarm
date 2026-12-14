/*
 * alarm_led.c : /dev/alarm_led (minor 1)
 *   LED 켜기/끄기. 경보 패턴(alarm_buzzer.c)도 빨강 LED 를 여기 함수로 켬
 */
#include "alarm_drv.h"

/* idx = ALARM_LED_GREEN / YELLOW / RED, on = 1 켜기 0 끄기 */
void alarm_led_set(int idx, int on)
{
    u32 bit = 1 << ad->cfg.led_pin[idx];

    if (on)
        iowrite32(bit, RIO_REG(RIO_SET_OUT));   /* High */
    else
        iowrite32(bit, RIO_REG(RIO_CLR_OUT));   /* Low */
}

static int alarm_led_open(struct inode *inode, struct file *filp)
{
    printk("alarm: led open\n");
    return 0;
}

static int alarm_led_release(struct inode *inode, struct file *filp)
{
    printk("alarm: led release\n");
    return 0;
}

static long alarm_led_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct alarm_led led;

    switch (cmd) {
    case ALARM_SET_LED:
        /* 앱 -> 커널 */
        if (copy_from_user(&led, (void __user *)arg, sizeof(led)))
            return -EFAULT;

        /* 앱이 보낸 값은 믿지 않고 검사 */
        if (led.idx >= ALARM_LED_COUNT)
            return -EINVAL;

        alarm_led_set(led.idx, led.on);
        return 0;

    default:
        return -ENOTTY;
    }
}

const struct file_operations alarm_led_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_led_open,
    .release        = alarm_led_release,
    .unlocked_ioctl = alarm_led_ioctl,
};
