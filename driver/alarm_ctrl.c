/*
 * alarm_ctrl.c : /dev/alarm (minor 0)
 *   버전/설정/레지스터/입력/IRQ 조회 (디버그용) + 동작 모드 전환
 */
#include "alarm_drv.h"

void alarm_ctrl_init(void)
{
    mutex_init(&ad->mode_lock);
}

static int alarm_ctrl_open(struct inode *inode, struct file *filp)
{
    printk("alarm: ctrl open\n");
    return 0;
}

static int alarm_ctrl_release(struct inode *inode, struct file *filp)
{
    printk("alarm: ctrl release\n");
    return 0;
}

/* 2번: 핀별 레지스터 값 그대로 */
static long alarm_ctrl_get_raw(unsigned long arg)
{
    struct alarm_raw raw;
    /* 순서는 test_alarm.c 의 pin_name[] 과 같아야 함 */
    __u32 pins[ALARM_PIN_COUNT] = {
        ad->cfg.led_pin[0],  ad->cfg.led_pin[1],  ad->cfg.led_pin[2],
        ad->cfg.trig_pin[0], ad->cfg.trig_pin[1],
        ad->cfg.echo_pin[0], ad->cfg.echo_pin[1],
        ad->cfg.key_pin[0],  ad->cfg.key_pin[1],  ad->cfg.key_pin[2],
    };
    int i;

    memset(&raw, 0, sizeof(raw));

    /* SYS_RIO : 모든 핀의 출력값, 출력 켜짐, 입력값 */
    raw.rio_out = ioread32(RIO_REG(RIO_OUT));
    raw.rio_oe  = ioread32(RIO_REG(RIO_OE));
    raw.rio_in  = ioread32(RIO_REG(RIO_SYNC_IN));

    /* 핀별 기능 선택(CTRL)과 패드 설정(PADS) */
    for (i = 0; i < ALARM_PIN_COUNT; i++) {
        raw.ctrl[i] = ioread32(IO_REG(IO_GPIOn_CTRL(pins[i])));
        raw.pads[i] = ioread32(PADS_REG(PADS_GPIOn(pins[i])));
    }

    if (copy_to_user((void __user *)arg, &raw, sizeof(raw))) {
        printk("alarm: GET_RAW copy_to_user failed\n");
        return -EFAULT;
    }
    return 0;
}

/* 4번: 키, ECHO 핀의 지금 레벨 */
static long alarm_ctrl_get_inputs(unsigned long arg)
{
    struct alarm_inputs in;
    u32 rio;
    int i;

    memset(&in, 0, sizeof(in));

    /* 모든 핀의 입력값을 한 번에 읽기 (같은 순간의 상태) */
    rio = ioread32(RIO_REG(RIO_SYNC_IN));

    /* 키: GND 배선 + 풀업 → 누르면 0. 뒤집어서 눌림 = 1 */
    for (i = 0; i < ALARM_KEY_COUNT; i++)
        in.key[i] = !((rio >> ad->cfg.key_pin[i]) & 1);

    /* ECHO: 레벨 그대로 */
    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        in.echo[i] = (rio >> ad->cfg.echo_pin[i]) & 1;

    if (copy_to_user((void __user *)arg, &in, sizeof(in))) {
        printk("alarm: GET_INPUTS copy_to_user failed\n");
        return -EFAULT;
    }
    return 0;
}

/* 5번: 받은 IRQ 번호 */
static long alarm_ctrl_get_irqs(unsigned long arg)
{
    struct alarm_irqs irqs;
    int i;

    memset(&irqs, 0, sizeof(irqs));

    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        irqs.echo[i] = ad->irq_echo[i];
    for (i = 0; i < ALARM_KEY_COUNT; i++)
        irqs.key[i] = ad->irq_key[i];

    if (copy_to_user((void __user *)arg, &irqs, sizeof(irqs))) {
        printk("alarm: GET_IRQS copy_to_user failed\n");
        return -EFAULT;
    }
    return 0;
}

/* 9번: DORMANT ↔ ACTIVE. 같은 모드면 아무것도 안 함 */
static long alarm_ctrl_set_mode(unsigned long arg)
{
    __u32 mode;

    if (copy_from_user(&mode, (void __user *)arg, sizeof(mode)))
        return -EFAULT;
    if (mode != ALARM_MODE_DORMANT && mode != ALARM_MODE_ACTIVE)
        return -EINVAL;

    mutex_lock(&ad->mode_lock);

    if (mode == ad->mode) {
        mutex_unlock(&ad->mode_lock);
        return 0;
    }

    alarm_key_enable(mode == ALARM_MODE_ACTIVE);    /* 키 IRQ 켜기/끄기 (alarm_key.c) */
    alarm_hand_set_mode(mode);                      /* 손 센서 상태 바꾸기 (alarm_ultra.c) */

    mutex_unlock(&ad->mode_lock);

    printk("alarm: mode %s\n", mode == ALARM_MODE_ACTIVE ? "ACTIVE" : "DORMANT");
    return 0;
}

static long alarm_ctrl_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    __u32 v;

    switch (cmd) {
    case ALARM_GET_VERSION:
        v = ALARM_DRV_VERSION;
        if (copy_to_user((void __user *)arg, &v, sizeof(v))) {
            printk("alarm: GET_VERSION copy_to_user failed\n");
            return -EFAULT;
        }
        return 0;

    case ALARM_GET_CONFIG:
        if (copy_to_user((void __user *)arg, &ad->cfg, sizeof(ad->cfg))) {
            printk("alarm: GET_CONFIG copy_to_user failed\n");
            return -EFAULT;
        }
        return 0;

    case ALARM_GET_RAW:
        return alarm_ctrl_get_raw(arg);

    case ALARM_GET_INPUTS:
        return alarm_ctrl_get_inputs(arg);

    case ALARM_GET_IRQS:
        return alarm_ctrl_get_irqs(arg);

    case ALARM_SET_MODE:
        return alarm_ctrl_set_mode(arg);

    default:
        return -ENOTTY;
    }
}

const struct file_operations alarm_ctrl_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_ctrl_open,
    .release        = alarm_ctrl_release,
    .unlocked_ioctl = alarm_ctrl_ioctl,
};
