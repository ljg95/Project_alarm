/*
 * alarm_buzzer.c : /dev/alarm_buzzer (minor 2)
 *   PWM 부저: 한 번 울리기(BEEP) + 경보 패턴(SET_ALARM, 빨강 LED 같이 깜빡임)
 */
#include "alarm_drv.h"

/* ---------------- PWM ---------------- */

static int alarm_buzzer_on(int freq)
{
    struct pwm_state state;

    if (freq <= 0)
        return -EINVAL;

    pwm_init_state(ad->pwm, &state);
    state.period = NSEC_PER_SEC / freq;      /* 주기(ns) = 1초 / 주파수 */
    state.duty_cycle = state.period / 2;     /* 50% */
    state.enabled = true;

    return pwm_apply_might_sleep(ad->pwm, &state);
}

void alarm_buzzer_off(void)
{
    struct pwm_state state;

    pwm_init_state(ad->pwm, &state);
    state.duty_cycle = 0;
    state.enabled = false;
    pwm_apply_might_sleep(ad->pwm, &state);
}

/* ---------------- 비프 ---------------- */

/* 예약 시간이 되면 커널 작업 스레드가 불러 주는 함수 (잠들어도 됨) */
static void alarm_beep_off_work(struct work_struct *work)
{
    alarm_buzzer_off();
}

/* 부저 울리기. hz 0 = 끄기, ms 0 = 계속 울림. 잠들 수 있음 (스레드, ioctl 에서만) */
int alarm_beep(u32 hz, u32 ms)
{
    int ret = 0;

    mutex_lock(&ad->beep_lock);

    if (ad->alarm_pat != ALARM_PAT_OFF) {   /* 경보 중: 비프가 경보를 덮지 않게 */
        ret = -EBUSY;
        goto out;
    }

    /* 남은 끄기 예약 취소 (실행 중이면 끝날 때까지 기다림) */
    cancel_delayed_work_sync(&ad->beep_off_work);

    if (hz == 0) {
        alarm_buzzer_off();
        goto out;
    }

    ret = alarm_buzzer_on(hz);
    if (ret)
        goto out;

    if (ms)
        mod_delayed_work(system_wq, &ad->beep_off_work, msecs_to_jiffies(ms));

out:
    mutex_unlock(&ad->beep_lock);
    return ret;
}

/* ---------------- 경보 패턴 ---------------- */

/* alarm_blink_ms 마다 불리면서 스스로 다시 예약 (잠들어도 됨) */
static void alarm_alarm_work(struct work_struct *work)
{
    mutex_lock(&ad->beep_lock);

    if (ad->alarm_pat == ALARM_PAT_OFF) {       /* 그사이 꺼졌으면 끝 */
        mutex_unlock(&ad->beep_lock);
        return;
    }

    ad->alarm_phase = !ad->alarm_phase;

    if (ad->alarm_pat == ALARM_PAT_FAIL) {
        if (ad->alarm_phase)
            alarm_buzzer_on(ALARM_FAIL_HZ);
        else
            alarm_buzzer_off();
    } else {                                    /* SIREN: 쉬지 않고 음만 바꿈 */
        alarm_buzzer_on(ad->alarm_phase ? ALARM_SIREN_HZ_HIGH : ALARM_SIREN_HZ_LOW);
    }
    alarm_led_set(ALARM_LED_RED, ad->alarm_phase);

    mutex_unlock(&ad->beep_lock);

    schedule_delayed_work(&ad->alarm_work, msecs_to_jiffies(ad->cfg.alarm_blink_ms));
}

static int alarm_set_alarm(u32 pat)
{
    if (pat > ALARM_PAT_SIREN)
        return -EINVAL;

    /* 반드시 락 밖에서: 작업 함수가 beep_lock 을 잡으니까, 락을 쥔 채
     * 작업이 끝나길 기다리면 서로 기다리는 교착(deadlock) */
    cancel_delayed_work_sync(&ad->alarm_work);

    mutex_lock(&ad->beep_lock);
    cancel_delayed_work_sync(&ad->beep_off_work);   /* 이건 락 안 잡는 작업이라 OK */
    ad->alarm_pat = pat;
    ad->alarm_phase = 0;
    alarm_buzzer_off();
    alarm_led_set(ALARM_LED_RED, 0);
    mutex_unlock(&ad->beep_lock);

    if (pat != ALARM_PAT_OFF)
        schedule_delayed_work(&ad->alarm_work, 0);  /* 바로 첫 박자 */

    printk("alarm: alarm pattern %u\n", pat);
    return 0;
}

/* ---------------- 초기화 / 정리 ---------------- */

void alarm_buzzer_init(void)
{
    mutex_init(&ad->beep_lock);
    INIT_DELAYED_WORK(&ad->beep_off_work, alarm_beep_off_work);
    INIT_DELAYED_WORK(&ad->alarm_work, alarm_alarm_work);
    ad->alarm_pat = ALARM_PAT_OFF;
}

/* 남은 예약 취소 후 부저 끄기 (pwm_put 전에) */
void alarm_buzzer_exit(void)
{
    cancel_delayed_work_sync(&ad->alarm_work);
    cancel_delayed_work_sync(&ad->beep_off_work);
    alarm_buzzer_off();
}

/* ---------------- 파일 연산 ---------------- */

static int alarm_buzzer_open(struct inode *inode, struct file *filp)
{
    printk("alarm: buzzer open\n");
    return 0;
}

static int alarm_buzzer_release(struct inode *inode, struct file *filp)
{
    printk("alarm: buzzer release\n");
    return 0;
}

static long alarm_buzzer_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct alarm_beep beep;
    __u32 pat;

    switch (cmd) {
    case ALARM_BEEP:
        if (copy_from_user(&beep, (void __user *)arg, sizeof(beep)))
            return -EFAULT;
        if (beep.hz != 0 && (beep.hz < 20 || beep.hz > 20000))
            return -EINVAL;
        return alarm_beep(beep.hz, beep.ms);

    case ALARM_SET_ALARM:
        if (copy_from_user(&pat, (void __user *)arg, sizeof(pat)))
            return -EFAULT;
        return alarm_set_alarm(pat);

    default:
        return -ENOTTY;
    }
}

const struct file_operations alarm_buzzer_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_buzzer_open,
    .release        = alarm_buzzer_release,
    .unlocked_ioctl = alarm_buzzer_ioctl,
};
