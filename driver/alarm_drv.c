#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/fs.h>           // register_chrdev_region, MKDEV
#include <linux/cdev.h>         // cdev_alloc, cdev_add, cdev_del
#include <linux/uaccess.h>      // copy_to_user, copy_from_user
#include <linux/property.h>
#include <linux/io.h>
#include <linux/pwm.h>
#include <linux/workqueue.h>
#include <linux/interrupt.h>
#include <linux/delay.h>        /* msleep */
#include <linux/spinlock.h>
#include <linux/ktime.h>        /* ktime_get, ktime_to_ms */
#include <linux/wait.h>
#include <linux/sched.h>        /* TASK_INTERRUPTIBLE 등 */
#include <linux/mutex.h>
#include <linux/poll.h>         /* POLL_IN */

#include "alarm_ioctl.h"

/* ---------------- RP1 레지스터 오프셋 (수업 코드 기준) ---------------- */

/* IO_BANK0 : 핀 기능 선택 (FUNCSEL) */
#define IO_GPIOn_CTRL(n)    (0x004 + (n) * 8)

/* SYS_RIO0 : 출력 값, 출력 켜짐, 입력 값 */
#define RIO_OUT             0x0000      /* 읽기: 현재 출력 값 */
#define RIO_OE              0x0004      /* 읽기: 현재 출력 켜짐 */
#define RIO_SYNC_IN         0x0008      /* 읽기: 현재 입력 값 */
#define RIO_SET_OUT         0x2000      /* 쓰기: 1인 비트 출력 High */
#define RIO_SET_OE          0x2004      /* 쓰기: 1인 비트 출력 켜기 */
#define RIO_CLR_OUT         0x3000      /* 쓰기: 1인 비트 출력 Low */
#define RIO_CLR_OE          0x3004      /* 쓰기: 1인 비트 출력 끄기 (입력) */

/* PADS_BANK0 : 풀업/풀다운, 입력 켜짐 */
#define PADS_GPIOn(n)       (0x04 + (n) * 4)

/* IO_BANK0 CTRL : 기능 선택 */
#define CTRL_FUNCSEL_MASK   0x1f        /* 하위 5비트 */
#define FUNCSEL_RIO         5           /* SYS_RIO (소프트웨어 GPIO) */

/* PADS_BANK0 : 패드 설정 */
#define PADS_OD             (1 << 7)    /* 1 = 출력 끔 */
#define PADS_IE             (1 << 6)    /* 1 = 입력 켬 */
#define PADS_PUE            (1 << 3)    /* 1 = 풀업 */
#define PADS_PDE            (1 << 2)    /* 1 = 풀다운 */

#define ALARM_KEY_BEEP_HZ   2000        /* 키 누를 때 삑 소리 주파수 */

#define ALARM_FAIL_HZ        2500    /* 실패 경보 음 */
#define ALARM_SIREN_HZ_HIGH  2500    /* 사이렌 높은 음 */
#define ALARM_SIREN_HZ_LOW   1500    /* 사이렌 낮은 음 */

#define ALARM_ZONE_GAP          4       /* 완충 지대 (드라이버 내부용) */
#define ALARM_ZONE_HIST_MAX     16      /* zone-stable 의 M 최대값 */

#define HAND_WAIT_EMPTY         0       /* memset 0 으로 시작 상태가 됨 */
#define HAND_READY              1

struct alarm_dev {
    struct device *dev;
    dev_t devt;
    struct cdev *cdev[ALARM_MINOR_COUNT];
    struct alarm_config cfg;

    resource_size_t io_phy_base;
    resource_size_t io_phy_size;

    resource_size_t rio_phy_base;
    resource_size_t rio_phy_size;

    resource_size_t pads_phy_base;
    resource_size_t pads_phy_size;

    unsigned long io_base;
    unsigned long rio_base;
    unsigned long pads_base;

    int irq_echo[ALARM_SENSOR_COUNT];   /* [0] 손, [1] 문 */
    int irq_key[ALARM_KEY_COUNT];       /* key1, key2, key3 */
    int key_state[ALARM_KEY_COUNT];     /* 안정된 상태: 1 = 눌림, 0 = 뗌 */

    struct pwm_device *pwm;
    struct delayed_work beep_off_work;
    struct mutex beep_lock;             /* 부저 켜기/끄기 순서 보호 (잠들 수 있음) */
    struct delayed_work trig_work;      /* TRIG 주기 펄스 */
    int trig_next;                      /* 다음에 쏠 센서: 0 = 손, 1 = 문 */
    ktime_t echo_start[ALARM_SENSOR_COUNT];     /* ECHO 올라간 시각 (0 = 아직 없음) */
    u32 echo_us[ALARM_SENSOR_COUNT];            /* 마지막 펄스 길이 (µs) */
    u32 dist_cm[ALARM_SENSOR_COUNT];            /* 마지막 거리 (cm) */

    /* 손: 구간 인식기 */
    int hand_state;                         /* HAND_WAIT_EMPTY / HAND_READY */
    int hand_empty;                         /* NONE 연속 횟수 */
    u8  hand_hist[ALARM_ZONE_HIST_MAX];     /* 최근 구간 기록 (원형) */
    int hand_hist_pos;                      /* 다음에 쓸 칸 */
    int hand_hist_cnt;                      /* 쌓인 개수 (최대 M) */
    /* 문: 막힘 판정기 */
    int door_blocked;                       /* 1 = 막힘 */
    int door_blk;                           /* 가까움 연속 횟수 */
    int door_clr;                           /* 멂 연속 횟수 */

    /* 센서 이벤트 큐 */
    struct alarm_sensor_evt sens_buf[ALARM_SENSOR_QUEUE];
    int sens_head;
    int sens_tail;
    int sens_count;
    spinlock_t sens_lock;
    struct fasync_struct *async_queue;      /* SIGIO 받을 프로세스 명단 */

    /* 키 이벤트 큐 */
    struct alarm_key_event key_buf[ALARM_KEY_QUEUE];
    int key_head;                   /* 다음에 넣을 칸 */
    int key_tail;                   /* 다음에 꺼낼 칸 */
    int key_count;                  /* 쌓인 개수 */
    spinlock_t key_lock;            /* 위 4개를 지킴 */
    wait_queue_head_t key_wq;       /* read 가 키를 기다리며 자는 곳 */

    int mode;                       /* ALARM_MODE_*, memset 0 = DORMANT */
    int measure;                    /* 1 = 구간 인식 ON */
    int presence_cnt;               /* wake-cm 보다 가까운 연속 횟수 */
    int presence_sent;              /* 1 = 이번 모드에서 이미 보냄 */
    spinlock_t hand_lock;           /* mode, measure, presence, 손 인식기 */
    struct mutex mode_lock;         /* 모드 전환 과정 전체 */

    struct delayed_work alarm_work;  /* 경보 패턴 */
    int alarm_pat;                   /* ALARM_PAT_*  (beep_lock으로 보호) */
    int alarm_phase;                 /* 0/1 번갈아 */
};

static struct alarm_dev *ad;

/* 센서 이벤트 넣기 + SIGIO. 가득 차면 가장 오래된 것을 버림 */
static void alarm_sens_push(u32 sensor, u32 type, u32 value)
{
    unsigned long flags;
    struct alarm_sensor_evt ev;

    ev.sensor = sensor;
    ev.type = type;
    ev.value = value;
    ev.time_ms = (u32)ktime_to_ms(ktime_get());

    spin_lock_irqsave(&ad->sens_lock, flags);

    if (ad->sens_count == ALARM_SENSOR_QUEUE) {
        ad->sens_tail = (ad->sens_tail + 1) % ALARM_SENSOR_QUEUE;
        ad->sens_count--;
    }
    ad->sens_buf[ad->sens_head] = ev;
    ad->sens_head = (ad->sens_head + 1) % ALARM_SENSOR_QUEUE;
    ad->sens_count++;

    spin_unlock_irqrestore(&ad->sens_lock, flags);

    kill_fasync(&ad->async_queue, SIGIO, POLL_IN);     /* 앱에 알림 (락 밖에서) */
}

/* 센서 이벤트 꺼내기. 비어 있으면 0 */
static int alarm_sens_pop(struct alarm_sensor_evt *ev)
{
    unsigned long flags;
    int ok = 0;

    spin_lock_irqsave(&ad->sens_lock, flags);

    if (ad->sens_count > 0) {
        *ev = ad->sens_buf[ad->sens_tail];
        ad->sens_tail = (ad->sens_tail + 1) % ALARM_SENSOR_QUEUE;
        ad->sens_count--;
        ok = 1;
    }

    spin_unlock_irqrestore(&ad->sens_lock, flags);
    return ok;
}

/* 거리 → 구간 */
static int alarm_zone_of(u32 cm)
{
    struct alarm_config *c = &ad->cfg;

    if (cm >= c->zone_none_cm)
        return ALARM_ZONE_NONE;
    if (cm >= c->zone_near_cm[0] && cm <= c->zone_near_cm[1])
        return ALARM_ZONE_NEAR;
    if (cm >= c->zone_mid_cm[0] && cm <= c->zone_mid_cm[1])
        return ALARM_ZONE_MID;
    if (cm >= c->zone_far_cm[0] && cm <= c->zone_far_cm[1])
        return ALARM_ZONE_FAR;
    return ALARM_ZONE_GAP;
}

/* 손 인식기 초기화 (hand_lock 잡은 상태에서 부름) */
static void alarm_hand_reset(void)
{
    ad->hand_state = HAND_WAIT_EMPTY;
    ad->hand_empty = 0;
    ad->hand_hist_pos = 0;
    ad->hand_hist_cnt = 0;
}

/* DORMANT: 접근 감지 */
static void alarm_presence_update(u32 cm)
{
    if (ad->presence_sent)
        return;

    if (cm < ad->cfg.wake_cm)
        ad->presence_cnt++;
    else
        ad->presence_cnt = 0;

    if (ad->presence_cnt >= ad->cfg.wake_count) {
        ad->presence_sent = 1;
        printk("alarm: presence\n");
        alarm_sens_push(ALARM_SENSOR_HAND, ALARM_EVT_PRESENCE, 0);
    }
}

/* 손 센서 측정 하나 처리 */
static void alarm_hand_update(u32 cm)
{
    int z = alarm_zone_of(cm);
    u32 n = ad->cfg.zone_stable[0];
    u32 m = ad->cfg.zone_stable[1];
    int cnt[4] = {0, 0, 0, 0};
    int i;

    if (ad->hand_state == HAND_WAIT_EMPTY) {
        if (z == ALARM_ZONE_NONE)
            ad->hand_empty++;
        else
            ad->hand_empty = 0;

        if (ad->hand_empty >= ad->cfg.zone_empty_count) {
            ad->hand_state = HAND_READY;
            ad->hand_hist_pos = 0;          /* 기록 새로 시작 */
            ad->hand_hist_cnt = 0;
            printk("alarm: hand ready\n");  /* 시험용 */
        }
        return;
    }

    /* READY: 최근 M개 기록에 넣기 */
    ad->hand_hist[ad->hand_hist_pos] = z;
    ad->hand_hist_pos = (ad->hand_hist_pos + 1) % m;
    if (ad->hand_hist_cnt < m)
        ad->hand_hist_cnt++;

    /* 구간별 개수 세기 (NONE, GAP 은 안 셈) */
    for (i = 0; i < ad->hand_hist_cnt; i++)
        if (ad->hand_hist[i] >= ALARM_ZONE_NEAR && ad->hand_hist[i] <= ALARM_ZONE_FAR)
            cnt[ad->hand_hist[i]]++;

    for (z = ALARM_ZONE_NEAR; z <= ALARM_ZONE_FAR; z++) {
        if (cnt[z] >= n) {
            printk("alarm: zone %s\n",
                   z == ALARM_ZONE_NEAR ? "NEAR" : z == ALARM_ZONE_MID ? "MID" : "FAR");
            /* 5번: 여기서 이벤트 큐에 넣고 SIGIO */
            alarm_sens_push(ALARM_SENSOR_HAND, ALARM_EVT_ZONE, z);

            ad->hand_state = HAND_WAIT_EMPTY;   /* 손 뺄 때까지 대기 */
            ad->hand_empty = 0;
            return;
        }
    }
}

/* 문 센서 측정 하나 처리 */
static void alarm_door_update(u32 cm)
{
    if (cm < ad->cfg.door_trip_cm) {
        ad->door_blk++;
        ad->door_clr = 0;
        if (!ad->door_blocked && ad->door_blk >= ad->cfg.door_block_count) {
            ad->door_blocked = 1;
            printk("alarm: door blocked\n");    /* 5번: 이벤트 */
            alarm_sens_push(ALARM_SENSOR_DOOR, ALARM_EVT_DOOR_BLOCKED, 0);
        }
    } else {
        ad->door_clr++;
        ad->door_blk = 0;
        if (ad->door_blocked && ad->door_clr >= ad->cfg.door_clear_count) {
            ad->door_blocked = 0;
            printk("alarm: door cleared\n");    /* 5번: 이벤트 */
            alarm_sens_push(ALARM_SENSOR_DOOR, ALARM_EVT_DOOR_CLEARED, 0);
        }
    }
}

/* 큐에 넣기. 가득 차면 가장 오래된 것을 버림 */
static void alarm_key_push(int key)
{
    unsigned long flags;
    struct alarm_key_event ev;
    int count;                                      /* 시험용 */

    ev.key = key;
    ev.time_ms = (u32)ktime_to_ms(ktime_get());

    spin_lock_irqsave(&ad->key_lock, flags);

    if (ad->key_count == ALARM_KEY_QUEUE) {
        ad->key_tail = (ad->key_tail + 1) % ALARM_KEY_QUEUE;
        ad->key_count--;
    }
    ad->key_buf[ad->key_head] = ev;
    ad->key_head = (ad->key_head + 1) % ALARM_KEY_QUEUE;
    ad->key_count++;
    count = ad->key_count;                          /* 시험용: 락 안에서 복사 */

    spin_unlock_irqrestore(&ad->key_lock, flags);

    wake_up_interruptible(&ad->key_wq);     /* 기다리는 read 깨우기 */

    printk("alarm: queued key%d (count=%d)\n", key, count);   /* 시험용: 락 밖에서 출력 */
}

/* 큐에서 꺼내기. 비어 있으면 0, 꺼냈으면 1 */
static int alarm_key_pop(struct alarm_key_event *ev)
{
    unsigned long flags;
    int ok = 0;

    spin_lock_irqsave(&ad->key_lock, flags);

    if (ad->key_count > 0) {
        *ev = ad->key_buf[ad->key_tail];
        ad->key_tail = (ad->key_tail + 1) % ALARM_KEY_QUEUE;
        ad->key_count--;
        ok = 1;
    }

    spin_unlock_irqrestore(&ad->key_lock, flags);
    return ok;
}

/* ---------------- 부저 (PWM) ---------------- */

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

static void alarm_buzzer_off(void)
{
    struct pwm_state state;

    pwm_init_state(ad->pwm, &state);
    state.duty_cycle = 0;
    state.enabled = false;
    pwm_apply_might_sleep(ad->pwm, &state);
}

/* 예약 시간이 되면 커널 작업 스레드가 불러 주는 함수 (잠들어도 됨) */
static void alarm_beep_off_work(struct work_struct *work)
{
    alarm_buzzer_off();
}

static void alarm_red_led(int on)
{
    u32 bit = 1 << ad->cfg.led_pin[ALARM_LED_RED];

    if (on)
        iowrite32(bit, (void __iomem *)(ad->rio_base + RIO_SET_OUT));
    else
        iowrite32(bit, (void __iomem *)(ad->rio_base + RIO_CLR_OUT));
}

/* alarm_blink_ms마다 불리면서 스스로 다시 예약 (잠들어도 됨) */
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
    alarm_red_led(ad->alarm_phase);

    mutex_unlock(&ad->beep_lock);

    schedule_delayed_work(&ad->alarm_work, msecs_to_jiffies(ad->cfg.alarm_blink_ms));
}

static int alarm_set_alarm(u32 pat)
{
    if (pat > ALARM_PAT_SIREN)
        return -EINVAL;

    /* 반드시 락 밖에서: 작업 함수가 beep_lock을 잡으니까, 락을 쥔 채
     * 작업이 끝나길 기다리면 서로 기다리는 교착(deadlock) */
    cancel_delayed_work_sync(&ad->alarm_work);

    mutex_lock(&ad->beep_lock);
    cancel_delayed_work_sync(&ad->beep_off_work);   /* 이건 락 안 잡는 작업이라 OK */
    ad->alarm_pat = pat;
    ad->alarm_phase = 0;
    alarm_buzzer_off();
    alarm_red_led(0);
    mutex_unlock(&ad->beep_lock);

    if (pat != ALARM_PAT_OFF)
        schedule_delayed_work(&ad->alarm_work, 0);  /* 바로 첫 박자 */

    printk("alarm: alarm pattern %u\n", pat);
    return 0;
}

/* poll-ms 마다 실행: 센서 하나에 TRIG 펄스를 보내고 다음 차례를 예약 */
static void alarm_trig_work(struct work_struct *work)
{
    int s = ad->trig_next;
    u32 bit = 1 << ad->cfg.trig_pin[s];

    ad->echo_start[s] = 0;              /* 이전 측정 찌꺼기 지우기 */

    /* 10us High 펄스 */
    iowrite32(bit, (void __iomem *)(ad->rio_base + RIO_SET_OUT));
    udelay(10);
    iowrite32(bit, (void __iomem *)(ad->rio_base + RIO_CLR_OUT));

    /* 다음은 다른 센서 */
    ad->trig_next = !s;

    /* 스스로 다시 예약 → 주기 실행 */
    schedule_delayed_work(&ad->trig_work, msecs_to_jiffies(ad->cfg.poll_ms));
}

/* 부저 울리기. hz 0 = 끄기, ms 0 = 계속 울림. 잠들 수 있음 (스레드, ioctl 에서만) */
static int alarm_beep(u32 hz, u32 ms)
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

/* ---------------- open / release ---------------- */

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

static int alarm_key_open(struct inode *inode, struct file *filp)
{
    printk("alarm: key open\n");
    return 0;
}

static int alarm_key_release(struct inode *inode, struct file *filp)
{
    printk("alarm: key release\n");
    return 0;
}

static int alarm_ultra_fasync(int fd, struct file *filp, int on)
{
    return fasync_helper(fd, filp, on, &ad->async_queue);
}

static int alarm_ultra_open(struct inode *inode, struct file *filp)
{
    printk("alarm: ultra open\n");
    return 0;
}

static int alarm_ultra_release(struct inode *inode, struct file *filp)
{
    alarm_ultra_fasync(-1, filp, 0);        /* 명단에서 빼기 (안 하면 닫힌 파일에 시그널) */
    printk("alarm: ultra release\n");
    return 0;
}

/* 키 이벤트 하나를 돌려줌. 큐가 비어 있으면 키가 눌릴 때까지 잠듦 */
static ssize_t alarm_key_read(struct file *filp, char __user *buf, size_t len, loff_t *off)
{
    struct alarm_key_event ev;

    if (len < sizeof(ev))
        return -EINVAL;

    while (!alarm_key_pop(&ev)) {
        /* 비어 있음 */
        if (filp->f_flags & O_NONBLOCK)
            return -EAGAIN;                 /* 안 기다리는 모드면 바로 돌아감 */

        if (wait_event_interruptible(ad->key_wq, ad->key_count > 0))
            return -ERESTARTSYS;            /* Ctrl+C 등 시그널로 깸 */
    }

    if (copy_to_user(buf, &ev, sizeof(ev))) {
        printk("alarm: key read copy_to_user failed\n");
        return -EFAULT;
    }

    return sizeof(ev);
}

/* ---------------- ioctl ---------------- */

/* /dev/alarm (minor 0) : 디버그용 */
static long alarm_ctrl_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    __u32 v;
    int ret = 0;
    int i;

    switch (cmd) {
        case ALARM_GET_VERSION:
        {
            v = ALARM_DRV_VERSION;
            if (copy_to_user((void __user *)arg, &v, sizeof(v))) {
                printk("alarm: GET_VERSION copy_to_user failed\n");
                ret = -EFAULT;
            }
            break;
        }
        case ALARM_GET_CONFIG:
        {
            if (copy_to_user((void __user *)arg, &ad->cfg, sizeof(ad->cfg))) {
                printk("alarm: GET_CONFIG copy_to_user failed\n");
                ret = -EFAULT;
            }
            break;
        }
        case ALARM_GET_RAW:
        {
            struct alarm_raw raw;
            __u32 pins[ALARM_PIN_COUNT] = {
                ad->cfg.led_pin[0],  ad->cfg.led_pin[1],  ad->cfg.led_pin[2],
                ad->cfg.trig_pin[0], ad->cfg.trig_pin[1],
                ad->cfg.echo_pin[0], ad->cfg.echo_pin[1],
                ad->cfg.key_pin[0],  ad->cfg.key_pin[1],  ad->cfg.key_pin[2],
            };
            int i;

            memset(&raw, 0, sizeof(raw));

            /* SYS_RIO : 모든 핀의 출력값, 출력 켜짐, 입력값 */
            raw.rio_out = ioread32((void __iomem *)(ad->rio_base + RIO_OUT));
            raw.rio_oe  = ioread32((void __iomem *)(ad->rio_base + RIO_OE));
            raw.rio_in  = ioread32((void __iomem *)(ad->rio_base + RIO_SYNC_IN));

            /* 핀별 기능 선택(CTRL)과 패드 설정(PADS) */
            for (i = 0; i < ALARM_PIN_COUNT; i++) {
                raw.ctrl[i] = ioread32((void __iomem *)(ad->io_base + IO_GPIOn_CTRL(pins[i])));
                raw.pads[i] = ioread32((void __iomem *)(ad->pads_base + PADS_GPIOn(pins[i])));
            }

            if (copy_to_user((void __user *)arg, &raw, sizeof(raw))) {
                printk("alarm: GET_RAW copy_to_user failed\n");
                ret = -EFAULT;
                break;
            }
            break;
        }
        case ALARM_GET_INPUTS:
        {
            struct alarm_inputs in;
            u32 rio;
            memset(&in, 0, sizeof(in));

            /* 모든 핀의 입력값을 한 번에 읽기 (같은 순간의 상태) */
            rio = ioread32((void __iomem *)(ad->rio_base + RIO_SYNC_IN));

            /* 키: GND 배선 + 풀업 → 누르면 0. 뒤집어서 눌림 = 1 */
            for (i = 0; i < ALARM_KEY_COUNT; i++)
                in.key[i] = !((rio >> ad->cfg.key_pin[i]) & 1);

            /* ECHO: 레벨 그대로 */
            for (i = 0; i < ALARM_SENSOR_COUNT; i++)
                in.echo[i] = (rio >> ad->cfg.echo_pin[i]) & 1;

            if (copy_to_user((void __user *)arg, &in, sizeof(in))) {
                printk("alarm: GET_INPUTS copy_to_user failed\n");
                ret = -EFAULT;
                break;
            }
            break;
        }
        case ALARM_GET_IRQS:
        {
            struct alarm_irqs irqs;

            memset(&irqs, 0, sizeof(irqs));

            for (i = 0; i < ALARM_SENSOR_COUNT; i++)
                irqs.echo[i] = ad->irq_echo[i];

            for (i = 0; i < ALARM_KEY_COUNT; i++)
                irqs.key[i] = ad->irq_key[i];

            if (copy_to_user((void __user *)arg, &irqs, sizeof(irqs))) {
                printk("alarm: GET_IRQS copy_to_user failed\n");
                ret = -EFAULT;
                break;
            }
            break;
        }
        case ALARM_SET_MODE:
        {
            __u32 mode;
            unsigned long flags;

            if (copy_from_user(&mode, (void __user *)arg, sizeof(mode)))
                return -EFAULT;
            if (mode != ALARM_MODE_DORMANT && mode != ALARM_MODE_ACTIVE)
                return -EINVAL;

            mutex_lock(&ad->mode_lock);

            if (mode == ad->mode) {                 /* 같은 모드: 아무것도 안 함 */
                mutex_unlock(&ad->mode_lock);
                return 0;
            }

            if (mode == ALARM_MODE_ACTIVE) {
                /* 대기 중 쌓인 키 버리기 → 키 켜기 */
                spin_lock_irqsave(&ad->key_lock, flags);
                ad->key_head = ad->key_tail = ad->key_count = 0;
                spin_unlock_irqrestore(&ad->key_lock, flags);

                for (i = 0; i < ALARM_KEY_COUNT; i++)
                    enable_irq(ad->irq_key[i]);
            } else {
                for (i = 0; i < ALARM_KEY_COUNT; i++)
                    disable_irq(ad->irq_key[i]);    /* 실행 중인 키 처리가 끝날 때까지 기다림 */
            }

            spin_lock_irqsave(&ad->hand_lock, flags);
            ad->mode = mode;
            ad->measure = 0;                        /* 모드가 바뀌면 측정은 꺼진 상태로 */
            ad->presence_cnt = 0;
            ad->presence_sent = 0;
            alarm_hand_reset();
            spin_unlock_irqrestore(&ad->hand_lock, flags);

            mutex_unlock(&ad->mode_lock);

            printk("alarm: mode %s\n", mode == ALARM_MODE_ACTIVE ? "ACTIVE" : "DORMANT");
            break;
        }
        default:
            ret = -ENOTTY;
    }

    return ret;
}

/* /dev/alarm_led (minor 1) */
static long alarm_led_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct alarm_led led;
    u32 bit;

    switch (cmd) {
    case ALARM_SET_LED:
        /* 앱 -> 커널 */
        if (copy_from_user(&led, (void __user *)arg, sizeof(led)))
            return -EFAULT;

        /* 앱이 보낸 값은 믿지 않고 검사 */
        if (led.idx >= ALARM_LED_COUNT)
            return -EINVAL;

        bit = 1 << ad->cfg.led_pin[led.idx];

        if (led.on)
            iowrite32(bit, (void __iomem *)(ad->rio_base + RIO_SET_OUT));   /* High */
        else
            iowrite32(bit, (void __iomem *)(ad->rio_base + RIO_CLR_OUT));   /* Low */

        return 0;

    default:
        return -ENOTTY;
    }
}

/* /dev/alarm_buzzer (minor 2) */
static long alarm_buzzer_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct alarm_beep beep;
    int ret = 0;

    switch (cmd) {
    case ALARM_BEEP:
        if (copy_from_user(&beep, (void __user *)arg, sizeof(beep)))
            ret = -EFAULT;

        if (beep.hz != 0 && (beep.hz < 20 || beep.hz > 20000)){
            ret = -EINVAL;
            break;
        }
        ret = alarm_beep(beep.hz, beep.ms);
        break; 
    case ALARM_SET_ALARM:
    {
        __u32 pat;

        if (copy_from_user(&pat, (void __user *)arg, sizeof(pat))){
            ret = -EFAULT;
            break;
        }
        ret = alarm_set_alarm(pat);
        break;
    }
    default:
        ret = -ENOTTY;
    }

    return ret;
}

static long alarm_ultra_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    switch (cmd) {
    case ALARM_GET_SENSOR_EVT:
    {
        struct alarm_sensor_evt ev;

        if (!alarm_sens_pop(&ev))
            return -EAGAIN;                 /* 꺼낼 게 없음 */

        if (copy_to_user((void __user *)arg, &ev, sizeof(ev)))
            return -EFAULT;
        return 0;
    }
    case ALARM_GET_DIST:
    {
        struct alarm_dist d;

        if (copy_from_user(&d, (void __user *)arg, sizeof(d)))
            return -EFAULT;
        if (d.sensor >= ALARM_SENSOR_COUNT)
            return -EINVAL;

        d.cm = ad->dist_cm[d.sensor];

        if (copy_to_user((void __user *)arg, &d, sizeof(d)))
            return -EFAULT;
        return 0;
    }    
    case ALARM_MEASURE:
    {
        __u32 on;
        unsigned long flags;
        int ret = 0;

        if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
            return -EFAULT;

        spin_lock_irqsave(&ad->hand_lock, flags);
        if (ad->mode != ALARM_MODE_ACTIVE) {
            ret = -EINVAL;                  /* 대기 중에는 구간 인식 안 함 */
        } else {
            ad->measure = on ? 1 : 0;
            alarm_hand_reset();             /* WAIT_EMPTY 부터: 손이 이미 있으면 한 번 빼야 함 */
        }
        spin_unlock_irqrestore(&ad->hand_lock, flags);

        if (!ret)
            printk("alarm: measure %s\n", on ? "ON" : "OFF");
        return ret;
    }
    default:
        return -ENOTTY;
    }
}

static const struct file_operations alarm_ctrl_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_ctrl_open,
    .release        = alarm_ctrl_release,
    .unlocked_ioctl = alarm_ctrl_ioctl,
};

static const struct file_operations alarm_led_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_led_open,
    .release        = alarm_led_release,
    .unlocked_ioctl = alarm_led_ioctl,
};

static const struct file_operations alarm_buzzer_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_buzzer_open,
    .release        = alarm_buzzer_release,
    .unlocked_ioctl = alarm_buzzer_ioctl,
};

static const struct file_operations alarm_key_fops = {
    .owner   = THIS_MODULE,
    .open    = alarm_key_open,
    .release = alarm_key_release,
    .read    = alarm_key_read,
};

static const struct file_operations alarm_ultra_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_ultra_open,
    .release        = alarm_ultra_release,
    .unlocked_ioctl = alarm_ultra_ioctl,
    .fasync         = alarm_ultra_fasync,
};
/* ---------------- 핀 설정 ---------------- */

/* 출력 핀으로 설정 (LED, TRIG). 처음 값은 Low */
static void alarm_pin_output(unsigned int pin)
{
    u32 v;

    /* 출력 켜기 전에 값을 Low로 */
    iowrite32(1 << pin, (void __iomem *)(ad->rio_base + RIO_CLR_OUT));

    /* PADS : 출력 허용, 입력 켬(되읽기용), 풀 없음 */
    v = ioread32((void __iomem *)(ad->pads_base + PADS_GPIOn(pin)));
    v &= ~PADS_OD;
    v |= PADS_IE;
    v &= ~(PADS_PUE | PADS_PDE);
    iowrite32(v, (void __iomem *)(ad->pads_base + PADS_GPIOn(pin)));

    /* CTRL : 기능 = SYS_RIO */
    v = ioread32((void __iomem *)(ad->io_base + IO_GPIOn_CTRL(pin)));
    v &= ~CTRL_FUNCSEL_MASK;
    v |= FUNCSEL_RIO;
    iowrite32(v, (void __iomem *)(ad->io_base + IO_GPIOn_CTRL(pin)));

    /* 마지막에 출력 켜기 */
    iowrite32(1 << pin, (void __iomem *)(ad->rio_base + RIO_SET_OE));
}

/* 입력 핀으로 설정 (KEY, ECHO). pull = PADS_PUE / PADS_PDE / 0 */
static void alarm_pin_input(unsigned int pin, u32 pull)
{
    u32 v;

    /* 출력 끄기 */
    iowrite32(1 << pin, (void __iomem *)(ad->rio_base + RIO_CLR_OE));

    /* PADS : 입력 켬, 풀은 둘 다 끄고 원하는 것만 */
    v = ioread32((void __iomem *)(ad->pads_base + PADS_GPIOn(pin)));
    v &= ~PADS_OD;
    v |= PADS_IE;
    v &= ~(PADS_PUE | PADS_PDE);
    v |= pull;
    iowrite32(v, (void __iomem *)(ad->pads_base + PADS_GPIOn(pin)));

    /* CTRL : 기능 = SYS_RIO */
    v = ioread32((void __iomem *)(ad->io_base + IO_GPIOn_CTRL(pin)));
    v &= ~CTRL_FUNCSEL_MASK;
    v |= FUNCSEL_RIO;
    iowrite32(v, (void __iomem *)(ad->io_base + IO_GPIOn_CTRL(pin)));
}

/* 출력 핀(LED, TRIG)을 Low로 만들고 출력 끄기 */
static void alarm_pins_off(void)
{
    int i;

    for (i = 0; i < ALARM_LED_COUNT; i++) {
        iowrite32(1 << ad->cfg.led_pin[i], (void __iomem *)(ad->rio_base + RIO_CLR_OUT));
        iowrite32(1 << ad->cfg.led_pin[i], (void __iomem *)(ad->rio_base + RIO_CLR_OE));
    }
    for (i = 0; i < ALARM_SENSOR_COUNT; i++) {
        iowrite32(1 << ad->cfg.trig_pin[i], (void __iomem *)(ad->rio_base + RIO_CLR_OUT));
        iowrite32(1 << ad->cfg.trig_pin[i], (void __iomem *)(ad->rio_base + RIO_CLR_OE));
    }
}

/* ---------------- 키 IRQ ---------------- */

/* 위 반쪽 : 인터럽트 문맥. 짧게, 잠들면 안 됨 */
static irqreturn_t alarm_key_isr(int irq, void *dev_id)
{
    return IRQ_WAKE_THREAD;             /* 아래 반쪽(스레드) 깨우기 */
}

/* 키가 눌려 있으면 1 (풀업 + GND 배선 → 0 = 눌림) */
static int alarm_key_pressed(int i)
{
    u32 rio = ioread32((void __iomem *)(ad->rio_base + RIO_SYNC_IN));
    return !((rio >> ad->cfg.key_pin[i]) & 1);
}

/* 아래 반쪽 : 커널 스레드. 잠들어도 됨 */
static irqreturn_t alarm_key_thread(int irq, void *dev_id)
{
    int i;

    for (i = 0; i < ALARM_KEY_COUNT; i++)
        if (ad->irq_key[i] == irq)
            break;
    if (i == ALARM_KEY_COUNT)
        return IRQ_NONE;

    /* 떨림이 가라앉을 때까지 기다렸다가 확인 */
    msleep(ad->cfg.debounce_ms);
    if (!alarm_key_pressed(i))
        return IRQ_HANDLED;             /* 떨림이었음 */

    printk("alarm: key%d pressed\n", i + 1);
    alarm_key_push(i + 1);
    alarm_beep(ALARM_KEY_BEEP_HZ, ad->cfg.beep_ms);

    /* 뗄 때까지 기다림 (누르고 있는 동안 다시 인정하지 않음) */
    while (alarm_key_pressed(i))
        msleep(10);

    /* 뗄 때의 떨림 흡수 */
    msleep(ad->cfg.debounce_ms);

    return IRQ_HANDLED;
}

/* 위 반쪽 : ECHO 엣지 시각 기록 (시간이 정확해야 하므로 여기서) */
static irqreturn_t alarm_echo_isr(int irq, void *dev_id)
{
    ktime_t now = ktime_get();          /* 가장 먼저 시각부터 */
    u32 rio;
    int s;

    for (s = 0; s < ALARM_SENSOR_COUNT; s++)
        if (ad->irq_echo[s] == irq)
            break;
    if (s == ALARM_SENSOR_COUNT)
        return IRQ_NONE;

    rio = ioread32((void __iomem *)(ad->rio_base + RIO_SYNC_IN));

    if ((rio >> ad->cfg.echo_pin[s]) & 1) {
        /* 올라감: 시작 시각 */
        ad->echo_start[s] = now;
        return IRQ_HANDLED;
    }

    /* 내려감: 시작이 없으면 무시 */
    if (ad->echo_start[s] == 0)
        return IRQ_HANDLED;

    ad->echo_us[s] = (u32)ktime_us_delta(now, ad->echo_start[s]);
    ad->echo_start[s] = 0;

    return IRQ_WAKE_THREAD;             /* 계산은 스레드에서 */
}

/* 아래 반쪽 : µs → cm */
static irqreturn_t alarm_echo_thread(int irq, void *dev_id)
{
    int s;

    for (s = 0; s < ALARM_SENSOR_COUNT; s++)
        if (ad->irq_echo[s] == irq)
            break;
    if (s == ALARM_SENSOR_COUNT)
        return IRQ_NONE;

     ad->dist_cm[s] = ad->echo_us[s] / 58;

    ad->dist_cm[s] = ad->echo_us[s] / 58;

    if (s == ALARM_SENSOR_HAND) {
        unsigned long flags;

        spin_lock_irqsave(&ad->hand_lock, flags);
        if (ad->mode == ALARM_MODE_DORMANT)
            alarm_presence_update(ad->dist_cm[s]);
        else if (ad->measure)
            alarm_hand_update(ad->dist_cm[s]);
        /* ACTIVE + MEASURE OFF: 거리만 기록 (GET_DIST 용) */
        spin_unlock_irqrestore(&ad->hand_lock, flags);
    } else {
        alarm_door_update(ad->dist_cm[s]);      /* 문은 모드와 상관없이 항상 */
    }

    return IRQ_HANDLED;
}

/* ---------------- probe / remove ---------------- */

static int alarm_probe(struct platform_device *pdev)
{
    int ret, i;
    struct resource *res;

    ad = kmalloc(sizeof(*ad), GFP_KERNEL);
    if (!ad) {
        return -ENOMEM;
    }

    memset(ad, 0, sizeof(*ad));

    ad->dev = &pdev->dev;                   // pdev 안의 dev 의 주소

    ad->devt = MKDEV(ALARM_MAJOR, 0);       // 120번 + minor 0

    // --------------- DT 읽기 : 핀 번호
    ret = device_property_read_u32_array(ad->dev, "led-pins", ad->cfg.led_pin, ALARM_LED_COUNT);
    if (ret) {
        printk("alarm: led-pins read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32_array(ad->dev, "trigger-pins", ad->cfg.trig_pin, ALARM_SENSOR_COUNT);
    if (ret) {
        printk("alarm: trigger-pins read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32_array(ad->dev, "echo-pins", ad->cfg.echo_pin, ALARM_SENSOR_COUNT);
    if (ret) {
        printk("alarm: echo-pins read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32_array(ad->dev, "key-pins", ad->cfg.key_pin, ALARM_KEY_COUNT);
    if (ret) {
        printk("alarm: key-pins read failed %d\n", ret);
        goto err_free;
    }

    // --------------- 동작 파라미터 (공통)
    ret = device_property_read_u32(ad->dev, "poll-ms", &ad->cfg.poll_ms);
    if (ret) {
        printk("alarm: poll-ms read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "debounce-ms", &ad->cfg.debounce_ms);
    if (ret) {
        printk("alarm: debounce-ms read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "alarm-blink-ms", &ad->cfg.alarm_blink_ms);
    if (ret) {
        printk("alarm: alarm-blink-ms read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "beep-ms", &ad->cfg.beep_ms);
    if (ret) {
        printk("alarm: beep-ms read failed %d\n", ret);
        goto err_free;
    }

    // --------------- 문 센서
    ret = device_property_read_u32(ad->dev, "door-trip-cm", &ad->cfg.door_trip_cm);
    if (ret) {
        printk("alarm: door-trip-cm read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "door-block-count", &ad->cfg.door_block_count);
    if (ret) {
        printk("alarm: door-block-count read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "door-clear-count", &ad->cfg.door_clear_count);
    if (ret) {
        printk("alarm: door-clear-count read failed %d\n", ret);
        goto err_free;
    }

    // --------------- 손 센서 구간
    ret = device_property_read_u32_array(ad->dev, "zone-near-cm", ad->cfg.zone_near_cm, 2);
    if (ret) {
        printk("alarm: zone-near-cm read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32_array(ad->dev, "zone-mid-cm", ad->cfg.zone_mid_cm, 2);
    if (ret) {
        printk("alarm: zone-mid-cm read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32_array(ad->dev, "zone-far-cm", ad->cfg.zone_far_cm, 2);
    if (ret) {
        printk("alarm: zone-far-cm read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "zone-none-cm", &ad->cfg.zone_none_cm);
    if (ret) {
        printk("alarm: zone-none-cm read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32_array(ad->dev, "zone-stable", ad->cfg.zone_stable, 2);
    if (ret) {
        printk("alarm: zone-stable read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "zone-empty-count", &ad->cfg.zone_empty_count);
    if (ret) {
        printk("alarm: zone-empty-count read failed %d\n", ret);
        goto err_free;
    }

    // --------------- 깨우기
    ret = device_property_read_u32(ad->dev, "wake-cm", &ad->cfg.wake_cm);
    if (ret) {
        printk("alarm: wake-cm read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "wake-count", &ad->cfg.wake_count);
    if (ret) {
        printk("alarm: wake-count read failed %d\n", ret);
        goto err_free;
    }

    ret = device_property_read_u32(ad->dev, "wake-poll-ms", &ad->cfg.wake_poll_ms);
    if (ret) {
        printk("alarm: wake-poll-ms read failed %d\n", ret);
        goto err_free;
    }

    // --------------- 주소 범위 (DT reg 순서: io, rio, pads)
    res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
    if (!res) {
        printk("alarm: no mem resource 0 (io)\n");
        ret = -ENODEV;
        goto err_free;
    }
    ad->io_phy_base = res->start;
    ad->io_phy_size = res->end - res->start + 1;

    res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
    if (!res) {
        printk("alarm: no mem resource 1 (rio)\n");
        ret = -ENODEV;
        goto err_free;
    }
    ad->rio_phy_base = res->start;
    ad->rio_phy_size = res->end - res->start + 1;

    res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
    if (!res) {
        printk("alarm: no mem resource 2 (pads)\n");
        ret = -ENODEV;
        goto err_free;
    }
    ad->pads_phy_base = res->start;
    ad->pads_phy_size = res->end - res->start + 1;

    // --------------- IRQ 번호 (interrupts 순서: echo 2개 → key 3개)

    for (i = 0; i < ALARM_SENSOR_COUNT; i++) {
        ad->irq_echo[i] = platform_get_irq(pdev, i);
        if (ad->irq_echo[i] < 0) {
            ret = ad->irq_echo[i];
            goto err_free;
        }
    }

    for (i = 0; i < ALARM_KEY_COUNT; i++) {
        ad->irq_key[i] = platform_get_irq(pdev, ALARM_SENSOR_COUNT + i);
        if (ad->irq_key[i] < 0) {
            ret = ad->irq_key[i];
            goto err_free;
        }
    }

    // --------------- PWM (부저)
    ad->pwm = pwm_get(&pdev->dev, "buzzer");
    if (IS_ERR(ad->pwm)) {
        ret = PTR_ERR(ad->pwm);
        printk("alarm: pwm_get failed %d\n", ret);
        goto err_free;
    }
    alarm_buzzer_off();

    // --------------- 레지스터 매핑
    ad->io_base = (unsigned long)ioremap(ad->io_phy_base, ad->io_phy_size);
    if (!ad->io_base) {
        printk("alarm: ioremap io failed\n");
        ret = -ENOMEM;
        goto err_pwm;
    }

    ad->rio_base = (unsigned long)ioremap(ad->rio_phy_base, ad->rio_phy_size);
    if (!ad->rio_base) {
        printk("alarm: ioremap rio failed\n");
        ret = -ENOMEM;
        goto err_unmap_io;
    }

    ad->pads_base = (unsigned long)ioremap(ad->pads_phy_base, ad->pads_phy_size);
    if (!ad->pads_base) {
        printk("alarm: ioremap pads failed\n");
        ret = -ENOMEM;
        goto err_unmap_rio;
    }

    // --------------- 핀 설정
    for (i = 0; i < ALARM_LED_COUNT; i++)
        alarm_pin_output(ad->cfg.led_pin[i]);

    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        alarm_pin_output(ad->cfg.trig_pin[i]);

    for (i = 0; i < ALARM_KEY_COUNT; i++)
        alarm_pin_input(ad->cfg.key_pin[i], PADS_PUE);      /* 키: GND 배선, 풀업 */

    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        alarm_pin_input(ad->cfg.echo_pin[i], PADS_PDE);     /* ECHO: 평소 Low, 풀다운 */

    INIT_DELAYED_WORK(&ad->alarm_work, alarm_alarm_work);
    ad->alarm_pat = ALARM_PAT_OFF;

    INIT_DELAYED_WORK(&ad->beep_off_work, alarm_beep_off_work);
    INIT_DELAYED_WORK(&ad->trig_work, alarm_trig_work);
    mutex_init(&ad->beep_lock);
    mutex_init(&ad->mode_lock);
    spin_lock_init(&ad->hand_lock);
    spin_lock_init(&ad->key_lock);
    spin_lock_init(&ad->sens_lock);
    init_waitqueue_head(&ad->key_wq); // DECLEAR_WAIT_QUEUE_HAED와 같은 역할  -> ad->key_wq가 전역변수가 아니라 구조체의 맴버변수이기 때문에 호출 함수를 이걸로 선택함
    
    
    // --------------- 키 IRQ 등록
    for (i = 0; i < ALARM_KEY_COUNT; i++) {  
        ret = request_threaded_irq(ad->irq_key[i], alarm_key_isr, alarm_key_thread, IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "alarm-key", ad);     
        if (ret) {
            printk("alarm: request_threaded_irq key%d failed %d\n", i + 1, ret);
            while (--i >= 0)                            /* 이미 등록한 것만 해제 */
                free_irq(ad->irq_key[i], ad);
            goto err_pins;
        }
    }

    /* 시작은 DORMANT: 키 끄기 (mode 는 memset 으로 0 = DORMANT) */
    for (i = 0; i < ALARM_KEY_COUNT; i++)
        disable_irq(ad->irq_key[i]);


    // --------------- ECHO IRQ 등록 (양쪽 엣지)
    for (i = 0; i < ALARM_SENSOR_COUNT; i++) {
        ret = request_threaded_irq(ad->irq_echo[i], alarm_echo_isr, alarm_echo_thread, IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, "alarm-echo", ad);
        if (ret) {
            printk("alarm: request_threaded_irq echo%d failed %d\n", i, ret);
            while (--i >= 0)
                free_irq(ad->irq_echo[i], ad);
            goto err_irq;                   /* 키 IRQ 해제로 */
        }
    }

    // --------------- 장치 번호 예약 (120, minor 0~4)
    ret = register_chrdev_region(ad->devt, ALARM_MINOR_COUNT, "alarm");
    if (ret < 0) {
        printk("alarm: register_chrdev_region failed %d\n", ret);
        goto err_irq_echo;
    }

    // --------------- /dev/alarm (minor 0)
    ad->cdev[0] = cdev_alloc();
    if (!ad->cdev[0]) {
        ret = -ENOMEM;
        goto err_unreg;
    }
    ad->cdev[0]->ops = &alarm_ctrl_fops;
    ad->cdev[0]->owner = THIS_MODULE;

    ret = cdev_add(ad->cdev[0], MKDEV(ALARM_MAJOR, ALARM_MINOR_CTRL), 1);
    if (ret) {
        printk("alarm: cdev_add ctrl failed %d\n", ret);
        goto err_cdev;
    }

    // --------------- /dev/alarm_led (minor 1)
    ad->cdev[1] = cdev_alloc();
    if (!ad->cdev[1]) {
        ret = -ENOMEM;
        goto err_cdev;                  /* cdev[0]은 이미 등록됨 */
    }
    ad->cdev[1]->ops = &alarm_led_fops;
    ad->cdev[1]->owner = THIS_MODULE;

    ret = cdev_add(ad->cdev[1], MKDEV(ALARM_MAJOR, ALARM_MINOR_LED), 1);
    if (ret) {
        printk("alarm: cdev_add led failed %d\n", ret);
        goto err_cdev_led;              /* cdev[1] 메모리부터 풀기 */
    }

    // --------------- /dev/alarm_buzzer (minor 2)
    ad->cdev[2] = cdev_alloc();
    if (!ad->cdev[2]) {
        ret = -ENOMEM;
        goto err_cdev_led;              /* cdev[1]까지는 이미 등록됨 */
    }
    ad->cdev[2]->ops = &alarm_buzzer_fops;
    ad->cdev[2]->owner = THIS_MODULE;

    ret = cdev_add(ad->cdev[2], MKDEV(ALARM_MAJOR, ALARM_MINOR_BUZZER), 1);
    if (ret) {
        printk("alarm: cdev_add buzzer failed %d\n", ret);
        goto err_cdev_buzzer;           /* cdev[2] 메모리부터 풀기 */
    }

    // --------------- /dev/alarm_key (minor 3)
    ad->cdev[3] = cdev_alloc();
    if (!ad->cdev[3]) {
        ret = -ENOMEM;
        goto err_cdev_buzzer;           /* cdev[2]까지는 이미 등록됨 */
    }
    ad->cdev[3]->ops = &alarm_key_fops;
    ad->cdev[3]->owner = THIS_MODULE;

    ret = cdev_add(ad->cdev[3], MKDEV(ALARM_MAJOR, ALARM_MINOR_KEY), 1);
    if (ret) {
        printk("alarm: cdev_add key failed %d\n", ret);
        goto err_cdev_key;              /* cdev[3] 메모리부터 풀기 */
    }

    // --------------- (minor 4)
    ad->cdev[4] = cdev_alloc();
    if (!ad->cdev[4]) {
        ret = -ENOMEM;
        goto err_cdev_key;
    }
    ad->cdev[4]->ops = &alarm_ultra_fops;
    ad->cdev[4]->owner = THIS_MODULE;

    ret = cdev_add(ad->cdev[4], MKDEV(ALARM_MAJOR, ALARM_MINOR_ULTRA), 1);
    if (ret) {
        printk("alarm: cdev_add ultra failed %d\n", ret);
        goto err_cdev_ultra;
    }

    // --------------- 확인용 출력
    printk("alarm: io   phy=%pa size=%pa\n", &ad->io_phy_base, &ad->io_phy_size);
    printk("alarm: rio  phy=%pa size=%pa\n", &ad->rio_phy_base, &ad->rio_phy_size);
    printk("alarm: pads phy=%pa size=%pa\n", &ad->pads_phy_base, &ad->pads_phy_size);
    printk("alarm: irq echo=%d,%d key=%d,%d,%d\n", ad->irq_echo[0], ad->irq_echo[1], ad->irq_key[0], ad->irq_key[1], ad->irq_key[2]);
    printk("alarm: pins led=%u,%u,%u trig=%u,%u echo=%u,%u key=%u,%u,%u\n", ad->cfg.led_pin[0], ad->cfg.led_pin[1], ad->cfg.led_pin[2], ad->cfg.trig_pin[0], ad->cfg.trig_pin[1], ad->cfg.echo_pin[0], ad->cfg.echo_pin[1], ad->cfg.key_pin[0], ad->cfg.key_pin[1], ad->cfg.key_pin[2]);
    
    /* 스스로 다시 예약: 대기 중이면 느리게 */
    schedule_delayed_work(&ad->trig_work, msecs_to_jiffies(ad->mode == ALARM_MODE_ACTIVE ? ad->cfg.poll_ms : ad->cfg.wake_poll_ms));
    printk("alarm: probe done (major %d, minor 0-3)\n", ALARM_MAJOR);

    return 0;


err_cdev_ultra:
    cdev_del(ad->cdev[4]);
err_cdev_key:
    cdev_del(ad->cdev[3]);
err_cdev_buzzer:
    cdev_del(ad->cdev[2]);
err_cdev_led:
    cdev_del(ad->cdev[1]);
err_cdev:
    cdev_del(ad->cdev[0]);
err_unreg:
    unregister_chrdev_region(ad->devt, ALARM_MINOR_COUNT);
err_irq_echo:                               /* 새로 */
    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        free_irq(ad->irq_echo[i], ad);
err_irq:
    for (i = 0; i < ALARM_KEY_COUNT; i++)
        free_irq(ad->irq_key[i], ad);
err_pins:
    alarm_pins_off();                   /* 매핑이 살아 있을 때 출력 끄기 */
    iounmap((void __iomem *)ad->pads_base);
err_unmap_rio:
    iounmap((void __iomem *)ad->rio_base);
err_unmap_io:
    iounmap((void __iomem *)ad->io_base);
err_pwm:
    pwm_put(ad->pwm);
err_free:
    kfree(ad);
    ad = NULL;
    return ret;
}

static int alarm_remove(struct platform_device *pdev)
{
    int i;

    /* 장치 파일 통로부터 막기 (만든 순서의 반대) */
    cdev_del(ad->cdev[4]);
    cdev_del(ad->cdev[3]);
    cdev_del(ad->cdev[2]);
    cdev_del(ad->cdev[1]);
    cdev_del(ad->cdev[0]);

    /* 키 IRQ 해제 (핸들러가 레지스터를 읽으니 iounmap 전에) */
    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        free_irq(ad->irq_echo[i], ad);
    for (i = 0; i < ALARM_KEY_COUNT; i++)
        free_irq(ad->irq_key[i], ad);

    /* 남은 부저 끄기 예약 취소 (pwm_put, kfree 전에) */
    cancel_delayed_work_sync(&ad->alarm_work);
    cancel_delayed_work_sync(&ad->trig_work);
    cancel_delayed_work_sync(&ad->beep_off_work);

    unregister_chrdev_region(ad->devt, ALARM_MINOR_COUNT);

    /* 출력 핀 끄기 (iounmap 전에) */
    alarm_pins_off();
    iounmap((void __iomem *)ad->pads_base);
    iounmap((void __iomem *)ad->rio_base);
    iounmap((void __iomem *)ad->io_base);

    /* 부저 끄고 PWM 돌려주기 */
    alarm_buzzer_off();
    pwm_put(ad->pwm);

    kfree(ad);
    ad = NULL;

    printk("alarm: removed\n");
    return 0;
}


static const struct of_device_id alarm_of_match[] = {
    { .compatible = ALARM_COMPATIBLE },
    { },
};
MODULE_DEVICE_TABLE(of, alarm_of_match);

static struct platform_driver alarm_driver = {
    .probe  = alarm_probe,
    .remove = alarm_remove,
    .driver = {
        .name           = "alarm_drv",
        .owner          = THIS_MODULE,
        .of_match_table = alarm_of_match,
    },
};

module_platform_driver(alarm_driver);

MODULE_LICENSE("GPL");
