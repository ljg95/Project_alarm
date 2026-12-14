/*
 * alarm_ultra.c : /dev/alarm_ultra (minor 4)
 *   초음파 2개 (손, 문)
 *   TRIG 주기 펄스(delayed_work) → ECHO IRQ(양쪽 엣지) → 거리 계산
 *   → 손: 접근 감지(DORMANT) / 구간 인식(ACTIVE + MEASURE)
 *   → 문: 막힘/비워짐 판정 (항상)
 *   → 센서 이벤트 큐 + SIGIO 로 앱에 알림
 */
#include "alarm_drv.h"

/* ---------------- 센서 이벤트 큐 ---------------- */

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

/* ---------------- 손 센서 ---------------- */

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

/* DORMANT: 접근 감지 (모드마다 한 번만 보냄) */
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

/* ACTIVE + MEASURE: 손 센서 측정 하나 처리 (N-of-M 구간 인식) */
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
            alarm_sens_push(ALARM_SENSOR_HAND, ALARM_EVT_ZONE, z);

            ad->hand_state = HAND_WAIT_EMPTY;   /* 손 뺄 때까지 대기 */
            ad->hand_empty = 0;
            return;
        }
    }
}

/* 모드가 바뀔 때 손 센서 상태 정리 (ctrl 의 SET_MODE 에서 mode_lock 잡고 부름) */
void alarm_hand_set_mode(int mode)
{
    unsigned long flags;

    spin_lock_irqsave(&ad->hand_lock, flags);
    ad->mode = mode;
    ad->measure = 0;                        /* 모드가 바뀌면 측정은 꺼진 상태로 */
    ad->presence_cnt = 0;
    ad->presence_sent = 0;
    alarm_hand_reset();
    spin_unlock_irqrestore(&ad->hand_lock, flags);
}

/* ---------------- 문 센서 ---------------- */

/* 문 센서 측정 하나 처리: 가까움 연속 → 막힘, 멂 연속 → 비워짐 */
static void alarm_door_update(u32 cm)
{
    if (cm < ad->cfg.door_trip_cm) {
        ad->door_blk++;
        ad->door_clr = 0;
        if (!ad->door_blocked && ad->door_blk >= ad->cfg.door_block_count) {
            ad->door_blocked = 1;
            printk("alarm: door blocked\n");
            alarm_sens_push(ALARM_SENSOR_DOOR, ALARM_EVT_DOOR_BLOCKED, 0);
        }
    } else {
        ad->door_clr++;
        ad->door_blk = 0;
        if (ad->door_blocked && ad->door_clr >= ad->cfg.door_clear_count) {
            ad->door_blocked = 0;
            printk("alarm: door cleared\n");
            alarm_sens_push(ALARM_SENSOR_DOOR, ALARM_EVT_DOOR_CLEARED, 0);
        }
    }
}

/* ---------------- TRIG / ECHO ---------------- */

/* poll-ms 마다 실행: 센서 하나에 TRIG 펄스를 보내고 다음 차례를 예약 */
static void alarm_trig_work(struct work_struct *work)
{
    int s = ad->trig_next;
    u32 bit = 1 << ad->cfg.trig_pin[s];

    ad->echo_start[s] = 0;              /* 이전 측정 찌꺼기 지우기 */

    /* 10us High 펄스 */
    iowrite32(bit, RIO_REG(RIO_SET_OUT));
    udelay(10);
    iowrite32(bit, RIO_REG(RIO_CLR_OUT));

    /* 다음은 다른 센서 */
    ad->trig_next = !s;

    /* 스스로 다시 예약 → 주기 실행 */
    schedule_delayed_work(&ad->trig_work, msecs_to_jiffies(ad->cfg.poll_ms));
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

    rio = ioread32(RIO_REG(RIO_SYNC_IN));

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

/* 아래 반쪽 : us → cm, 센서별 판정 */
static irqreturn_t alarm_echo_thread(int irq, void *dev_id)
{
    unsigned long flags;
    int s;

    for (s = 0; s < ALARM_SENSOR_COUNT; s++)
        if (ad->irq_echo[s] == irq)
            break;
    if (s == ALARM_SENSOR_COUNT)
        return IRQ_NONE;

    ad->dist_cm[s] = ad->echo_us[s] / 58;

    if (s == ALARM_SENSOR_HAND) {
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

/* ECHO IRQ 2개 등록 (양쪽 엣지) */
int alarm_echo_irq_request(void)
{
    int i, ret;

    for (i = 0; i < ALARM_SENSOR_COUNT; i++) {
        ret = request_threaded_irq(ad->irq_echo[i], alarm_echo_isr, alarm_echo_thread,
                                   IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, "alarm-echo", ad);
        if (ret) {
            printk("alarm: request_threaded_irq echo%d failed %d\n", i, ret);
            while (--i >= 0)
                free_irq(ad->irq_echo[i], ad);
            return ret;
        }
    }
    return 0;
}

void alarm_echo_irq_free(void)
{
    int i;

    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        free_irq(ad->irq_echo[i], ad);
}

/* ---------------- 초기화 / 시작 / 정리 ---------------- */

void alarm_ultra_init(void)
{
    spin_lock_init(&ad->hand_lock);
    spin_lock_init(&ad->sens_lock);
    INIT_DELAYED_WORK(&ad->trig_work, alarm_trig_work);
}

/* 첫 TRIG 예약 → 이후 trig_work 가 스스로 반복 */
void alarm_ultra_start(void)
{
    schedule_delayed_work(&ad->trig_work, msecs_to_jiffies(ad->cfg.poll_ms));
}

void alarm_ultra_exit(void)
{
    cancel_delayed_work_sync(&ad->trig_work);
}

/* ---------------- 파일 연산 ---------------- */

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

const struct file_operations alarm_ultra_fops = {
    .owner          = THIS_MODULE,
    .open           = alarm_ultra_open,
    .release        = alarm_ultra_release,
    .unlocked_ioctl = alarm_ultra_ioctl,
    .fasync         = alarm_ultra_fasync,
};
