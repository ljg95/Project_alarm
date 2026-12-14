/*
 * alarm_key.c : /dev/alarm_key (minor 3)
 *   키 IRQ(threaded) → 디바운스 → 키 큐 → read 로 앱에 전달
 */
#include "alarm_drv.h"

/* ---------------- 키 큐 ---------------- */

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

/* 큐 비우기 (ACTIVE 로 갈 때: 대기 중 쌓인 키 버림) */
static void alarm_key_flush(void)
{
    unsigned long flags;

    spin_lock_irqsave(&ad->key_lock, flags);
    ad->key_head = ad->key_tail = ad->key_count = 0;
    spin_unlock_irqrestore(&ad->key_lock, flags);
}

/* ---------------- 키 IRQ ---------------- */

/* 키가 눌려 있으면 1 (풀업 + GND 배선 → 0 = 눌림) */
static int alarm_key_pressed(int i)
{
    u32 rio = ioread32(RIO_REG(RIO_SYNC_IN));

    return !((rio >> ad->cfg.key_pin[i]) & 1);
}

/* 위 반쪽 : 인터럽트 문맥. 짧게, 잠들면 안 됨 */
static irqreturn_t alarm_key_isr(int irq, void *dev_id)
{
    return IRQ_WAKE_THREAD;             /* 아래 반쪽(스레드) 깨우기 */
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
    alarm_beep(ALARM_KEY_BEEP_HZ, ad->cfg.beep_ms);     /* alarm_buzzer.c */

    /* 뗄 때까지 기다림 (누르고 있는 동안 다시 인정하지 않음) */
    while (alarm_key_pressed(i))
        msleep(10);

    /* 뗄 때의 떨림 흡수 */
    msleep(ad->cfg.debounce_ms);

    return IRQ_HANDLED;
}

/* 키 IRQ 3개 등록. 시작은 DORMANT 라서 등록하자마자 꺼 둠 */
int alarm_key_irq_request(void)
{
    int i, ret;

    for (i = 0; i < ALARM_KEY_COUNT; i++) {
        ret = request_threaded_irq(ad->irq_key[i], alarm_key_isr, alarm_key_thread,
                                   IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "alarm-key", ad);
        if (ret) {
            printk("alarm: request_threaded_irq key%d failed %d\n", i + 1, ret);
            while (--i >= 0)                    /* 이미 등록한 것만 해제 */
                free_irq(ad->irq_key[i], ad);
            return ret;
        }
    }

    for (i = 0; i < ALARM_KEY_COUNT; i++)
        disable_irq(ad->irq_key[i]);

    return 0;
}

void alarm_key_irq_free(void)
{
    int i;

    for (i = 0; i < ALARM_KEY_COUNT; i++)
        free_irq(ad->irq_key[i], ad);
}

/* on = 1 (ACTIVE): 쌓인 키 버리고 IRQ 켜기, on = 0 (DORMANT): IRQ 끄기
 * mode_lock 잡은 상태에서 부름 (켜기/끄기 횟수가 짝이 맞아야 함) */
void alarm_key_enable(int on)
{
    int i;

    if (on) {
        alarm_key_flush();
        for (i = 0; i < ALARM_KEY_COUNT; i++)
            enable_irq(ad->irq_key[i]);
    } else {
        for (i = 0; i < ALARM_KEY_COUNT; i++)
            disable_irq(ad->irq_key[i]);        /* 실행 중인 키 처리가 끝날 때까지 기다림 */
    }
}

void alarm_key_init(void)
{
    spin_lock_init(&ad->key_lock);
    init_waitqueue_head(&ad->key_wq);   /* DECLARE_WAIT_QUEUE_HEAD 와 같은 역할 (구조체 멤버라 이 함수로) */
}

/* ---------------- 파일 연산 ---------------- */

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

const struct file_operations alarm_key_fops = {
    .owner   = THIS_MODULE,
    .open    = alarm_key_open,
    .release = alarm_key_release,
    .read    = alarm_key_read,
};
