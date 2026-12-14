/*
 * alarm_main.c : probe / remove
 *   DT 읽기 → 주소/IRQ/PWM 얻기 → ioremap → 핀 설정 → 장치별 초기화
 *   → IRQ 등록 → 장치 번호/cdev 등록 → 초음파 측정 시작
 * remove 는 이 순서를 거꾸로 되돌림
 */
#include "alarm_drv.h"

struct alarm_dev *ad;       /* 모든 파일이 같이 쓰는 장치 정보 (헤더에 extern) */

/* minor 번호 → 그 장치의 fops (각 장치 파일에 있음) */
static const struct file_operations *alarm_fops[ALARM_MINOR_COUNT] = {
    [ALARM_MINOR_CTRL]   = &alarm_ctrl_fops,
    [ALARM_MINOR_LED]    = &alarm_led_fops,
    [ALARM_MINOR_BUZZER] = &alarm_buzzer_fops,
    [ALARM_MINOR_KEY]    = &alarm_key_fops,
    [ALARM_MINOR_ULTRA]  = &alarm_ultra_fops,
};

/* ---------------- DT 읽기 ---------------- */

/* 읽을 속성을 표로 만들어 한꺼번에 읽음 (count 1 이면 값 하나) */
static int alarm_read_dt(void)
{
    struct alarm_config *c = &ad->cfg;
    const struct alarm_prop props[] = {
        /* 핀 번호 */
        { "led-pins",         c->led_pin,           ALARM_LED_COUNT },
        { "trigger-pins",     c->trig_pin,          ALARM_SENSOR_COUNT },
        { "echo-pins",        c->echo_pin,          ALARM_SENSOR_COUNT },
        { "key-pins",         c->key_pin,           ALARM_KEY_COUNT },
        /* 공통 */
        { "poll-ms",          &c->poll_ms,          1 },
        { "debounce-ms",      &c->debounce_ms,      1 },
        { "alarm-blink-ms",   &c->alarm_blink_ms,   1 },
        { "beep-ms",          &c->beep_ms,          1 },
        /* 문 센서 */
        { "door-trip-cm",     &c->door_trip_cm,     1 },
        { "door-block-count", &c->door_block_count, 1 },
        { "door-clear-count", &c->door_clear_count, 1 },
        /* 손 센서 구간 */
        { "zone-near-cm",     c->zone_near_cm,      2 },
        { "zone-mid-cm",      c->zone_mid_cm,       2 },
        { "zone-far-cm",      c->zone_far_cm,       2 },
        { "zone-none-cm",     &c->zone_none_cm,     1 },
        { "zone-stable",      c->zone_stable,       2 },
        { "zone-empty-count", &c->zone_empty_count, 1 },
        /* 깨우기 */
        { "wake-cm",          &c->wake_cm,          1 },
        { "wake-count",       &c->wake_count,       1 },
        { "wake-poll-ms",     &c->wake_poll_ms,     1 },
    };
    int i, ret;

    for (i = 0; i < ARRAY_SIZE(props); i++) {
        ret = device_property_read_u32_array(ad->dev, props[i].name, props[i].val, props[i].count);
        if (ret) {
            printk("alarm: %s read failed %d\n", props[i].name, ret);
            return ret;
        }
    }

    /* 구간 기록 배열(hand_hist)보다 M 이 크면 배열 밖을 씀 → 미리 막기 */
    if (c->zone_stable[1] == 0 || c->zone_stable[1] > ALARM_ZONE_HIST_MAX) {
        printk("alarm: zone-stable M must be 1~%d\n", ALARM_ZONE_HIST_MAX);
        return -EINVAL;
    }
    return 0;
}

/* DT reg 의 idx 번째 주소 범위 */
static int alarm_get_mem(struct platform_device *pdev, int idx,
                         resource_size_t *base, resource_size_t *size)
{
    struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, idx);

    if (!res) {
        printk("alarm: no mem resource %d\n", idx);
        return -ENODEV;
    }
    *base = res->start;
    *size = res->end - res->start + 1;
    return 0;
}

/* DT interrupts 순서: echo 2개 → key 3개 */
static int alarm_get_irqs(struct platform_device *pdev)
{
    int i;

    for (i = 0; i < ALARM_SENSOR_COUNT; i++) {
        ad->irq_echo[i] = platform_get_irq(pdev, i);
        if (ad->irq_echo[i] < 0)
            return ad->irq_echo[i];
    }
    for (i = 0; i < ALARM_KEY_COUNT; i++) {
        ad->irq_key[i] = platform_get_irq(pdev, ALARM_SENSOR_COUNT + i);
        if (ad->irq_key[i] < 0)
            return ad->irq_key[i];
    }
    return 0;
}

/* ---------------- 핀 설정 ---------------- */

/* 출력 핀으로 설정 (LED, TRIG). 처음 값은 Low */
static void alarm_pin_output(unsigned int pin)
{
    u32 v;

    /* 출력 켜기 전에 값을 Low로 */
    iowrite32(1 << pin, RIO_REG(RIO_CLR_OUT));

    /* PADS : 출력 허용, 입력 켬(되읽기용), 풀 없음 */
    v = ioread32(PADS_REG(PADS_GPIOn(pin)));
    v &= ~PADS_OD;
    v |= PADS_IE;
    v &= ~(PADS_PUE | PADS_PDE);
    iowrite32(v, PADS_REG(PADS_GPIOn(pin)));

    /* CTRL : 기능 = SYS_RIO */
    v = ioread32(IO_REG(IO_GPIOn_CTRL(pin)));
    v &= ~CTRL_FUNCSEL_MASK;
    v |= FUNCSEL_RIO;
    iowrite32(v, IO_REG(IO_GPIOn_CTRL(pin)));

    /* 마지막에 출력 켜기 */
    iowrite32(1 << pin, RIO_REG(RIO_SET_OE));
}

/* 입력 핀으로 설정 (KEY, ECHO). pull = PADS_PUE / PADS_PDE / 0 */
static void alarm_pin_input(unsigned int pin, u32 pull)
{
    u32 v;

    /* 출력 끄기 */
    iowrite32(1 << pin, RIO_REG(RIO_CLR_OE));

    /* PADS : 입력 켬, 풀은 둘 다 끄고 원하는 것만 */
    v = ioread32(PADS_REG(PADS_GPIOn(pin)));
    v &= ~PADS_OD;
    v |= PADS_IE;
    v &= ~(PADS_PUE | PADS_PDE);
    v |= pull;
    iowrite32(v, PADS_REG(PADS_GPIOn(pin)));

    /* CTRL : 기능 = SYS_RIO */
    v = ioread32(IO_REG(IO_GPIOn_CTRL(pin)));
    v &= ~CTRL_FUNCSEL_MASK;
    v |= FUNCSEL_RIO;
    iowrite32(v, IO_REG(IO_GPIOn_CTRL(pin)));
}

static void alarm_pins_setup(void)
{
    int i;

    for (i = 0; i < ALARM_LED_COUNT; i++)
        alarm_pin_output(ad->cfg.led_pin[i]);

    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        alarm_pin_output(ad->cfg.trig_pin[i]);

    for (i = 0; i < ALARM_KEY_COUNT; i++)
        alarm_pin_input(ad->cfg.key_pin[i], PADS_PUE);      /* 키: GND 배선, 풀업 */

    for (i = 0; i < ALARM_SENSOR_COUNT; i++)
        alarm_pin_input(ad->cfg.echo_pin[i], PADS_PDE);     /* ECHO: 평소 Low, 풀다운 */
}

/* 출력 핀(LED, TRIG)을 Low로 만들고 출력 끄기 */
static void alarm_pins_off(void)
{
    int i;

    for (i = 0; i < ALARM_LED_COUNT; i++) {
        iowrite32(1 << ad->cfg.led_pin[i], RIO_REG(RIO_CLR_OUT));
        iowrite32(1 << ad->cfg.led_pin[i], RIO_REG(RIO_CLR_OE));
    }
    for (i = 0; i < ALARM_SENSOR_COUNT; i++) {
        iowrite32(1 << ad->cfg.trig_pin[i], RIO_REG(RIO_CLR_OUT));
        iowrite32(1 << ad->cfg.trig_pin[i], RIO_REG(RIO_CLR_OE));
    }
}

/* ---------------- cdev ---------------- */

/* minor 0~4 를 차례로 등록. 중간에 실패하면 앞에서 등록한 것만 지움 */
static int alarm_cdev_add_all(void)
{
    int i, ret;

    for (i = 0; i < ALARM_MINOR_COUNT; i++) {
        ad->cdev[i] = cdev_alloc();
        if (!ad->cdev[i]) {
            ret = -ENOMEM;
            goto err;
        }
        ad->cdev[i]->ops = alarm_fops[i];
        ad->cdev[i]->owner = THIS_MODULE;

        ret = cdev_add(ad->cdev[i], MKDEV(ALARM_MAJOR, i), 1);
        if (ret) {
            printk("alarm: cdev_add minor %d failed %d\n", i, ret);
            cdev_del(ad->cdev[i]);          /* 이번 것 메모리 풀기 */
            goto err;
        }
    }
    return 0;

err:
    while (--i >= 0)
        cdev_del(ad->cdev[i]);
    return ret;
}

/* 만든 순서의 반대로 지움 */
static void alarm_cdev_del_all(void)
{
    int i;

    for (i = ALARM_MINOR_COUNT - 1; i >= 0; i--)
        cdev_del(ad->cdev[i]);
}

/* ---------------- probe / remove ---------------- */

static int alarm_probe(struct platform_device *pdev)
{
    int ret;

    ad = kmalloc(sizeof(*ad), GFP_KERNEL);
    if (!ad)
        return -ENOMEM;
    memset(ad, 0, sizeof(*ad));

    ad->dev = &pdev->dev;                   /* pdev 안의 dev 의 주소 */
    ad->devt = MKDEV(ALARM_MAJOR, 0);       /* 120번 + minor 0 */

    // --------------- DT 값, 주소 범위, IRQ 번호
    ret = alarm_read_dt();
    if (ret)
        goto err_free;

    ret = alarm_get_mem(pdev, 0, &ad->io_phy_base, &ad->io_phy_size);       /* IO_BANK0 */
    if (ret)
        goto err_free;
    ret = alarm_get_mem(pdev, 1, &ad->rio_phy_base, &ad->rio_phy_size);     /* SYS_RIO0 */
    if (ret)
        goto err_free;
    ret = alarm_get_mem(pdev, 2, &ad->pads_phy_base, &ad->pads_phy_size);   /* PADS_BANK0 */
    if (ret)
        goto err_free;

    ret = alarm_get_irqs(pdev);
    if (ret)
        goto err_free;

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
    alarm_pins_setup();

    // --------------- 장치별 커널 객체 초기화 (락, 작업, 대기 큐)
    alarm_ctrl_init();
    alarm_buzzer_init();
    alarm_key_init();
    alarm_ultra_init();

    // --------------- IRQ 등록 (키는 DORMANT 라서 등록 후 꺼 둠)
    ret = alarm_key_irq_request();
    if (ret)
        goto err_works;

    ret = alarm_echo_irq_request();
    if (ret)
        goto err_key_irq;

    // --------------- 장치 번호 예약 (120, minor 0~4) + cdev
    ret = register_chrdev_region(ad->devt, ALARM_MINOR_COUNT, "alarm");
    if (ret < 0) {
        printk("alarm: register_chrdev_region failed %d\n", ret);
        goto err_echo_irq;
    }

    ret = alarm_cdev_add_all();
    if (ret)
        goto err_unreg;

    // --------------- 확인용 출력
    printk("alarm: io   phy=%pa size=%pa\n", &ad->io_phy_base, &ad->io_phy_size);
    printk("alarm: rio  phy=%pa size=%pa\n", &ad->rio_phy_base, &ad->rio_phy_size);
    printk("alarm: pads phy=%pa size=%pa\n", &ad->pads_phy_base, &ad->pads_phy_size);
    printk("alarm: irq echo=%d,%d key=%d,%d,%d\n",
           ad->irq_echo[0], ad->irq_echo[1], ad->irq_key[0], ad->irq_key[1], ad->irq_key[2]);
    printk("alarm: pins led=%u,%u,%u trig=%u,%u echo=%u,%u key=%u,%u,%u\n",
           ad->cfg.led_pin[0], ad->cfg.led_pin[1], ad->cfg.led_pin[2],
           ad->cfg.trig_pin[0], ad->cfg.trig_pin[1],
           ad->cfg.echo_pin[0], ad->cfg.echo_pin[1],
           ad->cfg.key_pin[0], ad->cfg.key_pin[1], ad->cfg.key_pin[2]);

    // --------------- 초음파 측정 시작 (모든 준비가 끝난 뒤)
    alarm_ultra_start();

    printk("alarm: probe done (major %d, minor 0-%d)\n", ALARM_MAJOR, ALARM_MINOR_COUNT - 1);
    return 0;

err_unreg:
    unregister_chrdev_region(ad->devt, ALARM_MINOR_COUNT);
err_echo_irq:
    alarm_echo_irq_free();
err_key_irq:
    alarm_key_irq_free();
err_works:
    alarm_ultra_exit();                     /* 예약된 작업 취소 */
    alarm_buzzer_exit();
    alarm_pins_off();                       /* 매핑이 살아 있을 때 출력 끄기 */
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
    /* 1) 장치 파일 통로부터 막기 */
    alarm_cdev_del_all();
    unregister_chrdev_region(ad->devt, ALARM_MINOR_COUNT);

    /* 2) IRQ 해제: 실행 중인 스레드 핸들러가 끝날 때까지 기다림
     *    (키 스레드가 비프 끄기 작업을 예약할 수 있으니 작업 취소보다 먼저) */
    alarm_echo_irq_free();
    alarm_key_irq_free();

    /* 3) 남은 작업 취소 + 부저 끄기 (레지스터를 만지니 iounmap 전에) */
    alarm_ultra_exit();
    alarm_buzzer_exit();

    /* 4) 출력 핀 끄고 매핑 해제 */
    alarm_pins_off();
    iounmap((void __iomem *)ad->pads_base);
    iounmap((void __iomem *)ad->rio_base);
    iounmap((void __iomem *)ad->io_base);

    /* 5) PWM 돌려주고 메모리 해제 */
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
