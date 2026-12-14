#ifndef ALARM_DRV_H
#define ALARM_DRV_H

/*
 * 드라이버 내부 전용 헤더
 *   - 앱과 같이 쓰는 값(ioctl 번호, 공용 구조체)은 include/alarm_ioctl.h
 *   - 커널 안에서만 쓰는 값(레지스터, struct alarm_dev, 함수 선언)은 여기
 * 드라이버의 모든 .c 파일은 이 헤더 하나만 include 하면 됨
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/fs.h>           /* register_chrdev_region, MKDEV */
#include <linux/cdev.h>         /* cdev_alloc, cdev_add, cdev_del */
#include <linux/uaccess.h>      /* copy_to_user, copy_from_user */
#include <linux/property.h>
#include <linux/io.h>
#include <linux/pwm.h>
#include <linux/workqueue.h>
#include <linux/interrupt.h>
#include <linux/delay.h>        /* msleep, udelay */
#include <linux/spinlock.h>
#include <linux/ktime.h>        /* ktime_get, ktime_to_ms */
#include <linux/wait.h>
#include <linux/sched.h>        /* TASK_INTERRUPTIBLE 등 */
#include <linux/mutex.h>
#include <linux/poll.h>         /* POLL_IN */

#include "alarm_ioctl.h"

/* ================= RP1 레지스터 오프셋 (수업 코드 기준) ================= */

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

/* 레지스터 주소 만들기: base(unsigned long) + 오프셋 → ioread32/iowrite32 에 넘길 주소 */
#define IO_REG(off)         ((void __iomem *)(ad->io_base + (off)))
#define RIO_REG(off)        ((void __iomem *)(ad->rio_base + (off)))
#define PADS_REG(off)       ((void __iomem *)(ad->pads_base + (off)))

/* ================= 소리 ================= */

#define ALARM_KEY_BEEP_HZ    2000       /* 키 누를 때 삑 소리 */
#define ALARM_FAIL_HZ        2500       /* 실패 경보 음 */
#define ALARM_SIREN_HZ_HIGH  2500       /* 사이렌 높은 음 */
#define ALARM_SIREN_HZ_LOW   1500       /* 사이렌 낮은 음 */

/* ================= 손 구간 인식 ================= */

#define ALARM_ZONE_GAP          4       /* 구간 사이 완충 지대 (드라이버 내부용) */
#define ALARM_ZONE_HIST_MAX     16      /* zone-stable 의 M 최대값 */

#define HAND_WAIT_EMPTY         0       /* 손을 뺄 때까지 기다림 (memset 0 = 시작 상태) */
#define HAND_READY              1       /* 다음 구간을 받을 준비 */

/* ================= 구조체 ================= */

/* DT 속성 하나: 이름, 저장할 곳, 개수 (probe 에서 표로 한꺼번에 읽을 때 사용) */
struct alarm_prop {
    const char *name;
    u32 *val;
    int count;
};

/* 드라이버 전체 정보: probe 에서 kmalloc, 모든 파일이 전역 ad 로 같이 씀 */
struct alarm_dev {
    /* ---- 공통 (alarm_main.c) ---- */
    struct device *dev;
    dev_t devt;
    struct cdev *cdev[ALARM_MINOR_COUNT];
    struct alarm_config cfg;                /* DT 에서 읽은 값 */

    resource_size_t io_phy_base;
    resource_size_t io_phy_size;
    resource_size_t rio_phy_base;
    resource_size_t rio_phy_size;
    resource_size_t pads_phy_base;
    resource_size_t pads_phy_size;

    unsigned long io_base;
    unsigned long rio_base;
    unsigned long pads_base;

    /* ---- /dev/alarm (alarm_ctrl.c) ---- */
    int mode;                               /* ALARM_MODE_*, memset 0 = DORMANT */
    struct mutex mode_lock;                 /* 모드 전환 과정 전체 */

    /* ---- /dev/alarm_buzzer (alarm_buzzer.c) ---- */
    struct pwm_device *pwm;
    struct mutex beep_lock;                 /* 부저 켜기/끄기 순서 보호 (잠들 수 있음) */
    struct delayed_work beep_off_work;      /* 비프 끄기 예약 */
    struct delayed_work alarm_work;         /* 경보 패턴 */
    int alarm_pat;                          /* ALARM_PAT_* (beep_lock 으로 보호) */
    int alarm_phase;                        /* 0/1 번갈아 */

    /* ---- /dev/alarm_key (alarm_key.c) ---- */
    int irq_key[ALARM_KEY_COUNT];           /* key1, key2, key3 */
    int key_state[ALARM_KEY_COUNT];         /* 안정된 상태: 1 = 눌림, 0 = 뗌 */
    struct alarm_key_event key_buf[ALARM_KEY_QUEUE];
    int key_head;                           /* 다음에 넣을 칸 */
    int key_tail;                           /* 다음에 꺼낼 칸 */
    int key_count;                          /* 쌓인 개수 */
    spinlock_t key_lock;                    /* 위 4개를 지킴 */
    wait_queue_head_t key_wq;               /* read 가 키를 기다리며 자는 곳 */

    /* ---- /dev/alarm_ultra (alarm_ultra.c) ---- */
    int irq_echo[ALARM_SENSOR_COUNT];       /* [0] 손, [1] 문 */
    struct delayed_work trig_work;          /* TRIG 주기 펄스 */
    int trig_next;                          /* 다음에 쏠 센서: 0 = 손, 1 = 문 */
    ktime_t echo_start[ALARM_SENSOR_COUNT]; /* ECHO 올라간 시각 (0 = 아직 없음) */
    u32 echo_us[ALARM_SENSOR_COUNT];        /* 마지막 펄스 길이 (us) */
    u32 dist_cm[ALARM_SENSOR_COUNT];        /* 마지막 거리 (cm) */

    /* 손: 구간 인식기 + 접근 감지 (hand_lock 으로 보호) */
    int measure;                            /* 1 = 구간 인식 ON */
    int presence_cnt;                       /* wake-cm 보다 가까운 연속 횟수 */
    int presence_sent;                      /* 1 = 이번 모드에서 이미 보냄 */
    int hand_state;                         /* HAND_WAIT_EMPTY / HAND_READY */
    int hand_empty;                         /* NONE 연속 횟수 */
    u8  hand_hist[ALARM_ZONE_HIST_MAX];     /* 최근 구간 기록 (원형) */
    int hand_hist_pos;                      /* 다음에 쓸 칸 */
    int hand_hist_cnt;                      /* 쌓인 개수 (최대 M) */
    spinlock_t hand_lock;                   /* mode, measure, presence, 손 인식기 */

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
};

/* alarm_main.c 에 실제 변수, 나머지 파일은 이 선언으로 같이 씀 */
extern struct alarm_dev *ad;

/* ================= 파일별 함수 ================= */

/* alarm_ctrl.c : /dev/alarm (minor 0) */
extern const struct file_operations alarm_ctrl_fops;
void alarm_ctrl_init(void);

/* alarm_led.c : /dev/alarm_led (minor 1) */
extern const struct file_operations alarm_led_fops;
void alarm_led_set(int idx, int on);

/* alarm_buzzer.c : /dev/alarm_buzzer (minor 2) */
extern const struct file_operations alarm_buzzer_fops;
void alarm_buzzer_init(void);
void alarm_buzzer_exit(void);
void alarm_buzzer_off(void);
int  alarm_beep(u32 hz, u32 ms);

/* alarm_key.c : /dev/alarm_key (minor 3) */
extern const struct file_operations alarm_key_fops;
void alarm_key_init(void);
int  alarm_key_irq_request(void);
void alarm_key_irq_free(void);
void alarm_key_enable(int on);

/* alarm_ultra.c : /dev/alarm_ultra (minor 4) */
extern const struct file_operations alarm_ultra_fops;
void alarm_ultra_init(void);
void alarm_ultra_start(void);
void alarm_ultra_exit(void);
int  alarm_echo_irq_request(void);
void alarm_echo_irq_free(void);
void alarm_hand_set_mode(int mode);

#endif
