#ifndef ALARM_IOCTL_H
#define ALARM_IOCTL_H

#include <linux/types.h>
#include <linux/ioctl.h>

// 디바이스 major 번호
#define ALARM_MAJOR         120
#define ALARM_MINOR_COUNT   5
#define ALARM_DRV_VERSION   11

// 디바이스 minor 번호
#define ALARM_MINOR_CTRL    0
#define ALARM_MINOR_LED     1
#define ALARM_MINOR_BUZZER  2
#define ALARM_MINOR_KEY     3
#define ALARM_MINOR_ULTRA   4

// 디바이스 파일 목록
#define ALARM_DEV_CTRL      "/dev/alarm"
#define ALARM_DEV_LED       "/dev/alarm_led"
#define ALARM_DEV_BUZZER    "/dev/alarm_buzzer"
#define ALARM_DEV_KEY       "/dev/alarm_key"
#define ALARM_DEV_ULTRA     "/dev/alarm_ultra"

// 디바이스 이름
#define ALARM_COMPATIBLE "my-alarm"

#define ALARM_IOC_MAGIC 'A'

// 동작파라미터 매크로
// LED 색 출력 종류
#define ALARM_LED_GREEN     0
#define ALARM_LED_YELLOW    1
#define ALARM_LED_RED       2

// 센서 동작 종류
#define ALARM_SENSOR_HAND   0
#define ALARM_SENSOR_DOOR   1

/* 센서 이벤트 종류 */
#define ALARM_EVT_PRESENCE      1       /* 6번에서 사용 */
#define ALARM_EVT_ZONE          2       /* value = ALARM_ZONE_NEAR/MID/FAR */
#define ALARM_EVT_DOOR_BLOCKED  3
#define ALARM_EVT_DOOR_CLEARED  4
/* 동작 모드 */
#define ALARM_MODE_DORMANT      0
#define ALARM_MODE_ACTIVE       1

#define ALARM_SENSOR_QUEUE      16

// 각 장치 개수
#define ALARM_LED_COUNT     3   // LED 개수
#define ALARM_SENSOR_COUNT  2   // 센서 개수
#define ALARM_KEY_COUNT     3   // 키 개수

#define ALARM_PIN_COUNT     10  // 사용하는 총 핀의 개수

#define ALARM_KEY_QUEUE     16

/* 손 센서 구간 */
#define ALARM_ZONE_NONE     0
#define ALARM_ZONE_NEAR     1
#define ALARM_ZONE_MID      2
#define ALARM_ZONE_FAR      3

/* 5단계: 경보 패턴 (/dev/alarm_buzzer) */
#define ALARM_PAT_OFF       0
#define ALARM_PAT_FAIL      1   /* 인증 실패: 한 음 켜짐/꺼짐 */
#define ALARM_PAT_SIREN     2   /* 침입: 두 음 번갈아 */

// 파라미터와 핀 번호를 담는 구조체 
struct alarm_config {
    /* 핀번호 */
    __u32 led_pin[ALARM_LED_COUNT];
    __u32 trig_pin[ALARM_SENSOR_COUNT];
    __u32 echo_pin[ALARM_SENSOR_COUNT];
    __u32 key_pin[ALARM_KEY_COUNT];

    /* 공통 */
    __u32 poll_ms;
    __u32 debounce_ms;
    __u32 alarm_blink_ms;
    __u32 beep_ms;

    /* 문 센서 구간 */
    __u32 door_trip_cm;
    __u32 door_block_count;
    __u32 door_clear_count;

    /* 손 센서 구간 */
    __u32 zone_near_cm[2];
    __u32 zone_mid_cm[2];
    __u32 zone_far_cm[2];
    __u32 zone_none_cm;
    __u32 zone_stable[2];
    __u32 zone_empty_count;

    /* 깨우기 */
    __u32 wake_cm;
    __u32 wake_count;
    __u32 wake_poll_ms;
};

struct alarm_raw{
    __u32 rio_out;
    __u32 rio_oe;
    __u32 rio_in;
    __u32 ctrl[ALARM_PIN_COUNT];
    __u32 pads[ALARM_PIN_COUNT];
};

struct alarm_led {
    __u32 idx;      /* ALARM_LED_GREEN / YELLOW / RED (0~2) */
    __u32 on;       /* 0 = 끄기, 1 = 켜기 */
};

struct alarm_inputs {
    __u32 key[ALARM_KEY_COUNT];       /* 1 = 눌림, 0 = 안 눌림 (배선과 상관없이) */
    __u32 echo[ALARM_SENSOR_COUNT];   /* 1 = High, 0 = Low (핀 레벨 그대로) */
};

struct alarm_irqs {
    __s32 echo[ALARM_SENSOR_COUNT];   /* [0] 손, [1] 문 */
    __s32 key[ALARM_KEY_COUNT];
};

struct alarm_beep {
    __u32 hz;       /* 주파수. 0 이면 바로 끄기 */
    __u32 ms;       /* 울릴 시간. 0 이면 끌 때까지 계속 */
};

struct alarm_key_event {
    __u32 key;          /* 1, 2, 3 */
    __u32 time_ms;      /* 부팅 후 시각 (ms) */
};

struct alarm_sensor_evt {
    __u32 sensor;       /* ALARM_SENSOR_HAND / DOOR */
    __u32 type;         /* ALARM_EVT_* */
    __u32 value;        /* ZONE 이면 구간, 나머지는 0 */
    __u32 time_ms;      /* 부팅 후 시각 */
};

struct alarm_dist {
    __u32 sensor;       /* 앱 → 커널: 어느 센서 */
    __u32 cm;           /* 커널 → 앱: 최근 거리 */
};

// 앞으로 추가할 자리
/*
 *  0 GET_VERSION   /dev/alarm         D1
 *  1 GET_CONFIG    /dev/alarm         D2
 *  2 GET_RAW       /dev/alarm         D3
 *  3 SET_LED       /dev/alarm_led     D4
 *  4 GET_INPUTS    /dev/alarm         D4
 *  5 GET_IRQS      /dev/alarm         D5
 *  6 BEEP          /dev/alarm_buzzer  D6
 *  7~              3·4·5단계
 */

// 0번 명령, 커널 -> 앱, __u32
#define ALARM_GET_VERSION  _IOR(ALARM_IOC_MAGIC, 0, __u32) 

// 1번 명령 
#define ALARM_GET_CONFIG   _IOR(ALARM_IOC_MAGIC, 1, struct alarm_config)

// 2번 명령
#define ALARM_GET_RAW      _IOR(ALARM_IOC_MAGIC, 2, struct alarm_raw)

// 3번 명령, 앱 -> 커널, /dev/alarm_led
#define ALARM_SET_LED      _IOW(ALARM_IOC_MAGIC, 3, struct alarm_led)

// 4번 명령, 커널 -> 앱, /dev/alarm
#define ALARM_GET_INPUTS   _IOR(ALARM_IOC_MAGIC, 4, struct alarm_inputs)

// 5번 명령, 커널 -> 앱, /dev/alarm
#define ALARM_GET_IRQS     _IOR(ALARM_IOC_MAGIC, 5, struct alarm_irqs)

// 6번 명령, 앱 -> 커널, /dev/alarm_buzzer
#define ALARM_BEEP         _IOW(ALARM_IOC_MAGIC, 6, struct alarm_beep)

#define ALARM_GET_SENSOR_EVT    _IOR(ALARM_IOC_MAGIC, 7, struct alarm_sensor_evt)
#define ALARM_GET_DIST          _IOWR(ALARM_IOC_MAGIC, 8, struct alarm_dist)

#define ALARM_SET_MODE          _IOW(ALARM_IOC_MAGIC, 9, __u32)    /* /dev/alarm */
#define ALARM_MEASURE           _IOW(ALARM_IOC_MAGIC, 10, __u32)   /* /dev/alarm_ultra */
#define ALARM_SET_ALARM         _IOW(ALARM_IOC_MAGIC, 11, __u32)
#endif






