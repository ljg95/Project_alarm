#ifndef ALARM_APP_H
#define ALARM_APP_H

#include <stddef.h>
#include "alarm_ioctl.h"
#include <pthread.h>
#include <semaphore.h>

#define CONF_PATH   "alarm.conf"
#define MAX_USERS   10
#define PAT_MIN     4
#define PAT_MAX     8
#define PW_LEN      6

struct app_user {
    char name[32];
    int  admin;             /* 1 = 관리자(첫 등록자), 0 = 일반 */
    char hash[128];         /* $6$솔트$해시 */
};

struct app_conf {
    char key_pattern[PAT_MAX + 1];    /* '1'~'3' */
    char dist_pattern[PAT_MAX + 1];   /* 'N','M','F' */
    struct app_user users[MAX_USERS];
    int  nusers;
};

/* dev.c */
extern int fd_ctrl, fd_led, fd_buzzer, fd_key, fd_ultra;
int  dev_open_all(void);
void dev_close_all(void);
int  dev_led(int idx, int on);
int  dev_beep(int hz, int ms);
int  dev_alarm(int pat);
int  dev_mode(int mode);
int  dev_measure(int on);
int  dev_get_dist(int sensor);                          /* cm, 실패 -1 */
int  dev_get_sensor_evt(struct alarm_sensor_evt *ev);   /* 0 = 꺼냄, -1 = 없음/에러 */

/* conf.c */
int  conf_load(const char *path, struct app_conf *out);

/* auth.c */
void echo_off(void);
void echo_on(void);
int  pw_format_ok(const char *pw);
int  pw_simple(const char *pw);
int  pw_make_hash(const char *pw, char *out, size_t size);
int  pw_find_user(const struct app_conf *c, const char *pw);
int  cmd_hash(void);
int  cmd_check(const struct app_conf *c);

#define LOG_PATH    "alarm.log"

/* logger.c */
int  logger_start(const char *path);
void logger_stop(void);
void app_log(const char *s);

/* 상태 (S4부터 전부 사용) */
enum app_state {
    ST_DORMANT, ST_AUTH_KEY, ST_AUTH_DIST, ST_AUTH_PW,
    ST_GRANTED, ST_PASSING, ST_ALARM, ST_LOCKOUT,
};

/* main ↔ 스레드 공유 값: 전부 sh.lock으로 보호 */
struct app_shared {
    pthread_mutex_t lock;
    pthread_cond_t  wake;       /* awake/status_on/quit이 바뀌면 broadcast */
    int quit;
    int awake;                  /* 0 = DORMANT (스레드2·3 잠듦) */
    int status_on;              /* 0 = 상태 출력 멈춤 (AUTH_PW 등) */
    int state;                  /* enum app_state */
    int intrusion;
    int in_len, need_len;       /* 입력 개수 / 정답 길이 (●○ 표시용) */
    int fail;                   /* 지금 단계 실패 횟수 */
    long long deadline;         /* 남은 시간 표시용 (0 = 없음) */
};

/* 이벤트 큐 */
enum { EV_KEY = 1, EV_LINE = 2 };

struct app_event {
    int  type;
    int  key;                   /* EV_KEY: 1~3 */
    char line[64];              /* EV_LINE */
};

/* threads.c */
extern struct app_shared sh;
int  threads_init(void);
int  threads_start(void);
void threads_stop(void);
void evq_push(const struct app_event *ev);
int  evq_pop(struct app_event *ev);             /* 0 = 꺼냄, -1 = 비었음 */
void msg(const char *s);                        /* 화면 출력 (out_lock) */
void prompt(const char *s);                     /* 줄바꿈 없는 출력 (Password: ) */

/* main.c */
extern sem_t ev_sem;
long long now_ms(void);

#endif