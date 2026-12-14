#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include "alarm_app.h"

struct app_shared sh;

#define EVQ_SIZE 32

static struct app_event evq[EVQ_SIZE];
static int evq_head, evq_tail, evq_count;
static pthread_mutex_t q_lock;
static pthread_mutex_t out_lock;

static pthread_t th_key, th_status, th_input;

static const char *state_names[] = {
    "DORMANT", "AUTH_KEY", "AUTH_DIST", "AUTH_PW",
    "GRANTED", "PASSING", "ALARM", "LOCKOUT",
};

/* ---------------- 초기화 ---------------- */

int threads_init(void)
{
    memset(&sh, 0, sizeof(sh));
    if (pthread_mutex_init(&sh.lock, NULL) ||
        pthread_cond_init(&sh.wake, NULL) ||
        pthread_mutex_init(&q_lock, NULL) ||
        pthread_mutex_init(&out_lock, NULL))
        return -1;
    sh.state = ST_DORMANT;
    return 0;
}

/* ---------------- 화면 출력 ---------------- */

/* 상태 줄을 지우고(\r\033[K) 한 줄 출력 */
void msg(const char *s)
{
    pthread_mutex_lock(&out_lock);
    printf("\r\033[K%s\n", s);
    fflush(stdout);
    pthread_mutex_unlock(&out_lock);
}

/* 상태 줄을 지우고 줄바꿈 없이 출력 (입력 프롬프트용) */
void prompt(const char *s)
{
    pthread_mutex_lock(&out_lock);
    printf("\r\033[K%s", s);
    fflush(stdout);
    pthread_mutex_unlock(&out_lock);
}

/* ---------------- 이벤트 큐 ---------------- */

void evq_push(const struct app_event *ev)
{
    pthread_mutex_lock(&q_lock);
    if (evq_count == EVQ_SIZE) {                /* 가득 참: 가장 오래된 것 버림 */
        memset(&evq[evq_tail], 0, sizeof(evq[0]));
        evq_tail = (evq_tail + 1) % EVQ_SIZE;
        evq_count--;
    }
    evq[evq_head] = *ev;
    evq_head = (evq_head + 1) % EVQ_SIZE;
    evq_count++;
    pthread_mutex_unlock(&q_lock);

    sem_post(&ev_sem);                          /* main 깨우기 */
}

int evq_pop(struct app_event *ev)
{
    int ret = -1;

    pthread_mutex_lock(&q_lock);
    if (evq_count > 0) {
        *ev = evq[evq_tail];
        memset(&evq[evq_tail], 0, sizeof(evq[0]));  /* 비밀번호 줄이 큐에 남지 않게 */
        evq_tail = (evq_tail + 1) % EVQ_SIZE;
        evq_count--;
        ret = 0;
    }
    pthread_mutex_unlock(&q_lock);
    return ret;
}

/* ---------------- 스레드1: 키 ---------------- */

static void *key_thread(void *arg)
{
    struct alarm_key_event kev;
    struct app_event ev;
    ssize_t n;

    for (;;) {
        n = read(fd_key, &kev, sizeof(kev));    /* DORMANT에서는 여기서 계속 잠듦 */
        if (n != sizeof(kev)) {
            usleep(100000);                     /* 에러: 잠깐 쉬고 다시 */
            continue;
        }
        memset(&ev, 0, sizeof(ev));
        ev.type = EV_KEY;
        ev.key = kev.key;
        evq_push(&ev);
    }
    return NULL;
}

/* ---------------- 스레드2: 상태 출력 ---------------- */

static void *status_thread(void *arg)
{
    char line[200], dots[40];
    int state, in_len, need_len, fail, intrusion, hand, door, i;
    long long deadline, left;

    for (;;) {
        pthread_mutex_lock(&sh.lock);
        while (!(sh.awake && sh.status_on) && !sh.quit)
            pthread_cond_wait(&sh.wake, &sh.lock);  /* DORMANT, AUTH_PW에서 잠듦 */
        if (sh.quit) {
            pthread_mutex_unlock(&sh.lock);
            break;
        }
        state     = sh.state;                   /* 락 안에서 복사만 */
        in_len    = sh.in_len;
        need_len  = sh.need_len;
        fail      = sh.fail;
        intrusion = sh.intrusion;
        deadline  = sh.deadline;
        pthread_mutex_unlock(&sh.lock);

        hand = dev_get_dist(ALARM_SENSOR_HAND);  /* ioctl은 락 밖에서 */
        door = dev_get_dist(ALARM_SENSOR_DOOR);

        dots[0] = '\0';
        for (i = 0; i < need_len && i < PAT_MAX; i++)
            strcat(dots, i < in_len ? "●" : "○");  /* 값은 안 보여 줌 */

        left = deadline ? (deadline - now_ms() + 999) / 1000 : 0;
        if (left < 0)
            left = 0;

        snprintf(line, sizeof(line), "%s[%s] 입력 %s 실패 %d/3 남은 %llds 손 %dcm 문 %dcm",
                 intrusion ? "침입! " : "", state_names[state], dots, fail, left, hand, door);

        pthread_mutex_lock(&sh.lock);           /* 그사이 꺼졌으면 출력 안 함 */
        if (sh.awake && sh.status_on) {
            pthread_mutex_lock(&out_lock);      /* 순서: sh.lock → out_lock */
            printf("\r\033[K%s", line);         /* 줄바꿈 없음: 같은 줄을 계속 덮어씀 */
            fflush(stdout);
            pthread_mutex_unlock(&out_lock);
        }
        pthread_mutex_unlock(&sh.lock);

        usleep(500000);
    }
    return NULL;
}

/* ---------------- 스레드3: 터미널 ---------------- */

static void *input_thread(void *arg)
{
    char line[64];
    struct app_event ev;
    char *p;

    /* 평소에는 취소 금지, fgets 동안만 허용 */
    pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, NULL);

    for (;;) {
        pthread_mutex_lock(&sh.lock);
        while (!sh.awake && !sh.quit)
            pthread_cond_wait(&sh.wake, &sh.lock);  /* DORMANT에서 잠듦 */
        if (sh.quit) {
            pthread_mutex_unlock(&sh.lock);
            break;
        }
        pthread_mutex_unlock(&sh.lock);

        pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, NULL);
        p = fgets(line, sizeof(line), stdin);
        pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, NULL);

        if (!p) {
            clearerr(stdin);
            usleep(200000);
            continue;
        }
        line[strcspn(line, "\r\n")] = '\0';

        memset(&ev, 0, sizeof(ev));
        ev.type = EV_LINE;
        snprintf(ev.line, sizeof(ev.line), "%s", line);
        memset(line, 0, sizeof(line));          /* 비밀번호가 스택에 남지 않게 */
        evq_push(&ev);
        memset(&ev, 0, sizeof(ev));
    }
    return NULL;
}

/* ---------------- 시작 / 종료 ---------------- */

int threads_start(void)
{
    if (pthread_create(&th_key, NULL, key_thread, NULL))
        return -1;
    if (pthread_create(&th_status, NULL, status_thread, NULL))
        return -1;
    if (pthread_create(&th_input, NULL, input_thread, NULL))
        return -1;
    return 0;
}

void threads_stop(void)
{
    pthread_mutex_lock(&sh.lock);
    sh.quit = 1;
    pthread_cond_broadcast(&sh.wake);           /* 조건변수에서 자는 스레드2·3 깨우기 */
    pthread_mutex_unlock(&sh.lock);

    pthread_cancel(th_key);                     /* read에서 블록 → 취소 */
    pthread_cancel(th_input);                   /* fgets에서 블록 → 취소 */

    pthread_join(th_key, NULL);
    pthread_join(th_status, NULL);
    pthread_join(th_input, NULL);
}