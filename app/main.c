#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <termios.h>
#include "alarm_app.h"

/* 시간 (ms) */
#define KEY_GAP_MS      5000    /* 키 입력 사이 → 버퍼만 비움 */
#define DIST_GAP_MS     8000    /* 구간 입력 사이 → 버퍼만 비움 */
#define WAKE_IDLE_MS   15000    /* 깨어난 뒤 키 없이 → 대기 */
#define SESSION_MS     60000    /* 무진행 → 세션 취소 */
#define ALARM_MS       10000
#define LOCKOUT_MS     30000
#define GRANTED_MS     10000    /* 허가 후 통과 대기 */
#define PASSING_MS     30000    /* 문이 계속 막혀 있으면 침입 */
#define PASS_SETTLE_MS  2000    /* 비워진 뒤 이만큼 다시 안 막히면 통과 끝 */
#define MAX_FAIL           3


/* 소리 (Hz) */
#define TONE_WAKE_HZ    1500
#define TONE_PASS_HZ    3000
#define TONE_FAIL_HZ     400
#define TONE_GRANT_HZ   2000
#define TONE_NEAR_HZ    3000
#define TONE_MID_HZ     2500
#define TONE_FAR_HZ     2000

static struct app_conf conf;
static int  pass_cleared;       /* PASSING 중 비워짐을 받았는지 */
sem_t ev_sem;
static volatile sig_atomic_t got_sigio, got_int, got_hup;

/* 상태머신 (main만 씀) */
static int  state = ST_DORMANT;
static char in_buf[PAT_MAX + 1];
static int  in_len;
static int  fail[3];            /* 단계별 실패: [0] ① 키, [1] ② 거리, [2] ③ 비밀번호 */
static int  key_seen;           /* 깨어난 뒤 키가 눌렸는지 (15초 / 60초 구분) */
static int  alarm_active;       /* 경보 패턴을 켰는지 */
static int  intrusion;          /* 침입 경보 중 (상태가 아니라 플래그) */
static int  user_idx = -1;      /* ③에서 확인된 사람 */

static long long dl_input, dl_session, dl_state;

/* ================= 시간 ================= */

long long now_ms(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static void wait_event(long long deadline)
{
    struct timespec ts;
    long long left;

    if (deadline == 0) {
        sem_wait(&ev_sem);
        return;
    }
    left = deadline - now_ms();
    if (left <= 0)
        return;

    clock_gettime(CLOCK_REALTIME, &ts);         /* sem_timedwait는 REALTIME 절대 시각 */
    ts.tv_sec  += left / 1000;
    ts.tv_nsec += (left % 1000) * 1000000;
    if (ts.tv_nsec >= 1000000000) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000;
    }
    sem_timedwait(&ev_sem, &ts);
}

/* 0이 아닌 마감 중 가장 가까운 것 (없으면 0) */
static long long next_deadline(void)
{
    long long dl = 0;

    if (dl_input   && (!dl || dl_input   < dl)) dl = dl_input;
    if (dl_session && (!dl || dl_session < dl)) dl = dl_session;
    if (dl_state   && (!dl || dl_state   < dl)) dl = dl_state;
    return dl;
}

/* ================= 시그널 ================= */

static void on_sigio(int sig)
{
    int saved = errno;

    got_sigio = 1;
    sem_post(&ev_sem);
    errno = saved;
}

static void on_sigint(int sig)
{
    int saved = errno;

    got_int = 1;
    sem_post(&ev_sem);
    errno = saved;
}

static void on_sighup(int sig)
{
    int saved = errno;

    got_hup = 1;
    sem_post(&ev_sem);
    errno = saved;
}

static int setup_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;

    sa.sa_handler = on_sigio;
    if (sigaction(SIGIO, &sa, NULL) < 0)
        return -1;
    sa.sa_handler = on_sigint;
    if (sigaction(SIGINT, &sa, NULL) < 0)
        return -1;
    sa.sa_handler = on_sighup;
    if (sigaction(SIGHUP, &sa, NULL) < 0)
        return -1;

    signal(SIGPIPE, SIG_IGN);
    return 0;
}

static int setup_sigio(void)
{
    int fl;

    if (fcntl(fd_ultra, F_SETOWN, getpid()) < 0)
        return -1;
    fl = fcntl(fd_ultra, F_GETFL);
    if (fl < 0 || fcntl(fd_ultra, F_SETFL, fl | FASYNC) < 0)
        return -1;
    return 0;
}

/* ================= 하드웨어 ================= */

/* r < 0 이면 빨강은 건드리지 않음 (경보 패턴이 깜빡이는 중) */
static void set_leds(int g, int y, int r)
{
    dev_led(ALARM_LED_GREEN, g);
    dev_led(ALARM_LED_YELLOW, y);
    if (r >= 0)
        dev_led(ALARM_LED_RED, r);
}

static void alarm_set(int pat)
{
    dev_alarm(pat);
    alarm_active = (pat != ALARM_PAT_OFF);
}

/* 같은 모드 설정은 드라이버가 무시 → 한 번 바꿨다 돌려서 접근 감지를 다시 켬 */
static void kernel_dormant(void)
{
    dev_mode(ALARM_MODE_ACTIVE);
    dev_mode(ALARM_MODE_DORMANT);
}

static void hw_quiet(void)
{
    alarm_set(ALARM_PAT_OFF);
    set_leds(0, 0, 0);
    dev_measure(0);
    dev_mode(ALARM_MODE_DORMANT);
}

static void hw_start(void)
{
    struct alarm_sensor_evt ev;

    hw_quiet();
    kernel_dormant();
    while (dev_get_sensor_evt(&ev) == 0)
        ;                                   /* 앱이 없을 때 쌓인 이벤트 버림 */
}

/* ================= 스레드와 공유 ================= */

static int stage_of(int s)
{
    if (s == ST_AUTH_KEY)  return 0;
    if (s == ST_AUTH_DIST) return 1;
    if (s == ST_AUTH_PW)   return 2;
    return -1;
}

static int need_len_of(int s)
{
    if (s == ST_AUTH_KEY)  return strlen(conf.key_pattern);
    if (s == ST_AUTH_DIST) return strlen(conf.dist_pattern);
    return 0;
}

/* 스레드2가 볼 값을 한꺼번에 복사 */
static void sync_shared(void)
{
    int st = stage_of(state);

    pthread_mutex_lock(&sh.lock);
    sh.state     = state;
    sh.in_len    = in_len;
    sh.need_len  = need_len_of(state);
    sh.fail      = (st >= 0) ? fail[st] : 0;
    sh.intrusion = intrusion;
    sh.deadline  = next_deadline();
    pthread_mutex_unlock(&sh.lock);
}

static void set_status(int on)
{
    pthread_mutex_lock(&sh.lock);
    sh.status_on = on;
    if (on)
        pthread_cond_broadcast(&sh.wake);   /* 스레드2 다시 깨우기 */
    pthread_mutex_unlock(&sh.lock);
}

/* 비밀번호 단계를 떠날 때 (어떤 경로든) */
static void leave_pw(void)
{
    echo_on();
    set_status(1);
}

/* ================= 상태 진입 ================= */

static void clear_input(void)
{
    memset(in_buf, 0, sizeof(in_buf));
    in_len = 0;
    dl_input = 0;
}

static void enter_state(int s)
{
    long long now = now_ms();

    if (state == ST_AUTH_PW && s != ST_AUTH_PW)
        leave_pw();                         /* 에코·상태 줄 복구 */

    clear_input();
    state = s;

    switch (s) {
    case ST_AUTH_KEY:
        dev_measure(0);
        set_leds(0, 1, -1);                 /* 노랑 */
        break;

    case ST_AUTH_DIST:
        set_leds(1, 1, -1);                 /* 초록 + 노랑 */
        dev_measure(1);                     /* 구간 인식 시작 (WAIT_EMPTY부터) */
        dl_session = now + SESSION_MS;
        break;

    case ST_AUTH_PW:
        dev_measure(0);
        set_leds(1, 1, -1);
        dl_session = now + SESSION_MS;
        set_status(0);                      /* 상태 줄이 입력 줄을 덮지 않게 */
        tcflush(STDIN_FILENO, TCIFLUSH);    /* 미리 쳐 둔 글자 버림 */
        echo_off();
        prompt("Password: ");
        break;

    case ST_GRANTED:
        set_leds(1, 0, 0);                  /* 초록만 */
        dev_beep(TONE_GRANT_HZ, 800);
        dl_session = 0;
        dl_state = now + GRANTED_MS;
        break;

    case ST_PASSING:
        set_leds(1, 0, 0);
        pass_cleared = 0;
        dl_state = now + PASSING_MS;
        break;

    case ST_ALARM:
        dev_measure(0);
        set_leds(0, 0, -1);                 /* 빨강은 경보 패턴이 깜빡임 */
        alarm_set(ALARM_PAT_FAIL);
        dl_session = 0;
        dl_state = now + ALARM_MS;
        break;

    case ST_LOCKOUT:
        alarm_set(ALARM_PAT_OFF);
        set_leds(0, 0, 1);                  /* 빨강 켜짐 */
        dev_mode(ALARM_MODE_DORMANT);       /* 키 IRQ 끔 (입력 무시) */
        dl_state = now + LOCKOUT_MS;
        break;
    }
}

/* ================= 세션 시작 / 대기 / 침입 ================= */

/* 인증 세션 시작: 접근 감지, 침입 시작, 침입 중 재시작 */
static void start_session(void)
{
    dev_mode(ALARM_MODE_ACTIVE);            /* 키 IRQ 켜짐 (LOCKOUT에서 왔을 수도) */
    memset(fail, 0, sizeof(fail));
    key_seen = 0;
    dl_state = 0;                           /* ALARM/LOCKOUT/PASSING 마감 취소 */
    enter_state(ST_AUTH_KEY);
    dl_session = now_ms() + (intrusion ? SESSION_MS : WAKE_IDLE_MS);

    sync_shared();                          /* 깨우기 전에 값부터 */
    pthread_mutex_lock(&sh.lock);
    sh.awake = 1;
    sh.status_on = 1;
    pthread_cond_broadcast(&sh.wake);       /* 스레드2·3 한꺼번에 */
    pthread_mutex_unlock(&sh.lock);
}

static void go_dormant(void)
{
    if (state == ST_AUTH_PW)
        leave_pw();
    if (alarm_active)
        alarm_set(ALARM_PAT_OFF);           /* 켰을 때만 (통과음이 끊기지 않게) */
    dev_measure(0);
    set_leds(0, 0, 0);
    kernel_dormant();

    state = ST_DORMANT;
    clear_input();
    memset(fail, 0, sizeof(fail));
    intrusion = 0;
    user_idx = -1;
    dl_session = dl_state = 0;

    pthread_mutex_lock(&sh.lock);
    sh.awake = 0;                           /* 스레드2·3은 다음 반복에서 잠듦 */
    pthread_mutex_unlock(&sh.lock);
}

static void start_intrusion(void)
{
    msg("침입 감지! 경보를 끄려면 3단계 인증을 통과하세요");
    app_log("침입 감지");
    intrusion = 1;
    alarm_set(ALARM_PAT_SIREN);             /* 사이렌 + 빨강 깜빡임 (드라이버) */
    start_session();                        /* 진행 중이던 인증은 취소, ①부터 */
}

/* ================= 인증 ================= */

static void auth_fail(int stage)
{
    char line[128];

    fail[stage]++;
    snprintf(line, sizeof(line), "인증 %s 실패 (%d/%d)",
             stage == 0 ? "1." : stage == 1 ? "2." : "3.", fail[stage], MAX_FAIL);
    msg(line);
    app_log(line);

    if (fail[stage] >= MAX_FAIL) {
        if (intrusion) {                    /* 침입 중: 경보로 안 가고 같은 단계 재시도 */
            fail[stage] = 0;
            msg("침입 경보 중: 같은 단계를 다시 시도하세요");
            return;
        }
        msg("3회 실패 → 경보");
        app_log("3회 실패, 경보");
        enter_state(ST_ALARM);
        return;
    }
    dev_beep(TONE_FAIL_HZ, 500);
}

/* 정답 길이만큼 모이면 판정 */
static void check_input(void)
{
    const char *ans = (state == ST_AUTH_KEY) ? conf.key_pattern : conf.dist_pattern;
    int ok;

    if (in_len < (int)strlen(ans))
        return;

    ok = (memcmp(in_buf, ans, in_len) == 0);
    clear_input();

    if (!ok) {
        auth_fail(stage_of(state));
        return;
    }

    if (state == ST_AUTH_KEY) {
        msg("1. 키 패턴 통과");
        app_log("인증 1. 성공");
        dev_beep(TONE_PASS_HZ, 300);
        enter_state(ST_AUTH_DIST);
    } else {
        msg("2. 거리 패턴 통과");
        app_log("인증 2. 성공");
        dev_beep(TONE_PASS_HZ, 300);
        enter_state(ST_AUTH_PW);
    }
}

static void add_input(char c, int gap_ms)
{
    long long now = now_ms();

    if (in_len < PAT_MAX)
        in_buf[in_len++] = c;
    dl_input = now + gap_ms;                /* 다음 입력까지 */
    dl_session = now + SESSION_MS;          /* 진행이 있었으니 세션 연장 */
    check_input();
}

static void key_input(int key)
{
    if (state != ST_AUTH_KEY || key < 1 || key > 3)
        return;                             /* 그 외 상태의 키는 버림 */
    key_seen = 1;
    add_input('0' + key, KEY_GAP_MS);       /* 키 소리는 드라이버가 냄 */
}

static void zone_input(unsigned z)
{
    static const char sym[] = { '?', 'N', 'M', 'F' };
    static const int  hz[]  = { 0, TONE_NEAR_HZ, TONE_MID_HZ, TONE_FAR_HZ };

    if (state != ST_AUTH_DIST || z < ALARM_ZONE_NEAR || z > ALARM_ZONE_FAR)
        return;
    dev_beep(hz[z], 150);                   /* 구간별 음높이 */
    add_input(sym[z], DIST_GAP_MS);
}

static void pw_input(char *pw)
{
    char line[128];
    int u;

    u = pw_find_user(&conf, pw);            /* 사람 수만큼 crypt (수십 ms) */
    memset(pw, 0, strlen(pw));              /* 비교 끝나면 바로 지움 */

    if (u < 0) {
        msg("비밀번호가 틀렸어요");
        auth_fail(2);
        if (state == ST_AUTH_PW) {          /* 경보로 안 갔으면 다시 입력 */
            dl_session = now_ms() + SESSION_MS;
            prompt("Password: ");
        }
        return;
    }

    user_idx = u;
    snprintf(line, sizeof(line), "인증 3. 성공 (%s)", conf.users[u].name);
    app_log(line);

    if (intrusion) {                        /* 경보 해제, 통과 허가는 없음 */
        snprintf(line, sizeof(line), "침입 경보 해제 (%s)", conf.users[u].name);
        msg(line);
        app_log(line);
        go_dormant();
        return;
    }

    snprintf(line, sizeof(line), "환영해요, %s. 10초 안에 문을 통과하세요", conf.users[u].name);
    msg(line);
    enter_state(ST_GRANTED);
}

/* ================= 이벤트 처리 ================= */

static void reload_conf(void)
{
    struct app_conf tmp;
    char line[128];

    if (conf_load(CONF_PATH, &tmp) == 0) {
        conf = tmp;
        snprintf(line, sizeof(line), "설정 다시 읽음 (사용자 %d명)", conf.nusers);
        msg(line);
        app_log(line);
        if (stage_of(state) >= 0) {         /* 세션 도중 정답이 바뀌지 않게 */
            msg("진행 중인 인증 취소");
            app_log("설정 변경으로 세션 취소");
            if (intrusion)
                start_session();            /* 침입 중이면 경보 유지, ①부터 */
            else
                go_dormant();
        }
    } else {
        msg("설정 다시 읽기 실패: 기존 설정 유지");
        app_log("설정 다시 읽기 실패, 기존 설정 유지");
    }
}

static void handle_sensors(void)
{
    struct alarm_sensor_evt ev;
    char line[128];

    while (dev_get_sensor_evt(&ev) == 0) {
        switch (ev.type) {
        case ALARM_EVT_PRESENCE:
            if (state == ST_DORMANT) {
                msg("접근 감지 → 깨어남");
                app_log("접근 감지");
                dev_beep(TONE_WAKE_HZ, 100);
                start_session();
            }
            break;

        case ALARM_EVT_ZONE:
            zone_input(ev.value);
            break;

        case ALARM_EVT_DOOR_BLOCKED:
            if (state == ST_GRANTED) {
                msg("통과 중");
                enter_state(ST_PASSING);
            }else if (state == ST_PASSING) {
                if (pass_cleared) {             /* 2초 안에 다시 막힘: 같은 통과 */
                    pass_cleared = 0;
                    dl_state = now_ms() + PASSING_MS;
                }
            }else if(!intrusion){
                start_intrusion();          /* 허가 없이 통과 */
            }
            break;

        case ALARM_EVT_DOOR_CLEARED:
            if (state == ST_PASSING) {
                pass_cleared = 1;               /* 바로 끝내지 않고 2초 지켜봄 */
                dl_state = now_ms() + PASS_SETTLE_MS;
            }
            break;

        default:
            break;
        }
    }
}

static void handle_events(void)
{
    struct app_event ev;

    while (evq_pop(&ev) == 0) {
        if (ev.type == EV_KEY)
            key_input(ev.key);
        else if (ev.type == EV_LINE && state == ST_AUTH_PW)
            pw_input(ev.line);
        /* 그 외 상태의 줄은 버림 (6-②: GRANTED의 's', 설정 모드) */
        memset(&ev, 0, sizeof(ev));
    }
}

static void check_timeouts(void)
{
    long long now = now_ms();
    char line[128];
    
    if (dl_input && now >= dl_input) {
        clear_input();
        msg("입력 시간 초과: 처음부터 다시 입력하세요");     /* 실패로 세지 않음 */
    }

    if (dl_session && now >= dl_session) {
        if (intrusion) {
            msg("시간 초과: 1.키 패턴부터 다시");
            app_log("침입 중 세션 시간 초과, 처음부터");
            start_session();
            return;
        }
        if (!key_seen) {
            msg("15초 동안 키 입력 없음 → 대기");
            app_log("깨어남 후 입력 없음, 대기");
        } else {
            msg("60초 동안 진행 없음 → 세션 취소");
            app_log("세션 취소 (시간 초과)");
        }
        go_dormant();
        return;
    }

    if (dl_state && now >= dl_state) {
        dl_state = 0;
        if (state == ST_ALARM) {
            msg("경보 끝 → 잠금 30초");
            app_log("잠금 시작");
            enter_state(ST_LOCKOUT);
        } else if (state == ST_LOCKOUT) {
            msg("잠금 해제 → 대기");
            app_log("잠금 해제");
            go_dormant();
        } else if (state == ST_GRANTED) {
            msg("허가 만료 (통과 없음) → 대기");
            app_log("허가 만료, 통과 없음");
            go_dormant();
        } else if (state == ST_PASSING) {
             if (pass_cleared && user_idx >= 0) {    /* 2초 동안 다시 안 막힘 → 통과 끝 */
                snprintf(line, sizeof(line), "정상 출입 (%s)", conf.users[user_idx].name);
                msg(line);
                app_log(line);
                go_dormant();
            } else {                                /* 30초 넘게 막힘 */
                msg("문이 30초 넘게 막혀 있음");
                app_log("통과 시간 초과");
                start_intrusion();
            }
        }
    }
}

/* ================= main ================= */

int main(int argc, char *argv[])
{
    sigset_t set;
    char line[128];
    int started = 0;

    if (argc >= 2 && strcmp(argv[1], "hash") == 0)
        return cmd_hash();

    if (conf_load(CONF_PATH, &conf) < 0)
        return 1;

    if (argc >= 2 && strcmp(argv[1], "check") == 0)
        return cmd_check(&conf);

    /* 1) 로거 fork: 장치 open, 스레드 생성보다 먼저 */
    if (logger_start(LOG_PATH) < 0)
        return 1;
    snprintf(line, sizeof(line), "시작 (사용자 %d명)", conf.nusers);
    app_log(line);

    /* 2) 장치, 동기화 객체 */
    if (dev_open_all() < 0)
        goto out_log;
    sem_init(&ev_sem, 0, 0);
    if (threads_init() < 0) {
        printf("threads_init 실패\n");
        goto out_dev;
    }

    /* 3) 시그널 → SIGIO → 드라이버 상태 정리 */
    if (setup_signals() < 0 || setup_sigio() < 0) {
        perror("signal setup");
        goto out_dev;
    }
    hw_start();

    /* 4) 스레드: 시그널을 막은 채 만들고 → main만 다시 받기 */
    sigemptyset(&set);
    sigaddset(&set, SIGIO);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGHUP);
    pthread_sigmask(SIG_BLOCK, &set, NULL);
    if (threads_start() < 0) {
        printf("스레드 생성 실패\n");
        pthread_sigmask(SIG_UNBLOCK, &set, NULL);
        goto out_quiet;
    }
    started = 1;
    pthread_sigmask(SIG_UNBLOCK, &set, NULL);

    snprintf(line, sizeof(line), "대기 중 (pid %d). Ctrl+C 종료", getpid());
    msg(line);

    /* 5) main 루프 */
    for (;;) {
        wait_event(next_deadline());

        if (got_int)
            break;
        if (got_hup) {
            got_hup = 0;
            reload_conf();
        }
        if (got_sigio) {
            got_sigio = 0;                  /* 먼저 지우고 꺼내기 */
            handle_sensors();
        }
        handle_events();
        check_timeouts();
        sync_shared();                      /* 이번 반복의 결과를 상태 줄에 반영 */
    }

    msg("종료");
    app_log("종료");

out_quiet:
    echo_on();                              /* 비밀번호 입력 중 Ctrl+C여도 쉘 입력이 보이게 */
    hw_quiet();
    if (started)
        threads_stop();
out_dev:
    dev_close_all();
    sem_destroy(&ev_sem);
out_log:
    logger_stop();
    return 0;
}