#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <crypt.h>
#include "alarm_app.h"

static struct termios saved_tio;
static int saved_valid;

/* ECHO만 끔: ICANON(줄 단위), ISIG(Ctrl+C)는 그대로 */
void echo_off(void)
{
    struct termios t;

    if (saved_valid)
        return;
    if (tcgetattr(STDIN_FILENO, &saved_tio) < 0)
        return;                                 /* 터미널이 아님 (파이프 등) */
    t = saved_tio;
    t.c_lflag &= ~ECHO;
    tcsetattr(STDIN_FILENO, TCSANOW, &t);
    saved_valid = 1;
}

void echo_on(void)
{
    if (!saved_valid)
        return;
    tcsetattr(STDIN_FILENO, TCSANOW, &saved_tio);
    saved_valid = 0;
}

/* 정확히 6자리, 모두 숫자 */
int pw_format_ok(const char *pw)
{
    int i;

    if (strlen(pw) != PW_LEN)
        return 0;
    for (i = 0; i < PW_LEN; i++)
        if (pw[i] < '0' || pw[i] > '9')
            return 0;
    return 1;
}

/* 같은 숫자 반복(111111), 연속(123456, 654321)이면 1 */
int pw_simple(const char *pw)
{
    int i, same = 1, up = 1, down = 1;

    for (i = 1; i < PW_LEN; i++) {
        if (pw[i] != pw[i - 1])     same = 0;
        if (pw[i] != pw[i - 1] + 1) up = 0;
        if (pw[i] != pw[i - 1] - 1) down = 0;
    }
    return same || up || down;
}

int pw_make_hash(const char *pw, char *out, size_t size)
{
    const char *salt, *h;

    salt = crypt_gensalt("$6$", 0, NULL, 0);   /* OS 난수로 새 솔트 */
    if (!salt)
        return -1;
    h = crypt(pw, salt);
    if (!h || h[0] == '*' || strlen(h) >= size) /* 실패하면 "*0" 같은 값 */
        return -1;
    strcpy(out, h);
    return 0;
}

/* 일치하는 사람 번호, 없으면 -1. 찾아도 끝까지 비교 (타이밍 차이 줄이기) */
int pw_find_user(const struct app_conf *c, const char *pw)
{
    const char *h;
    int i, found = -1;

    if (!pw_format_ok(pw))
        return -1;
    for (i = 0; i < c->nusers; i++) {
        h = crypt(pw, c->users[i].hash);        /* 저장된 해시의 솔트로 계산 */
        if (h && strcmp(h, c->users[i].hash) == 0 && found < 0)
            found = i;
    }
    return found;
}

/* 화면에 안 보이게 한 줄 읽기 (hash/check 명령 전용, 단일 스레드) */
static void read_pw(const char *prompt, char *buf, int size)
{
    printf("%s", prompt);
    fflush(stdout);
    echo_off();
    if (!fgets(buf, size, stdin))
        buf[0] = '\0';
    echo_on();
    printf("\n");                               /* 에코가 꺼져 Enter도 안 보였으니 줄바꿈 */
    buf[strcspn(buf, "\r\n")] = '\0';
}

int cmd_hash(void)
{
    char a[64], b[64], h[128];
    int ret = 1;

    read_pw("New password: ", a, sizeof(a));
    if (!pw_format_ok(a) || pw_simple(a)) {
        printf("사용할 수 없는 비밀번호예요 (숫자 6자리, 단순한 패턴 금지)\n");
        goto out;
    }
    read_pw("Again: ", b, sizeof(b));
    if (strcmp(a, b) != 0) {
        printf("두 번 입력한 값이 달라요\n");
        goto out;
    }
    if (pw_make_hash(a, h, sizeof(h)) < 0) {
        printf("해시를 만들지 못했어요\n");
        goto out;
    }
    printf("user=이름:admin:%s\n", h);
    ret = 0;
out:
    memset(a, 0, sizeof(a));                    /* 비밀번호를 메모리에 남기지 않음 */
    memset(b, 0, sizeof(b));
    return ret;
}

/* S1 확인용: 비밀번호로 누구인지 찾기 */
int cmd_check(const struct app_conf *c)
{
    char a[64];
    int u;

    read_pw("Password: ", a, sizeof(a));
    u = pw_find_user(c, a);
    memset(a, 0, sizeof(a));

    if (u < 0) {
        printf("비밀번호가 틀렸어요\n");
        return 1;
    }
    printf("환영해요, %s\n", c->users[u].name);
    return 0;
}