#include <stdio.h>
#include <string.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include "alarm_app.h"

static int   log_fd  = -1;      /* 부모: pipe 쓰는 쪽 */
static pid_t log_pid = -1;

/* 자식 프로세스: pipe에서 한 줄씩 읽어 시각을 붙여 파일에 기록 */
static void logger_child(int rfd, const char *path)
{
    FILE *in, *out;
    char line[256], ts[32];
    time_t t;
    struct tm tm;

    umask(077);                                 /* 새로 만드는 로그 파일 권한 0600 */
    in  = fdopen(rfd, "r");
    out = fopen(path, "a");
    if (!in || !out)
        _exit(1);

    while (fgets(line, sizeof(line), in)) {     /* 부모가 pipe를 닫으면 NULL (EOF) */
        t = time(NULL);
        localtime_r(&t, &tm);
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm);
        fprintf(out, "%s %s", ts, line);
        fflush(out);                            /* 바로 파일에 (tail -f로 볼 수 있게) */
    }

    fclose(out);
    fclose(in);
    _exit(0);
}

int logger_start(const char *path)
{
    int fds[2];

    if (pipe(fds) < 0) {
        perror("pipe");
        return -1;
    }

    fflush(stdout);                             /* 버퍼 내용이 자식에 복사돼 두 번 찍히지 않게 */
    log_pid = fork();
    if (log_pid < 0) {
        perror("fork");
        close(fds[0]);
        close(fds[1]);
        return -1;
    }

    if (log_pid == 0) {                         /* 자식 */
        close(fds[1]);
        signal(SIGINT, SIG_IGN);                /* Ctrl+C는 그룹 전체에 감: 자식은 무시 */
        signal(SIGHUP, SIG_IGN);
        logger_child(fds[0], path);             /* 돌아오지 않음 */
    }

    close(fds[0]);                              /* 부모 */
    log_fd = fds[1];
    return 0;
}

void logger_stop(void)
{
    if (log_fd < 0)
        return;
    close(log_fd);                              /* 자식 fgets가 EOF → 자식 종료 */
    log_fd = -1;
    waitpid(log_pid, NULL, 0);                  /* 자식 회수 (좀비 방지) */
}

/* 한 줄을 write 한 번으로: PIPE_BUF(4096) 이하라 원자적 → 스레드끼리 섞이지 않음 */
void app_log(const char *s)
{
    char buf[256];
    int n;

    if (log_fd < 0)
        return;

    n = snprintf(buf, sizeof(buf), "%s\n", s);
    if (n < 0)
        return;
    if (n >= (int)sizeof(buf)) {            /* 잘렸으면 끝을 개행으로 */
        n = sizeof(buf) - 1;
        buf[n - 1] = '\n';
    }
    if (write(log_fd, buf, n) < 0) {
        /* 로거가 죽었으면 무시 */
    }
}