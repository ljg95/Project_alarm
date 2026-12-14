#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "alarm_app.h"

int fd_ctrl = -1, fd_led = -1, fd_buzzer = -1, fd_key = -1, fd_ultra = -1;

static int open_one(const char *path, int flags)
{
    int fd = open(path, flags);

    if (fd < 0)
        perror(path);
    return fd;
}

int dev_open_all(void)
{
    __u32 ver;

    fd_ctrl = open_one(ALARM_DEV_CTRL, O_RDWR);
    if (fd_ctrl < 0)
        goto fail;

    if (ioctl(fd_ctrl, ALARM_GET_VERSION, &ver) < 0) {
        perror("GET_VERSION");
        goto fail;
    }
    if (ver != ALARM_DRV_VERSION) {
        fprintf(stderr, "드라이버 버전 %u, 앱 헤더 버전 %u: 둘 다 다시 빌드하세요\n",
                ver, ALARM_DRV_VERSION);
        goto fail;
    }

    fd_led    = open_one(ALARM_DEV_LED, O_RDWR);
    fd_buzzer = open_one(ALARM_DEV_BUZZER, O_RDWR);
    fd_key    = open_one(ALARM_DEV_KEY, O_RDONLY);
    fd_ultra  = open_one(ALARM_DEV_ULTRA, O_RDONLY);
    if (fd_led < 0 || fd_buzzer < 0 || fd_key < 0 || fd_ultra < 0)
        goto fail;
    return 0;

fail:
    dev_close_all();
    return -1;
}

void dev_close_all(void)
{
    if (fd_ultra  >= 0) close(fd_ultra);
    if (fd_key    >= 0) close(fd_key);
    if (fd_buzzer >= 0) close(fd_buzzer);
    if (fd_led    >= 0) close(fd_led);
    if (fd_ctrl   >= 0) close(fd_ctrl);
    fd_ctrl = fd_led = fd_buzzer = fd_key = fd_ultra = -1;
}

int dev_led(int idx, int on)
{
    struct alarm_led l = { .idx = idx, .on = on };

    return ioctl(fd_led, ALARM_SET_LED, &l);
}

int dev_beep(int hz, int ms)
{
    struct alarm_beep b = { .hz = hz, .ms = ms };

    return ioctl(fd_buzzer, ALARM_BEEP, &b);    /* 경보 중이면 -1 (EBUSY): 무시해도 됨 */
}

int dev_alarm(int pat)
{
    __u32 v = pat;

    return ioctl(fd_buzzer, ALARM_SET_ALARM, &v);
}

int dev_mode(int mode)
{
    __u32 v = mode;

    return ioctl(fd_ctrl, ALARM_SET_MODE, &v);
}

int dev_measure(int on)
{
    __u32 v = on;

    return ioctl(fd_ultra, ALARM_MEASURE, &v);  /* DORMANT면 -1 (EINVAL) */
}

int dev_get_dist(int sensor)
{
    struct alarm_dist d = { .sensor = sensor };

    if (ioctl(fd_ultra, ALARM_GET_DIST, &d) < 0)
        return -1;
    return d.cm;
}

int dev_get_sensor_evt(struct alarm_sensor_evt *ev)
{
    return ioctl(fd_ultra, ALARM_GET_SENSOR_EVT, ev) == 0 ? 0 : -1;
}