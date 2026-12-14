#include <stdio.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <errno.h>
#include <string.h>
#include <fcntl.h>
#include <stdlib.h>     /* atoi */
#include "alarm_ioctl.h"
#include <signal.h>
#include <fcntl.h>

static volatile sig_atomic_t got_sigio = 0;

static void on_sigio(int sig)
{
    got_sigio = 1;              /* 핸들러는 표시만. 실제 처리는 main 에서 */
}

/* 드라이버 GET_RAW의 pins[] 순서와 같아야 함 */
static const char *pin_name[ALARM_PIN_COUNT] = {
    "led0", "led1", "led2", "trig0", "trig1",
    "echo0", "echo1", "key0", "key1", "key2",
};

static void usage(const char *prog)
{
    printf("usage: %s <command>\n", prog);
    printf("  version   driver version\n");
    printf("  config    DT config values\n");
    printf("  raw       register values (read only)\n");
    printf("  led <idx> <0|1>   LED on/off (0=green 1=yellow 2=red)\n");
    printf("  inputs [-w]       key/echo state (-w: watch, Ctrl+C to stop)\n");
    printf("  irqs              IRQ numbers (echo hand/door, key1~3)\n");
    printf("  beep <hz> [ms]    buzzer (hz 0 = off, ms 0 or omitted = keep on)\n");
    printf("  %s keys              : 키 입력 기다리기 (Ctrl+C 종료)\n", prog);
    printf("  %s sensors           : 센서 이벤트 기다리기 (SIGIO, Ctrl+C 종료)\n", prog);
    printf("  %s dist              : 두 센서의 최근 거리\n", prog);
    printf("  %s mode <dormant|active> : 동작 모드\n", prog);
    printf("  %s measure <0|1>         : 구간 인식 끄기/켜기 (ACTIVE 에서만)\n", prog);
}

int main(int argc, char *argv[]){
    int fd;
    __u32 v;

    /* 인자 없으면 장치 열기 전에 종료 */
    if(argc < 2){
        usage(argv[0]);
        return 1;
    }

    fd = open(ALARM_DEV_CTRL, O_RDWR);
    if(fd < 0){
        printf("apptest: %s (%d)\n", strerror(errno), __LINE__);
        return 1;
    }

    /* 모든 명령 전에 버전 확인 */
    if(ioctl(fd, ALARM_GET_VERSION, &v) < 0){
        printf("apptest: %s (%d)\n", strerror(errno), __LINE__);
        close(fd);
        return 1;
    }
    if(v != ALARM_DRV_VERSION){
        printf("warning: driver version %u, app version %u (rebuild both)\n",
               v, ALARM_DRV_VERSION);
    }

    if(strcmp(argv[1], "version") == 0){
        printf("driver version: %u\n", v);
    }
    else if(strcmp(argv[1], "config") == 0){
        struct alarm_config cfg;

        if(ioctl(fd, ALARM_GET_CONFIG, &cfg) < 0){
            printf("apptest: %s (%d)\n", strerror(errno), __LINE__);
            close(fd);
            return 1;
        }

        printf("pins   : led=%u,%u,%u trig=%u,%u echo=%u,%u key=%u,%u,%u\n",
            cfg.led_pin[0], cfg.led_pin[1], cfg.led_pin[2],
            cfg.trig_pin[0], cfg.trig_pin[1],
            cfg.echo_pin[0], cfg.echo_pin[1],
            cfg.key_pin[0], cfg.key_pin[1], cfg.key_pin[2]);

        printf("common : poll=%u debounce=%u blink=%u beep=%u\n",
            cfg.poll_ms, cfg.debounce_ms, cfg.alarm_blink_ms, cfg.beep_ms);

        printf("door   : trip=%u block=%u clear=%u\n",
            cfg.door_trip_cm, cfg.door_block_count, cfg.door_clear_count);

        printf("zone   : near=%u-%u mid=%u-%u far=%u-%u none=%u stable=%u/%u empty=%u\n",
            cfg.zone_near_cm[0], cfg.zone_near_cm[1],
            cfg.zone_mid_cm[0], cfg.zone_mid_cm[1],
            cfg.zone_far_cm[0], cfg.zone_far_cm[1],
            cfg.zone_none_cm, cfg.zone_stable[0], cfg.zone_stable[1],
            cfg.zone_empty_count);

        printf("wake   : cm=%u count=%u poll=%u\n",
            cfg.wake_cm, cfg.wake_count, cfg.wake_poll_ms);
    }
    else if(strcmp(argv[1], "raw") == 0){
        struct alarm_config cfg;
        struct alarm_raw raw;
        __u32 pins[ALARM_PIN_COUNT];
        int i;

        /* 핀 번호를 알아야 rio 비트를 꺼낼 수 있음 */
        if(ioctl(fd, ALARM_GET_CONFIG, &cfg) < 0){
            printf("apptest: %s (%d)\n", strerror(errno), __LINE__);
            close(fd);
            return 1;
        }
        if(ioctl(fd, ALARM_GET_RAW, &raw) < 0){
            printf("apptest: %s (%d)\n", strerror(errno), __LINE__);
            close(fd);
            return 1;
        }

        /* 드라이버와 같은 순서 */
        pins[0] = cfg.led_pin[0];  pins[1] = cfg.led_pin[1];  pins[2] = cfg.led_pin[2];
        pins[3] = cfg.trig_pin[0]; pins[4] = cfg.trig_pin[1];
        pins[5] = cfg.echo_pin[0]; pins[6] = cfg.echo_pin[1];
        pins[7] = cfg.key_pin[0];  pins[8] = cfg.key_pin[1];  pins[9] = cfg.key_pin[2];

        printf("rio  out=0x%08x oe=0x%08x in=0x%08x\n",
               raw.rio_out, raw.rio_oe, raw.rio_in);
        printf("name   pin func oe out in  ie pu pd   ctrl       pads\n");

        for(i = 0; i < ALARM_PIN_COUNT; i++){
            printf("%-6s %3u %4u %2u %3u %2u  %2u %2u %2u   0x%08x 0x%08x\n",
                pin_name[i], pins[i],
                raw.ctrl[i] & 0x1f,              /* FUNCSEL */
                (raw.rio_oe  >> pins[i]) & 1,    /* 출력 켜짐 */
                (raw.rio_out >> pins[i]) & 1,    /* 출력 값 */
                (raw.rio_in  >> pins[i]) & 1,    /* 입력 값 */
                (raw.pads[i] >> 6) & 1,          /* IE: 입력 켜짐 */
                (raw.pads[i] >> 3) & 1,          /* PUE: 풀업 */
                (raw.pads[i] >> 2) & 1,          /* PDE: 풀다운 */
                raw.ctrl[i], raw.pads[i]);
        }
    }else if(strcmp(argv[1], "led") == 0){
        struct alarm_led led;
        int lfd;

        if(argc < 4){
            usage(argv[0]);
            close(fd);
            return 1;
        }

        led.idx = atoi(argv[2]);
        led.on  = atoi(argv[3]);

        /* LED는 /dev/alarm_led 로 */
        lfd = open(ALARM_DEV_LED, O_RDWR);
        if(lfd < 0){
            printf("apptest: %s: %s (%d)\n", ALARM_DEV_LED, strerror(errno), __LINE__);
            close(fd);
            return 1;
        }

        if(ioctl(lfd, ALARM_SET_LED, &led) < 0){
            printf("apptest: SET_LED: %s (%d)\n", strerror(errno), __LINE__);
            close(lfd);
            close(fd);
            return 1;
        }

        printf("led %u -> %s\n", led.idx, led.on ? "on" : "off");
        close(lfd);
    }    else if(strcmp(argv[1], "inputs") == 0){
        struct alarm_inputs in, prev;
        int watch = (argc >= 3 && strcmp(argv[2], "-w") == 0);
        int first = 1;

        do {
            if(ioctl(fd, ALARM_GET_INPUTS, &in) < 0){
                printf("apptest: GET_INPUTS: %s (%d)\n", strerror(errno), __LINE__);
                close(fd);
                return 1;
            }

            /* 처음이거나 값이 바뀌었을 때만 출력 */
            if(first || memcmp(&in, &prev, sizeof(in)) != 0){
                printf("key=%u,%u,%u echo=%u,%u\n",
                       in.key[0], in.key[1], in.key[2],
                       in.echo[0], in.echo[1]);
                prev = in;
                first = 0;
            }

            if(watch)
                usleep(50 * 1000);      /* 50ms마다 확인 */
        } while(watch);
    }    else if(strcmp(argv[1], "irqs") == 0){
        struct alarm_irqs irqs;

        if(ioctl(fd, ALARM_GET_IRQS, &irqs) < 0){
            printf("apptest: GET_IRQS: %s (%d)\n", strerror(errno), __LINE__);
            close(fd);
            return 1;
        }

        printf("echo : hand=%d door=%d\n", irqs.echo[0], irqs.echo[1]);
        printf("key  : key1=%d key2=%d key3=%d\n", irqs.key[0], irqs.key[1], irqs.key[2]);
    }    else if(strcmp(argv[1], "beep") == 0){
        struct alarm_beep beep;
        int bfd;

        if(argc < 3){
            usage(argv[0]);
            close(fd);
            return 1;
        }

        beep.hz = atoi(argv[2]);
        beep.ms = (argc >= 4) ? atoi(argv[3]) : 0;    /* ms 생략하면 0 */

        /* 부저는 /dev/alarm_buzzer 로 */
        bfd = open(ALARM_DEV_BUZZER, O_RDWR);
        if(bfd < 0){
            printf("apptest: %s: %s (%d)\n", ALARM_DEV_BUZZER, strerror(errno), __LINE__);
            close(fd);
            return 1;
        }

        if(ioctl(bfd, ALARM_BEEP, &beep) < 0){
            printf("apptest: BEEP: %s (%d)\n", strerror(errno), __LINE__);
            close(bfd);
            close(fd);
            return 1;
        }

        if(beep.hz == 0)
            printf("beep off\n");
        else
            printf("beep %u Hz, %u ms\n", beep.hz, beep.ms);

        close(bfd);
    }else if (strcmp(argv[1], "keys") == 0) {
        struct alarm_key_event ev;
        int kfd = open(ALARM_DEV_KEY, O_RDONLY);
        if (kfd < 0) {
            perror("open " ALARM_DEV_KEY);
            close(fd);
            return 1;
        }

        printf("키를 누르세요 (Ctrl+C 종료)\n");
        while (1) {
            ssize_t n = read(kfd, &ev, sizeof(ev));     /* 키가 눌릴 때까지 여기서 잠듦 */
            if (n < 0) {
                perror("read");
                break;
            }
            if (n != sizeof(ev)) {
                printf("짧은 읽기 %zd\n", n);
                break;
            }
            printf("key%u  (t=%u ms)\n", ev.key, ev.time_ms);
        }
        close(kfd);
    }else if (strcmp(argv[1], "sensors") == 0) {
        struct alarm_sensor_evt ev;
        const char *zname[] = {"NONE", "NEAR", "MID", "FAR"};
        int ufd = open(ALARM_DEV_ULTRA, O_RDONLY);
        if (ufd < 0) {
            perror("open " ALARM_DEV_ULTRA);
            close(fd);
            return 1;
        }

        signal(SIGIO, on_sigio);
        fcntl(ufd, F_SETOWN, getpid());                         /* SIGIO 는 나에게 */
        fcntl(ufd, F_SETFL, fcntl(ufd, F_GETFL) | FASYNC);      /* 알림 켜기 → .fasync */

        printf("센서 이벤트 기다리는 중 (Ctrl+C 종료)\n");
        while (1) {
            pause();                    /* 시그널이 올 때까지 잠듦 */
            if (!got_sigio)
                continue;
            got_sigio = 0;

            while (ioctl(ufd, ALARM_GET_SENSOR_EVT, &ev) == 0) {   /* -EAGAIN 까지 다 꺼내기 */
                if (ev.type == ALARM_EVT_ZONE)
                    printf("[%u ms] hand ZONE %s\n", ev.time_ms, ev.value <= 3 ? zname[ev.value] : "?");
                else if (ev.type == ALARM_EVT_DOOR_BLOCKED)
                    printf("[%u ms] door BLOCKED\n", ev.time_ms);
                else if (ev.type == ALARM_EVT_DOOR_CLEARED)
                    printf("[%u ms] door CLEARED\n", ev.time_ms);
                else if (ev.type == ALARM_EVT_PRESENCE)     
                    printf("[%u ms] hand PRESENCE\n", ev.time_ms);
                else
                    printf("[%u ms] sensor %u type %u value %u\n", ev.time_ms, ev.sensor, ev.type, ev.value);
            }
        }
        close(ufd);
    } else if (strcmp(argv[1], "dist") == 0) {
        struct alarm_dist d;
        int ufd = open(ALARM_DEV_ULTRA, O_RDONLY);
        if (ufd < 0) {
            perror("open " ALARM_DEV_ULTRA);
            close(fd);
            return 1;
        }
        for (d.sensor = 0; d.sensor < 2; d.sensor++) {
            struct alarm_dist q = d;
            if (ioctl(ufd, ALARM_GET_DIST, &q) < 0)
                perror("GET_DIST");
            else
                printf("%s : %u cm\n", q.sensor == 0 ? "hand" : "door", q.cm);
        }
        close(ufd);
    } else if (strcmp(argv[1], "mode") == 0 && argc >= 3) {
        __u32 m = (strcmp(argv[2], "active") == 0) ? ALARM_MODE_ACTIVE : ALARM_MODE_DORMANT;
        if (ioctl(fd, ALARM_SET_MODE, &m) < 0)
            perror("SET_MODE");
        else
            printf("mode %s\n", m == ALARM_MODE_ACTIVE ? "ACTIVE" : "DORMANT");
    } else if (strcmp(argv[1], "measure") == 0 && argc >= 3) {
        __u32 on = atoi(argv[2]) ? 1 : 0;
        int ufd = open(ALARM_DEV_ULTRA, O_RDONLY);
        if (ufd < 0) {
            perror("open " ALARM_DEV_ULTRA);
            close(fd);
            return 1;
        }
        if (ioctl(ufd, ALARM_MEASURE, &on) < 0)
            perror("MEASURE");
        else
            printf("measure %s\n", on ? "ON" : "OFF");
        close(ufd);
    } else if (strcmp(argv[1], "alarm") == 0 && argc >= 3) {
        __u32 pat;
        int bfd;

        if (strcmp(argv[2], "off") == 0)
            pat = ALARM_PAT_OFF;
        else if (strcmp(argv[2], "fail") == 0)
            pat = ALARM_PAT_FAIL;
        else if (strcmp(argv[2], "siren") == 0)
            pat = ALARM_PAT_SIREN;
        else {
            printf("usage: alarm <off|fail|siren>\n");
            close(fd);
            return 1;
        }

        bfd = open(ALARM_DEV_BUZZER, O_RDWR);
        if (bfd < 0) {
            perror("open " ALARM_DEV_BUZZER);
            close(fd);
            return 1;
        }
        if (ioctl(bfd, ALARM_SET_ALARM, &pat) < 0)
            perror("SET_ALARM");
        else
            printf("alarm %s\n", argv[2]);
        close(bfd);
    }
    else{
        printf("unknown command: %s\n", argv[1]);
        usage(argv[0]);
        close(fd);
        return 1;
    }

    close(fd);
    return 0;
}