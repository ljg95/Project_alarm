#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <fcntl.h>
#include <sys/types.h>
#include <pthread.h>
#include <sys/syscall.h>
#include <linux/ioctl.h>
#include "../include/alarm_ioctl.h"

int main()
{
    pid_t pid_temp;

    pid_temp = fork();
    if(pid_temp == 0){
        // 자식 프로세스 
    }else{
        // 부모 프로세스

    }

    return 0;
}