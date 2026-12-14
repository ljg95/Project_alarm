#include <stdio.h>
#include <string.h>
#include "alarm_app.h"

/* 길이 4~8, allowed에 있는 글자만 */
static int pat_ok(const char *p, const char *allowed)
{
    size_t n = strlen(p);

    if (n < PAT_MIN || n > PAT_MAX)
        return 0;
    for (; *p; p++)
        if (!strchr(allowed, *p))
            return 0;
    return 1;
}

/* "이름:역할:해시" (해시 안에는 ':'가 없어서 앞의 두 개만 자르면 됨) */
static int parse_user(char *s, struct app_conf *c)
{
    char *name = s, *role, *hash;
    struct app_user *u;
    int i;

    role = strchr(name, ':');
    if (!role)
        return -1;
    *role++ = '\0';

    hash = strchr(role, ':');
    if (!hash)
        return -1;
    *hash++ = '\0';

    if (c->nusers >= MAX_USERS)
        return -1;
    if (name[0] == '\0' || strlen(name) >= sizeof(u->name))
        return -1;
    if (strncmp(hash, "$6$", 3) != 0 || strlen(hash) >= sizeof(u->hash))
        return -1;
    for (i = 0; i < c->nusers; i++)
        if (strcmp(c->users[i].name, name) == 0)
            return -1;                          /* 이름 중복 */

    u = &c->users[c->nusers];
    if (strcmp(role, "admin") == 0)
        u->admin = 1;
    else if (strcmp(role, "user") == 0)
        u->admin = 0;
    else
        return -1;

    strcpy(u->name, name);
    strcpy(u->hash, hash);
    c->nusers++;
    return 0;
}

/* 성공했을 때만 *out에 복사 → 실패해도 기존 설정 유지 (SIGHUP 대비) */
int conf_load(const char *path, struct app_conf *out)
{
    struct app_conf c;
    char line[256];
    int lineno = 0, admins = 0, i;
    FILE *fp;

    memset(&c, 0, sizeof(c));

    fp = fopen(path, "r");
    if (!fp) {
        perror(path);
        return -1;
    }

    while (fgets(line, sizeof(line), fp)) {
        lineno++;
        line[strcspn(line, "\r\n")] = '\0';     /* 줄 끝 개행 제거 */

        if (line[0] == '\0' || line[0] == '#')
            continue;

        if (strncmp(line, "key_pattern=", 12) == 0) {
            if (!pat_ok(line + 12, "123"))
                goto bad;
            strcpy(c.key_pattern, line + 12);
        } else if (strncmp(line, "dist_pattern=", 13) == 0) {
            if (!pat_ok(line + 13, "NMF"))
                goto bad;
            strcpy(c.dist_pattern, line + 13);
        } else if (strncmp(line, "user=", 5) == 0) {
            if (parse_user(line + 5, &c) < 0)
                goto bad;
        } else {
            goto bad;
        }
    }
    fclose(fp);

    for (i = 0; i < c.nusers; i++)
        admins += c.users[i].admin;

    if (!c.key_pattern[0] || !c.dist_pattern[0] || c.nusers == 0 || admins != 1) {
        fprintf(stderr, "%s: key_pattern, dist_pattern, user(관리자 정확히 1명)가 필요해요\n", path);
        return -1;
    }

    *out = c;
    return 0;

bad:
    fprintf(stderr, "%s:%d: 형식이 잘못됐어요\n", path, lineno);    /* 줄 내용은 출력 안 함 (해시·패턴) */
    fclose(fp);
    return -1;
}