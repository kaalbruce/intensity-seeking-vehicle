/*
 * vehicle.c  -  Intensity-seeking vehicle with a no-return path, over TCP or UDP
 * -----------------------------------------------------------------------------
 * PROBLEM (our reading of it):
 *   A vehicle moves on a 2-D field (grid). Every cell has an "intensity"
 *   (signal strength / light / heat / photon count; defined below).
 *     1. The vehicle moves only if a neighbour has MORE intensity than its cell.
 *     2. Once it leaves a cell it must NEVER go back to it.
 *     3. It moves "optimally":
 *          greedy : steepest ascent, always to the brightest neighbour (live sensing)
 *          dp     : forward-only drive (row+1 each step, lane change <= 1) that
 *                   collects the maximum total intensity (dynamic programming)
 *     4. All sensor data and move commands travel over TCP or UDP sockets.
 *
 * ARCHITECTURE (client/server, two processes):
 *   [ WORLD / SENSOR SERVER ]  <--- TCP or UDP --->  [ VEHICLE CONTROLLER ]
 *     owns the intensity map        SENSE / MOVE        decides where to go
 *     checks the no-return rule     text protocol       keeps its own visited[]
 *
 * INTENSITY (our definition):  I(r,c) = sum over sources k of  P_k / (1 + d_k^2 / S)
 *   inverse-square fall-off from point sources: a strong one (global peak) and a
 *   weaker one (local peak), to show where a greedy vehicle can get stuck.
 *
 * PROTOCOL (one text line per message; each request starts with a sequence no.)
 *   seq HELLO        -> seq MAP R C
 *   seq START r c    -> seq OK I            place the vehicle
 *   seq SENSE        -> seq SENSE v0..v8    3x3 around the vehicle, -1 = outside
 *   seq MOVE r c     -> seq OK I | seq DENY reason
 *   seq ROW r        -> seq ROW v0..v(C-1)  one map row (dp mode)
 *   seq BYE          -> seq BYE
 *
 * BUILD
 *   Windows (MinGW): gcc -std=c99 -Wall -O2 vehicle.c -o vehicle.exe -lws2_32
 *   Linux / macOS  : gcc -std=c99 -Wall -O2 vehicle.c -o vehicle
 * RUN, two terminals
 *   vehicle server 9000 tcp 10 10 7                  port proto rows cols [seed]
 *   vehicle server 9000 tcp file grid.txt            map from file: "R C" then R*C values
 *   vehicle client 127.0.0.1 9000 tcp 0 0 greedy     ip port proto row col [greedy|dp]
 * RUN, one terminal (server and client in one process over loopback)
 *   vehicle demo tcp 10 10 0 0 greedy 7              proto rows cols row col mode [seed]
 */
#define _CRT_SECURE_NO_WARNINGS
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <limits.h>

#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #ifdef _MSC_VER
    #pragma comment(lib, "ws2_32.lib")
  #endif
  #define CLOSESOCK closesocket
#else
  #include <sys/types.h>
  #include <sys/socket.h>
  #include <sys/time.h>
  #include <netinet/in.h>
  #include <arpa/inet.h>
  #include <unistd.h>
  typedef int SOCKET;
  #define INVALID_SOCKET (-1)
  #define CLOSESOCK close
#endif

#define BUF  16384
#define MAXC 1000                                           /* max columns, keeps one ROW in one datagram */

static int   R, C;                                          /* map size, chosen at run time */
static int  *grid;                                          /* server: intensity field (heap, dynamic) */
static char *seen;                                          /* server: cells the vehicle already used */
static int   pr = -1, pc = -1;                              /* server: vehicle position */

#define IDX(r, c)    ((r) * C + (c))
#define INSIDE(r, c) ((r) >= 0 && (r) < R && (c) >= 0 && (c) < C)

/* ================================================================ channel === */
typedef struct {
    SOCKET s;
    int udp;
    struct sockaddr_in peer;                                /* UDP: where replies/requests go */
    socklen_t plen;
} Chan;

static int ch_send(Chan *ch, const char *msg)
{
    int len = (int)strlen(msg), sent = 0;
    if (ch->udp)
        return sendto(ch->s, msg, len, 0, (struct sockaddr *)&ch->peer, ch->plen) == len ? len : -1;
    while (sent < len) {                                    /* TCP send() may write only part */
        int n = send(ch->s, msg + sent, len - sent, 0);
        if (n <= 0) return -1;
        sent += n;
    }
    return sent;
}

/* returns 1 = message received, 0 = peer closed, -1 = error/timeout */
static int ch_recv(Chan *ch, char *buf, int cap)
{
    int i = 0;
    if (ch->udp) {                                          /* UDP: one datagram = one message */
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        int n = recvfrom(ch->s, buf, cap - 1, 0, (struct sockaddr *)&from, &fl);
        if (n < 0) return -1;
        ch->peer = from;
        ch->plen = fl;
        buf[n] = '\0';
        buf[strcspn(buf, "\r\n")] = '\0';
        return 1;
    }
    for (;;) {                                              /* TCP: a byte stream, split on '\n' */
        char c;
        int n = recv(ch->s, &c, 1, 0);
        if (n == 0) return 0;
        if (n < 0) return -1;
        if (c == '\n') break;
        if (c != '\r' && i < cap - 1) buf[i++] = c;
    }
    buf[i] = '\0';
    return 1;
}

static void set_timeout(SOCKET s, int ms)
{
#ifdef _WIN32
    DWORD t = (DWORD)ms;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char *)&t, sizeof t);
#else
    struct timeval tv;
    tv.tv_sec = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char *)&tv, sizeof tv);
#endif
}

static SOCKET open_server(int udp, const char *ip, int port, int *bound_port)
{
    struct sockaddr_in a;
    socklen_t al = sizeof a;
    int yes = 1;
    SOCKET s = socket(AF_INET, udp ? SOCK_DGRAM : SOCK_STREAM, 0);
    if (s == INVALID_SOCKET) return s;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char *)&yes, sizeof yes);
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((unsigned short)port);
    a.sin_addr.s_addr = inet_addr(ip);
    if (bind(s, (struct sockaddr *)&a, sizeof a) < 0 || (!udp && listen(s, 4) < 0)) {
        CLOSESOCK(s);
        return INVALID_SOCKET;
    }
    getsockname(s, (struct sockaddr *)&a, &al);
    if (bound_port) *bound_port = ntohs(a.sin_port);
    return s;
}

static SOCKET open_client(int udp, const char *ip, int port, Chan *ch)
{
    SOCKET s = socket(AF_INET, udp ? SOCK_DGRAM : SOCK_STREAM, 0);
    memset(ch, 0, sizeof *ch);
    ch->s = s;
    ch->udp = udp;
    ch->peer.sin_family = AF_INET;
    ch->peer.sin_port = htons((unsigned short)port);
    ch->peer.sin_addr.s_addr = inet_addr(ip);
    ch->plen = sizeof ch->peer;
    if (s == INVALID_SOCKET) return s;
    if (!udp && connect(s, (struct sockaddr *)&ch->peer, sizeof ch->peer) < 0) {
        CLOSESOCK(s);
        return ch->s = INVALID_SOCKET;
    }
    set_timeout(s, 2000);                                   /* never hang forever on a lost packet */
    return s;
}

/* ================================================================== world === */
static int ok_size(int r, int c) { return r > 0 && c > 0 && c <= MAXC && r <= 10000 && (long)r * c <= 1000000L; }

static int alloc_world(void)
{
    grid = malloc(sizeof *grid * (size_t)R * C);
    seen = calloc((size_t)R * C, 1);
    return grid && seen ? 0 : -1;
}

static void build_world(unsigned seed)
{
    double P[2] = { 10000.0, 6000.0 }, S = R * C / 10.0 + 1.0;
    int sr[2], sc[2], k, r, c;
    srand(seed);
    for (k = 0; k < 2; k++) { sr[k] = rand() % R; sc[k] = rand() % C; }
    for (r = 0; r < R; r++)
        for (c = 0; c < C; c++) {
            double v = 0;
            for (k = 0; k < 2; k++) {
                double dr = r - sr[k], dc = c - sc[k];
                v += P[k] / (1.0 + (dr * dr + dc * dc) / S);
            }
            grid[IDX(r, c)] = (int)v;
        }
    printf("[world] sources: strong P=10000 at (%d,%d), weak P=6000 at (%d,%d)\n",
           sr[0], sc[0], sr[1], sc[1]);
}

static int load_world(const char *path)
{
    FILE *f = fopen(path, "r");
    int i;
    if (!f) return -1;
    if (fscanf(f, "%d %d", &R, &C) != 2 || !ok_size(R, C) || alloc_world()) { fclose(f); return -1; }
    for (i = 0; i < R * C; i++)
        if (fscanf(f, "%d", &grid[i]) != 1 || grid[i] < 0) { fclose(f); return -1; }  /* -1 is "outside" */
    fclose(f);
    return 0;
}

static void print_map(const char *mark)
{
    int r, c;
    if (R > 20 || C > 20) return;
    for (r = 0; r < R; r++) {
        for (c = 0; c < C; c++)
            printf(mark && mark[IDX(r, c)] ? "[%5d]" : " %5d ", grid[IDX(r, c)]);
        putchar('\n');
    }
}

static void report(void)
{
    int i, best = 0;
    for (i = 1; i < R * C; i++) if (grid[i] > grid[best]) best = i;
    if (pr >= 0)
        printf("[world] vehicle ended at (%d,%d) I=%d | global max I=%d at (%d,%d) -> %s\n",
               pr, pc, grid[IDX(pr, pc)], grid[best], best / C, best % C,
               IDX(pr, pc) == best ? "GLOBAL PEAK REACHED" : "stopped elsewhere (local peak / dp goal)");
    printf("[world] path driven, [ ] = visited:\n");
    print_map(seen);
}

/* the server's referee logic: answers one request */
static void handle(const char *req, char *out, int cap)
{
    long seq = 0;
    char cmd[16] = "";
    int a = 0, b = 0, n, dr, dc;
    int got = sscanf(req, "%ld %15s %d %d", &seq, cmd, &a, &b);

    if (got < 2) {
        snprintf(out, cap, "%ld ERR bad request\n", seq);
    } else if (!strcmp(cmd, "HELLO")) {
        snprintf(out, cap, "%ld MAP %d %d\n", seq, R, C);
    } else if (!strcmp(cmd, "START")) {
        if (got < 4 || !INSIDE(a, b)) { snprintf(out, cap, "%ld ERR bad start\n", seq); return; }
        memset(seen, 0, (size_t)R * C);
        pr = a; pc = b; seen[IDX(a, b)] = 1;
        printf("[world] vehicle placed at (%d,%d) I=%d\n", a, b, grid[IDX(a, b)]);
        snprintf(out, cap, "%ld OK %d\n", seq, grid[IDX(a, b)]);
    } else if (!strcmp(cmd, "SENSE")) {
        if (pr < 0) { snprintf(out, cap, "%ld ERR not started\n", seq); return; }
        n = snprintf(out, cap, "%ld SENSE", seq);
        for (dr = -1; dr <= 1; dr++)
            for (dc = -1; dc <= 1; dc++)
                n += snprintf(out + n, cap - n, " %d",
                              INSIDE(pr + dr, pc + dc) ? grid[IDX(pr + dr, pc + dc)] : -1);
        snprintf(out + n, cap - n, "\n");
    } else if (!strcmp(cmd, "MOVE")) {
        if (got < 4 || pr < 0)                     snprintf(out, cap, "%ld DENY bad move\n", seq);
        else if (a == pr && b == pc)               snprintf(out, cap, "%ld OK %d\n", seq, grid[IDX(a, b)]);      /* resent (UDP retry) */
        else if (!INSIDE(a, b))                    snprintf(out, cap, "%ld DENY outside map\n", seq);
        else if (abs(a - pr) > 1 || abs(b - pc) > 1) snprintf(out, cap, "%ld DENY not adjacent\n", seq);
        else if (seen[IDX(a, b)])                  snprintf(out, cap, "%ld DENY no-return rule\n", seq);
        else {
            pr = a; pc = b; seen[IDX(a, b)] = 1;
            printf("[world] vehicle moved to (%d,%d) I=%d\n", a, b, grid[IDX(a, b)]);
            snprintf(out, cap, "%ld OK %d\n", seq, grid[IDX(a, b)]);
        }
    } else if (!strcmp(cmd, "ROW")) {
        if (got < 3 || a < 0 || a >= R) { snprintf(out, cap, "%ld ERR bad row\n", seq); return; }
        n = snprintf(out, cap, "%ld ROW", seq);
        for (dc = 0; dc < C; dc++) n += snprintf(out + n, cap - n, " %d", grid[IDX(a, dc)]);
        snprintf(out + n, cap - n, "\n");
    } else if (!strcmp(cmd, "BYE")) {
        report();
        snprintf(out, cap, "%ld BYE\n", seq);
    } else {
        snprintf(out, cap, "%ld ERR unknown command\n", seq);
    }
}

static int serve_one(Chan *ch)
{
    char req[256], resp[BUF];
    int st = ch_recv(ch, req, sizeof req);
    if (st != 1) return st;
    handle(req, resp, sizeof resp);
    ch_send(ch, resp);
    return 1;
}

static int run_server(int port, int udp)
{
    SOCKET ls = open_server(udp, "0.0.0.0", port, NULL);
    if (ls == INVALID_SOCKET) { fprintf(stderr, "cannot bind port %d\n", port); return 1; }
    printf("[world] %d x %d map, %s server on port %d\n", R, C, udp ? "UDP" : "TCP", port);
    print_map(NULL);
    if (udp) {
        Chan ch;
        memset(&ch, 0, sizeof ch);
        ch.s = ls; ch.udp = 1;
        for (;;) serve_one(&ch);                            /* errors (e.g. Windows ICMP reset) are skipped */
    }
    for (;;) {
        Chan ch;
        SOCKET cs = accept(ls, NULL, NULL);
        if (cs == INVALID_SOCKET) continue;
        memset(&ch, 0, sizeof ch);
        ch.s = cs;
        printf("[world] vehicle connected\n");
        while (serve_one(&ch) == 1) { }
        CLOSESOCK(cs);
        printf("[world] vehicle disconnected\n");
    }
}

/* ================================================================ vehicle === */
static long  g_seq = 0;
static Chan *g_inproc = NULL;                               /* demo mode: the server is in this process */

/* send one request and wait for the reply with the same seq; resend on UDP loss.
   On success resp holds the reply without its seq number. */
static int request(Chan *ch, char *resp, int cap, const char *fmt, ...)
{
    char cmd[200], req[256];
    long seq = ++g_seq;
    int t, tries = ch->udp ? 3 : 1;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(cmd, sizeof cmd, fmt, ap);
    va_end(ap);
    snprintf(req, sizeof req, "%ld %s\n", seq, cmd);
    for (t = 0; t < tries; t++) {
        if (ch_send(ch, req) < 0) return -1;
        if (g_inproc) serve_one(g_inproc);
        while (ch_recv(ch, resp, cap) == 1) {
            if (atol(resp) == seq) {
                char *sp = strchr(resp, ' ');
                const char *body = sp ? sp + 1 : "";
                memmove(resp, body, strlen(body) + 1);
                return 0;
            }

            /* reply to an older resend: ignore it */
        }
        fprintf(stderr, "[vehicle] no reply to '%s' (try %d/%d)\n", cmd, t + 1, tries);
    }
    return -1;
}

static void print_path(const int *pr_, const int *pc_, const int *val, int n, long long total)
{
    int i;
    printf("[vehicle] path (%d cells, %d moves):\n  ", n, n - 1);
    for (i = 0; i < n; i++) printf("(%d,%d)=%d%s", pr_[i], pc_[i], val[i], i + 1 < n ? " -> " : "\n");
    printf("[vehicle] total intensity collected = %lld, final intensity = %d\n", total, val[n - 1]);
}

/* GREEDY: sense 8 neighbours, go to the brightest unvisited one that is
   strictly brighter than here; stop when none is (a peak). Strictly increasing
   intensity means the vehicle can never come back, and it must stop. */
static int drive_greedy(Chan *ch, int r, int c)
{
    char resp[BUF];
    size_t N = (size_t)R * C;
    char *visited = calloc(N, 1);                           /* vehicle's own memory */
    int *rr = malloc(sizeof(int) * N), *cc = malloc(sizeof(int) * N), *vv = malloc(sizeof(int) * N);
    int n = 0, cur, v[9], k;
    long long total;

    if (!visited || !rr || !cc || !vv) return 1;
    if (request(ch, resp, sizeof resp, "START %d %d", r, c) || sscanf(resp, "OK %d", &cur) != 1) {
        fprintf(stderr, "[vehicle] start failed: %s\n", resp);
        return 1;
    }
    visited[IDX(r, c)] = 1;
    rr[n] = r; cc[n] = c; vv[n++] = cur; total = cur;
    printf("[vehicle] start (%d,%d) I=%d\n", r, c, cur);

    for (;;) {
        int best = -1, bestv = cur;
        if (request(ch, resp, sizeof resp, "SENSE") ||
            sscanf(resp, "SENSE %d %d %d %d %d %d %d %d %d",
                   &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8]) != 9) {
            fprintf(stderr, "[vehicle] sensing failed\n");
            return 1;
        }
        for (k = 0; k < 9; k++) {
            int nr = r + k / 3 - 1, nc = c + k % 3 - 1;
            if (k == 4 || !INSIDE(nr, nc) || v[k] < 0 || visited[IDX(nr, nc)]) continue;
            if (v[k] > bestv) { bestv = v[k]; best = k; }
        }
        if (best < 0) break;                                /* no brighter neighbour: stop */
        r += best / 3 - 1;
        c += best % 3 - 1;
        if (request(ch, resp, sizeof resp, "MOVE %d %d", r, c) || strncmp(resp, "OK", 2)) {
            fprintf(stderr, "[vehicle] move refused: %s\n", resp);
            return 1;
        }
        visited[IDX(r, c)] = 1;
        cur = bestv;
        total += cur;
        rr[n] = r; cc[n] = c; vv[n++] = cur;
        printf("[vehicle] move %d -> (%d,%d) I=%d\n", n - 1, r, c, cur);
    }
    printf("[vehicle] STOP at (%d,%d) I=%d: no unvisited neighbour is brighter (peak)\n", r, c, cur);
    print_path(rr, cc, vv, n, total);
    free(visited); free(rr); free(cc); free(vv);
    return 0;
}

/* DP: the vehicle only goes forward (row+1 each step) and may change lane by
   at most 1, so it can never come back. Find the drive from (sr,sc) to the last
   row with maximum total intensity:
       best[r][c] = I[r][c] + max(best[r-1][c-1], best[r-1][c], best[r-1][c+1])
   O(R*C) time. Then drive it; the server checks every move. */
static int drive_dp(Chan *ch, int sr, int sc)
{
    char resp[BUF];
    size_t N = (size_t)R * C;
    const long long NEG = LLONG_MIN / 4;
    int *map = malloc(sizeof(int) * N), *par = malloc(sizeof(int) * N);
    int *rr = malloc(sizeof(int) * R), *cc = malloc(sizeof(int) * R), *vv = malloc(sizeof(int) * R);
    long long *best = malloc(sizeof(long long) * N);
    int r, c, d, end = -1, n, cur;
    size_t i;

    if (!map || !par || !rr || !cc || !vv || !best) return 1;
    for (r = 0; r < R; r++) {                               /* 1. download the map, one row per message */
        char *p;
        if (request(ch, resp, sizeof resp, "ROW %d", r) || strncmp(resp, "ROW", 3)) {
            fprintf(stderr, "[vehicle] map download failed at row %d\n", r);
            return 1;
        }
        p = resp + 3;
        for (c = 0; c < C; c++) map[IDX(r, c)] = (int)strtol(p, &p, 10);
    }
    for (i = 0; i < N; i++) best[i] = NEG;                  /* 2. fill the DP table */
    best[IDX(sr, sc)] = map[IDX(sr, sc)];
    for (r = sr + 1; r < R; r++)
        for (c = 0; c < C; c++)
            for (d = -1; d <= 1; d++) {
                int p = c + d;
                if (p < 0 || p >= C || best[IDX(r - 1, p)] == NEG) continue;
                if (best[IDX(r - 1, p)] + map[IDX(r, c)] > best[IDX(r, c)]) {
                    best[IDX(r, c)] = best[IDX(r - 1, p)] + map[IDX(r, c)];
                    par[IDX(r, c)] = p;
                }
            }
    for (c = 0; c < C; c++)                                 /* 3. best cell in the last row */
        if (best[IDX(R - 1, c)] != NEG && (end < 0 || best[IDX(R - 1, c)] > best[IDX(R - 1, end)])) end = c;
    n = R - sr;                                             /* 4. walk back through the parents */
    for (r = R - 1, c = end; r >= sr; r--) {
        rr[r - sr] = r; cc[r - sr] = c; vv[r - sr] = map[IDX(r, c)];
        if (r > sr) c = par[IDX(r, c)];
    }
    printf("[vehicle] DP optimum = %lld, now driving it\n", best[IDX(R - 1, end)]);
    if (request(ch, resp, sizeof resp, "START %d %d", sr, sc) || sscanf(resp, "OK %d", &cur) != 1) return 1;
    for (i = 1; i < (size_t)n; i++)                         /* 5. drive it */
        if (request(ch, resp, sizeof resp, "MOVE %d %d", rr[i], cc[i]) || strncmp(resp, "OK", 2)) {
            fprintf(stderr, "[vehicle] move refused: %s\n", resp);
            return 1;
        }
    print_path(rr, cc, vv, n, best[IDX(R - 1, end)]);
    free(map); free(par); free(rr); free(cc); free(vv); free(best);
    return 0;
}

static int run_vehicle(Chan *ch, int sr, int sc, int dp)
{
    char resp[BUF];
    int rc;
    if (request(ch, resp, sizeof resp, "HELLO") || sscanf(resp, "MAP %d %d", &R, &C) != 2 || !ok_size(R, C)) {
        fprintf(stderr, "[vehicle] cannot reach the world server\n");
        return 1;
    }
    if (!INSIDE(sr, sc)) { fprintf(stderr, "[vehicle] start (%d,%d) is outside the %dx%d map\n", sr, sc, R, C); return 1; }
    printf("[vehicle] map %d x %d, start (%d,%d), strategy %s, link %s\n",
           R, C, sr, sc, dp ? "DP (forward only, max total)" : "GREEDY (move to max intensity)",
           ch->udp ? "UDP" : "TCP");
    rc = dp ? drive_dp(ch, sr, sc) : drive_greedy(ch, sr, sc);
    request(ch, resp, sizeof resp, "BYE");
    return rc;
}

/* ================================================================== main === */
static int proto(const char *s) { return !strcmp(s, "udp") ? 1 : !strcmp(s, "tcp") ? 0 : -1; }

static int usage(void)
{
    fprintf(stderr,
        "usage:\n"
        "  vehicle server <port> <tcp|udp> <rows> <cols> [seed]\n"
        "  vehicle server <port> <tcp|udp> file <grid.txt>\n"
        "  vehicle client <ip> <port> <tcp|udp> <row> <col> [greedy|dp]\n"
        "  vehicle demo   <tcp|udp> <rows> <cols> <row> <col> [greedy|dp] [seed]\n");
    return 2;
}

int main(int argc, char **argv)
{
    int rc = 2;
#ifdef _WIN32
    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w)) { fprintf(stderr, "WSAStartup failed\n"); return 1; }
#endif
    setvbuf(stdout, NULL, _IONBF, 0);

    if (argc >= 6 && !strcmp(argv[1], "server") && proto(argv[3]) >= 0) {
        if (!strcmp(argv[4], "file")) {
            if (load_world(argv[5])) { fprintf(stderr, "bad grid file %s\n", argv[5]); return 1; }
        } else {
            R = atoi(argv[4]); C = atoi(argv[5]);
            if (!ok_size(R, C) || alloc_world()) { fprintf(stderr, "bad size\n"); return 1; }
            build_world(argc >= 7 ? (unsigned)atoi(argv[6]) : 7u);
        }
        rc = run_server(atoi(argv[2]), proto(argv[3]));
    } else if (argc >= 7 && !strcmp(argv[1], "client") && proto(argv[4]) >= 0) {
        Chan ch;
        if (open_client(proto(argv[4]), argv[2], atoi(argv[3]), &ch) == INVALID_SOCKET) {
            fprintf(stderr, "cannot connect to %s:%s\n", argv[2], argv[3]);
            return 1;
        }
        rc = run_vehicle(&ch, atoi(argv[5]), atoi(argv[6]), argc >= 8 && !strcmp(argv[7], "dp"));
        CLOSESOCK(ch.s);
    } else if (argc >= 7 && !strcmp(argv[1], "demo") && proto(argv[2]) >= 0) {
        int udp = proto(argv[2]), port = 0;
        Chan srv, cli;
        SOCKET ls;
        R = atoi(argv[3]); C = atoi(argv[4]);
        if (!ok_size(R, C) || alloc_world()) { fprintf(stderr, "bad size\n"); return 1; }
        build_world(argc >= 9 ? (unsigned)atoi(argv[8]) : 7u);
        print_map(NULL);
        ls = open_server(udp, "127.0.0.1", 0, &port);       /* any free port */
        if (ls == INVALID_SOCKET || open_client(udp, "127.0.0.1", port, &cli) == INVALID_SOCKET) {
            fprintf(stderr, "loopback setup failed\n");
            return 1;
        }
        memset(&srv, 0, sizeof srv);
        srv.udp = udp;
        srv.s = udp ? ls : accept(ls, NULL, NULL);
        set_timeout(srv.s, 2000);
        g_inproc = &srv;
        rc = run_vehicle(&cli, atoi(argv[5]), atoi(argv[6]), argc >= 8 && !strcmp(argv[7], "dp"));
    } else {
        rc = usage();
    }
#ifdef _WIN32
    WSACleanup();
#endif
    return rc;
}
