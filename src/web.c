#include "web.h"
#include "remap.h"
#include "ui_text.h"
#include "ps5_vpad.h"
#include "usb_hotplug.h"
#include "bt_adapter.h"
#include "shellui_inject.h"
#include "version.h"
#include "log.h"
#include "rest.h"
#include "bt_adapter.h"
#include "util.h"
#include "capture.h"
#include "update.h"
#include "haptics.h"
#include "pad_rumble.h"
#include "web_index.h"  /* generated from web/index.html by tools/embed_web.py */
#include "web_start.h"  /* generated from web/start.html */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/time.h>
#include <time.h>

#define SUPPORT_FILE      "/data/anypad/support.txt"
#define SUPPORT_CLOSED_S  (7 * 86400LL)
#define SUPPORT_OPENED_S  (30 * 86400LL)

static pthread_mutex_t g_sup_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_sup_loaded = 0;
static long long g_sup_after = 0;

static void support_load_locked(void)
{
    if (g_sup_loaded) return;
    g_sup_loaded = 1;
    FILE *f = fopen(SUPPORT_FILE, "r");
    if (!f) return;
    long long v = 0;
    if (fscanf(f, "%lld", &v) == 1 && v > 0) g_sup_after = v;
    fclose(f);
}

static int support_due(void)
{
    long long now = (long long)time(NULL);
    pthread_mutex_lock(&g_sup_lock);
    support_load_locked();
    int due = now >= g_sup_after;
    pthread_mutex_unlock(&g_sup_lock);
    return due;
}

static void support_answered(int opened)
{
    long long now = (long long)time(NULL);
    pthread_mutex_lock(&g_sup_lock);
    support_load_locked();
    g_sup_after = now + (opened ? SUPPORT_OPENED_S : SUPPORT_CLOSED_S);
    char tmp[sizeof(SUPPORT_FILE) + 4];
    snprintf(tmp, sizeof(tmp), "%s.tmp", SUPPORT_FILE);
    FILE *f = fopen(tmp, "w");
    if (f) {
        fprintf(f, "%lld\n", g_sup_after);
        if (fclose(f) == 0) rename(tmp, SUPPORT_FILE);
        else unlink(tmp);
    }
    pthread_mutex_unlock(&g_sup_lock);
    log_line("web: support balloon %s, back in %d days", opened ? "opened" : "closed", opened ? 30 : 7);
}

static int g_server_fd = -1;
static pthread_t g_server_thread;
static volatile int g_server_running = 0;

static void *web_server_worker(void *arg);

static long g_started_at = 0;

/* Copies s into a JSON string body, escaping quotes, backslashes and control chars */
static void json_escape(char *out, size_t cap, const char *s)
{
    size_t o = 0;
    for (; s && *s && o + 7 < cap; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = (char)c; }
        else if (c < 0x20) o += (size_t)snprintf(out + o, cap - o, "\\u%04x", c);
        else out[o++] = (char)c;
    }
    out[o] = '\0';
}

/* write() may send only part of a large body (the page is tens of KB) */
static void write_all(int fd, const void *buf, size_t len)
{
    const char *p = (const char *)buf;
    while (len > 0) {
        ssize_t w = write(fd, p, len);
        if (w <= 0) return;
        p += w;
        len -= (size_t)w;
    }
}

#ifndef SO_REUSEPORT
#define SO_REUSEPORT 0x0200
#endif

static int g_port;

/* Opens the listening socket on g_port; returns it, or -1 */
static int open_listener(int quiet)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#ifdef SO_REUSEPORT
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
#endif

    struct sockaddr_in sin;
    memset(&sin, 0, sizeof(sin));
    sin.sin_family = AF_INET;
    sin.sin_port = htons((uint16_t)g_port);
    sin.sin_addr.s_addr = INADDR_ANY;

    int bound = 0;
    int max_tries = quiet ? 1 : 4;
    for (int retry = 0; retry < max_tries; retry++) {
        if (bind(fd, (struct sockaddr *)&sin, sizeof(sin)) == 0) {
            bound = 1;
            break;
        }
        if (retry == 0 && !quiet) {
            log_line("web: port %d busy, waiting for release...", g_port);
        }
        if (retry + 1 < max_tries) usleep(250000); /* 250ms */
    }

    if (!bound || listen(fd, 8) != 0) {
        if (!quiet) log_line("web: cannot listen on port %d (%s)", g_port, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

/* Rest mode closes the payload's sockets. Without this the server thread spun on a dead socket
 * and the dashboard stayed refused after the console woke up (PS5, 27 Oct). */
static void reopen_listener(const char *why)
{
    log_line("web: listening socket lost (%s: %s), reopening", why, strerror(errno));
    /* The console closes the sockets as it goes to rest: drop the Bluetooth pads now, as it
     * does with its own. The radio link is all this touches; the virtual pads wait for the wake. */
    rest_signal("network sockets closed");
    bt_adapter_drop_pads();
    close(g_server_fd);
    g_server_fd = -1;
    while (g_server_running) {
        sleep_ms(1000);
        g_server_fd = open_listener(1);
        if (g_server_fd >= 0) {
            log_line("web: dashboard listening again on port %d", g_port);
            return;
        }
    }
}

int web_bound_port(void)
{
    return g_server_running ? g_port : 0;
}

int web_init(int port)
{
    /* Try preferred port first; if occupied by another PS5 payload, scan +1..+8 */
    for (int delta = 0; delta <= 8; delta++) {
        g_port = port + delta;
        g_server_fd = open_listener(delta > 0);
        if (g_server_fd >= 0) break;
    }
    if (g_server_fd < 0) return 0;

    g_started_at = now_ms();
    g_server_running = 1;
    if (pthread_create(&g_server_thread, NULL, web_server_worker, NULL) != 0) {
        log_line("web: failed to start server thread");
        g_server_running = 0;
        close(g_server_fd);
        g_server_fd = -1;
        return 0;
    }

    log_line("web: Dashboard server listening at http://0.0.0.0:%d/", g_port);
    return g_port;
}

/* One value of a query string, with its %XX decoded. Stops at the end of the value or of out. */
static void query_decode(const char *in, char *out, size_t n)
{
    size_t len = 0;
    while (*in && *in != ' ' && *in != '&' && *in != '\r' && *in != '\n' && len + 1 < n) {
        unsigned hex;
        if (*in == '%' && sscanf(in + 1, "%2x", &hex) == 1) {
            out[len++] = (char)hex;
            in += 3;
        } else {
            out[len++] = *in++;
        }
    }
    out[len] = 0;
}

/* The number after `key` on the request line, or def */
static int query_int(const char *req, const char *key, int def)
{
    const char *p = strstr(req, key);
    const char *eol = strstr(req, "\r\n");
    if (!p || (eol && p > eol)) return def;
    return atoi(p + strlen(key));
}

static void reply_json(int cfd, const char *body)
{
    char res[256];
    int n = snprintf(res, sizeof(res),
        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\n"
        "Content-Length: %zu\r\nConnection: close\r\n\r\n%s", strlen(body), body);
    write(cfd, res, (size_t)n);
}

/* True when the request line asks for exactly `route` ("GET /start"), with or without a query */
static int req_is(const char *req, const char *route)
{
    size_t n = strlen(route);
    return strncmp(req, route, n) == 0 && (req[n] == ' ' || req[n] == '?');
}

/* Answers that the browser may keep: the icon's start page and its AppCache manifest. A no-store
 * answer can stop WebKit caching them. */
static void reply_cacheable(int cfd, const char *type, const void *body, size_t len)
{
    char hdr[256];
    int n = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n", type, len);
    write(cfd, hdr, (size_t)n);
    write_all(cfd, body, len);
}

/* The start page's manifest. Its comment changes with the page and the version, so WebKit
 * refreshes its copy. */
static void reply_manifest(int cfd)
{
    uint32_t h = 2166136261u;   /* FNV-1a */
    for (size_t i = 0; i < HTML_START_LEN; i++) h = (h ^ (uint8_t)HTML_START[i]) * 16777619u;
    char m[200];
    int n = snprintf(m, sizeof(m), "CACHE MANIFEST\n# OmniPad CE %s build %d start page %08x\n\nCACHE:\n/start\n\nNETWORK:\n*\n",
                     ANYPAD_VERSION, ANYPAD_BUILD, (unsigned)h);
    reply_cacheable(cfd, "text/cache-manifest", m, (size_t)n);
}

/* What the start page asks to learn that OmniPad is running, readable from any origin */
static void reply_ping(int cfd, const char *type, const void *body, size_t len)
{
    char hdr[256];
    int n = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nCache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\n"
        "Content-Length: %zu\r\nConnection: close\r\n\r\n", type, len);
    write(cfd, hdr, (size_t)n);
    write_all(cfd, body, len);
}

static void handle_client(int cfd)
{
    /* Bound how long one slow client can hold the server thread */
    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 100000; /* 100 ms */
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct pollfd pfd;
    pfd.fd = cfd;
    pfd.events = POLLIN;
    int pr = poll(&pfd, 1, 100);
    if (pr <= 0) { close(cfd); return; }

    char req[2048];
    ssize_t n = read(cfd, req, sizeof(req) - 1);
    if (n <= 0) { close(cfd); return; }
    req[n] = '\0';

    char res[4096];
    int res_len = 0;

    if (strncmp(req, "OPTIONS", 7) == 0) {
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 204 No Content\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
            "Access-Control-Allow-Headers: Content-Type\r\n"
            "Content-Length: 0\r\n"
            "Connection: close\r\n\r\n");
        write(cfd, res, (size_t)res_len);
        close(cfd);
        return;
    }

    if (req_is(req, "GET /start")) {
        reply_cacheable(cfd, "text/html; charset=UTF-8", HTML_START, HTML_START_LEN);
    }
    else if (req_is(req, "GET /omnipad.appcache")) {
        reply_manifest(cfd);
    }
    else if (req_is(req, "GET /ping")) {
        reply_ping(cfd, "text/plain", "omnipad-ok", 10);
    }
    else if (req_is(req, "GET /ping.gif")) {
        static const unsigned char gif[] = {
            0x47, 0x49, 0x46, 0x38, 0x39, 0x61, 0x01, 0x00, 0x01, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
            0xff, 0xff, 0xff, 0x21, 0xf9, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 0x00,
            0x01, 0x00, 0x01, 0x00, 0x00, 0x02, 0x02, 0x44, 0x01, 0x00, 0x3b };
        reply_ping(cfd, "image/gif", gif, sizeof(gif));
    }
    else if (strncmp(req, "GET /api/state", 14) == 0) {
        /* Live view for the dashboard, polled ~30 times per second: what each controller
         * is sending right now, plus counters the page turns into rates. */
        long now = now_ms();
        char json[6144];
        int jlen = snprintf(json, sizeof(json),
            "{\"version\":\"%s\",\"build\":%d,\"lang\":\"%s\",\"uptime_ms\":%ld,\"now_ms\":%ld,\"slots\":[",
            ANYPAD_VERSION, ANYPAD_BUILD, ui_lang_code(), now - g_started_at, now);

        for (int i = 0; i < MAX_SLOTS; i++) {
            vpad_slot_info_t info;
            vpad_get_slot_info(i, &info);
            const pad_state_t *in = &info.last_input;
            uint16_t vid = in->vid, pid = in->pid;
            if (!vid && !pid) usb_hotplug_slot_ids(i, &vid, &pid);  /* before the first report */
            char name[96];
            json_escape(name, sizeof(name), info.name);
            jlen += snprintf(json + jlen, sizeof(json) - (size_t)jlen,
                "%s{\"status\":%d,\"name\":\"%s\",\"conn\":%d,\"vid\":%u,\"pid\":%u,\"user_id\":%d,"
                "\"battery\":%d,\"charging\":%d,\"battery_known\":%d,\"injected\":%u,\"inputs\":%u,\"input_age_ms\":%ld,"
                "\"connected_ms\":%ld,\"idle_release_ms\":%ld,"
                "\"buttons\":%u,\"raw_buttons\":%u,\"raw_seen\":%u,\"lx\":%d,\"ly\":%d,\"rx\":%d,\"ry\":%d,\"l2\":%d,\"r2\":%d,"
                "\"raw_lx\":%d,\"raw_ly\":%d,\"raw_rx\":%d,\"raw_ry\":%d,\"swipe_dir\":%d}",
                i > 0 ? "," : "",
                info.status, name, info.conn_type, vid, pid, info.user_id,
                info.battery_level, info.battery_charging, info.battery_known,
                (unsigned)info.packets_injected, (unsigned)info.inputs_received,
                info.last_input_time ? now - info.last_input_time : -1L,
                info.connected_time ? now - info.connected_time : -1L,
                usb_hotplug_idle_release_ms(i),
                (unsigned)in->buttons, (unsigned)info.last_raw_buttons, (unsigned)vpad_take_raw_seen(i), in->lx, in->ly, in->rx, in->ry, in->l2, in->r2,
                info.last_raw_sticks[0], info.last_raw_sticks[1], info.last_raw_sticks[2], info.last_raw_sticks[3],
                (int)info.swipe_dir);
        }
        jlen += snprintf(json + jlen, sizeof(json) - (size_t)jlen, "],\"bt\":");
        if (jlen < (int)sizeof(json)) jlen += bt_adapter_status_json(json + jlen, (int)sizeof(json) - jlen);
        if (jlen < (int)sizeof(json)) jlen += snprintf(json + jlen, sizeof(json) - (size_t)jlen, ",");
        if (jlen < (int)sizeof(json)) jlen += upd_json(json + jlen, sizeof(json) - (size_t)jlen);
        if (jlen < (int)sizeof(json)) jlen += snprintf(json + jlen, sizeof(json) - (size_t)jlen, ",\"support\":%s}", support_due() ? "true" : "false");
        if (jlen >= (int)sizeof(json)) jlen = (int)sizeof(json) - 1;

        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: application/json\r\n"
            "Cache-Control: no-store\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Content-Length: %d\r\n"
            "Connection: close\r\n\r\n", jlen);
        write(cfd, res, (size_t)res_len);
        write_all(cfd, json, (size_t)jlen);
    }
    else if (strncmp(req, "GET /api/status", 15) == 0) {
        char json[2048];
        int jlen = snprintf(json, sizeof(json),
            "{\"version\":\"%s\",\"build\":%d,\"slots\":[",
            ANYPAD_VERSION, ANYPAD_BUILD);

        for (int i = 0; i < MAX_SLOTS; i++) {
            vpad_slot_info_t info;
            vpad_get_slot_info(i, &info);
            jlen += snprintf(json + jlen, sizeof(json) - (size_t)jlen,
                "%s{\"status\":%d,\"name\":\"%s\",\"conn\":%d,\"handle\":%d,\"alt_handle\":%d,\"user_id\":%u,\"battery\":%d,\"charging\":%d,\"injected\":%u}",
                i > 0 ? "," : "",
                info.status, info.name, info.conn_type, info.handle, info.alt_handle,
                (unsigned)info.user_id, info.battery_level, info.battery_charging,
                (unsigned)info.packets_injected);
        }
        snprintf(json + jlen, sizeof(json) - (size_t)jlen, "]}");

        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: application/json\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Content-Length: %zu\r\n"
            "Connection: close\r\n\r\n%s",
            strlen(json), json);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/pair", 14) == 0) {
        /* Bluetooth pairing window on our own adapter; seconds=0 closes it */
        char *p = strstr(req, "seconds=");
        int seconds = p ? atoi(p + 8) : 90;
        const char *ok = bt_adapter_pair(seconds) ? "{\"status\":\"ok\"}" : "{\"status\":\"no_adapter\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "GET /api/remap", 14) == 0) {
        char json[6144];
        int jlen = remap_json(json, sizeof(json));
        if (jlen >= (int)sizeof(json)) jlen = (int)sizeof(json) - 1;
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nCache-Control: no-store\r\nContent-Length: %d\r\nConnection: close\r\n\r\n",
            jlen);
        write(cfd, res, (size_t)res_len);
        write(cfd, json, (size_t)jlen);
    }
    else if (strncmp(req, "POST /api/remap", 15) == 0) {
        char *v = strstr(req, "vid="), *p = strstr(req, "pid="), *r = strstr(req, "rules=");
        long vid = v ? strtol(v + 4, NULL, 10) : 0, pid = p ? strtol(p + 4, NULL, 10) : 0;
        char rules[384];
        query_decode(r ? r + 6 : "", rules, sizeof(rules));
        int ok = r && vid > 0 && vid <= 0xFFFF && pid >= 0 && pid <= 0xFFFF &&
                 remap_set((uint16_t)vid, (uint16_t)pid, rules);
        const char *body = ok ? "{\"status\":\"ok\"}" : "{\"status\":\"bad_rules\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 %s\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            ok ? "200 OK" : "400 Bad Request", strlen(body), body);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/support", 17) == 0) {
        char *p = strstr(req, "opened=");
        int opened = p && atoi(p + 7) != 0;
        support_answered(opened);
        const char *ok = "{\"status\":\"ok\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else if (req_is(req, "POST /api/update")) {
        /* Refused with "busy" while a controller is connected; the page says why */
        char err[192] = "", esc[400], body[480];
        int ok = upd_start(err, sizeof(err));
        json_escape(esc, sizeof(esc), err);
        if (ok) snprintf(body, sizeof(body), "{\"status\":\"ok\"}");
        else snprintf(body, sizeof(body), "{\"status\":\"refused\",\"error\":\"%s\"}", esc);
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 %s\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            ok ? "200 OK" : "409 Conflict", strlen(body), body);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/bt_forget", 19) == 0) {
        const char *ok = bt_adapter_forget_all() ? "{\"status\":\"ok\"}" : "{\"status\":\"no_adapter\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/press_ps", 18) == 0) {
        char *p = strstr(req, "slot=");
        int slot = p ? atoi(p + 5) : 0;
        if (slot < 0) {
            for (int i = 0; i < MAX_SLOTS; i++) {
                if (vpad_is_live(i)) {
                    vpad_press_ps_button(i);
                }
            }
        } else if (slot >= 0 && slot < MAX_SLOTS) {
            vpad_press_ps_button(slot);
        }
        const char *ok = "{\"status\":\"ps_pressed\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/disconnect", 20) == 0) {
        char *p = strstr(req, "slot=");
        int slot = p ? atoi(p + 5) : 0;
        if (slot < 0) {
            for (int i = 0; i < MAX_SLOTS; i++) vpad_remove(i);
        } else {
            vpad_remove(slot);
        }
        const char *ok = "{\"status\":\"disconnected\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/rebind", 16) == 0) {
        char *p = strstr(req, "slot=");
        int slot = p ? atoi(p + 5) : 0;
        char *pu = strstr(req, "user=");
        int32_t user = pu ? (int32_t)strtol(pu + 5, NULL, 0) : -1;
        vpad_rebind_user(slot, user);
        const char *ok = "{\"status\":\"rebound\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else if (strncmp(req, "POST /api/exit", 14) == 0) {
        const char *ok = "{\"status\":\"shutting_down\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
        close(cfd);
        int sfd = open("/data/anypad/stop", O_WRONLY | O_CREAT | O_TRUNC, 0666);
        if (sfd >= 0) close(sfd);
        return;
    }
    /* Recordings for tools/record_pads.py: no control on the page */
    else if (strncmp(req, "GET /api/haptics", 16) == 0) {
        haptics_diag_t hd;
        haptics_get_diag(&hd);
        pad_rumble_t r0;
        usb_hotplug_get_rumble(0, &r0);
        vpad_feedback_t fb0;
        memset(&fb0, 0, sizeof(fb0));
        vpad_get_feedback(0, &fb0);
        char esc_msg[256];
        json_escape(esc_msg, sizeof(esc_msg), hd.status_msg);
        char hjson[1024];
        snprintf(hjson, sizeof(hjson),
            "{\"enabled\":%s,\"found\":%s,\"pid\":%d,\"region_size\":%llu,\"sig_off\":%u,\"live_off\":%u,"
            "\"slot_a\":%u,\"slot_b\":%u,\"grains\":%u,\"rms_low_milli\":%u,\"rms_high_milli\":%u,"
            "\"hap_large\":%u,\"hap_small\":%u,\"classic_large\":%u,\"classic_small\":%u,"
            "\"pwm_large\":%u,\"pwm_small\":%u,\"rumble_pads\":%d,"
            "\"gain_pct\":%d,\"gate_milli\":%d,\"sustain_pct\":%d,\"trigger_pct\":%d,"
            "\"agc_low_pct\":%d,\"agc_high_pct\":%d,\"status\":\"%s\"}",
            hd.enabled ? "true" : "false", hd.found ? "true" : "false", hd.pid,
            (unsigned long long)hd.region_size, (unsigned)hd.sig_off, (unsigned)hd.live_off,
            (unsigned)hd.active_slot_a, (unsigned)hd.active_slot_b, (unsigned)hd.grains_processed,
            (unsigned)hd.rms_low_milli, (unsigned)hd.rms_high_milli,
            (unsigned)hd.hap_large, (unsigned)hd.hap_small,
            (unsigned)fb0.large, (unsigned)fb0.small,
            (unsigned)r0.large_pwm, (unsigned)r0.small_pwm,
            usb_hotplug_rumble_pads() + bt_adapter_rumble_pads(),
            hd.gain_pct, hd.gate_milli, hd.sustain_pct, hd.trigger_pct,
            hd.agc_low_pct, hd.agc_high_pct, esc_msg);
        int hlen = (int)strlen(hjson);
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n"
            "Access-Control-Allow-Origin: *\r\nContent-Length: %d\r\nConnection: close\r\n\r\n", hlen);
        write(cfd, res, (size_t)res_len);
        write_all(cfd, hjson, (size_t)hlen);
    }
    else if (strncmp(req, "POST /api/haptics", 17) == 0) {
        int en = query_int(req, "enabled=", -1);
        int gain = query_int(req, "gain_pct=", -1);
        int gate = query_int(req, "gate_milli=", -1);
        int sust = query_int(req, "sustain_pct=", -1);
        int trig = query_int(req, "trigger_pct=", -1);
        if (en >= 0) haptics_set_enabled(en);
        haptics_set_tuning(gain, gate, sust, trig);
        haptics_save_cfg();
        reply_json(cfd, "{\"status\":\"saved\"}");
    }
    else if (strncmp(req, "POST /api/rumble_test", 21) == 0) {
        int slot = query_int(req, "slot=", 0);
        int lg = query_int(req, "large=", 180);
        int sm = query_int(req, "small=", 140);
        int ms = query_int(req, "ms=", 400);
        if (lg < 0) lg = 0; if (lg > 255) lg = 255;
        if (sm < 0) sm = 0; if (sm > 255) sm = 255;
        int ok = usb_hotplug_test_rumble(slot, (uint8_t)lg, (uint8_t)sm, ms);
        reply_json(cfd, ok ? "{\"status\":\"rumbling\"}" : "{\"status\":\"no_rumble_pad\"}");
    }
    else if (strncmp(req, "POST /api/capture_start", 23) == 0) {
        int slot = query_int(req, "slot=", -1);
        int ok = slot >= 0 && slot < MAX_SLOTS && capture_start(slot, query_int(req, "seconds=", 120));
        reply_json(cfd, ok ? "{\"status\":\"recording\"}" : "{\"status\":\"failed\"}");
    }
    else if (strncmp(req, "POST /api/capture_stop", 22) == 0) {
        capture_stop();
        reply_json(cfd, "{\"status\":\"stopped\"}");
    }
    else if (strncmp(req, "POST /api/capture_mark", 22) == 0) {
        char label[64] = { 0 };
        const char *p = strstr(req, "label=");
        const char *eol = strstr(req, "\r\n");
        if (p && (!eol || p < eol)) {
            int i = 0;
            for (p += 6; *p && *p != ' ' && *p != '&' && *p != '\r' && i < (int)sizeof(label) - 1; p++) label[i++] = *p;
        }
        capture_mark(label);
        reply_json(cfd, "{\"status\":\"marked\"}");
    }
    else if (strncmp(req, "GET /api/capture", 16) == 0) {
        static char capbuf[32768];  /* only the server thread uses it */
        int next = 0, total = 0, state = 0;
        int blen = capture_read(query_int(req, "since=", 0), capbuf, (int)sizeof(capbuf), &next, &total, &state);
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/plain; charset=utf-8\r\n"
            "Cache-Control: no-store\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Access-Control-Expose-Headers: X-Capture-Next, X-Capture-Total, X-Capture-State\r\n"
            "X-Capture-Next: %d\r\nX-Capture-Total: %d\r\nX-Capture-State: %d\r\n"
            "Content-Length: %d\r\n"
            "Connection: close\r\n\r\n", next, total, state, blen);
        write(cfd, res, (size_t)res_len);
        if (blen > 0) write_all(cfd, capbuf, (size_t)blen);
    }
    else if (strncmp(req, "GET /api/log", 12) == 0) {
        int lfd = open("/data/anypad/anypad.log", O_RDONLY);
        if (lfd < 0) lfd = open("anypad.log", O_RDONLY);
        if (lfd >= 0) {
            off_t sz = lseek(lfd, 0, SEEK_END);
            off_t start = 0;
            if (sz > 32768) start = sz - 32768;
            /* ?since=<offset> returns only what was appended after that byte, so the
             * dashboard can tail the log; X-Log-Offset is where the next call starts. */
            char *ps = strstr(req, "since=");
            char *eol = strstr(req, "\r\n");
            if (ps && (!eol || ps < eol)) {
                off_t since = (off_t)strtoll(ps + 6, NULL, 10);
                if (since >= 0 && since <= sz) start = since;
            }
            lseek(lfd, start, SEEK_SET);
            static char logbuf[32768];  /* only the server thread uses it */
            ssize_t rb = read(lfd, logbuf, sizeof(logbuf));
            close(lfd);
            if (rb < 0) rb = 0;
            res_len = snprintf(res, sizeof(res),
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: text/plain; charset=utf-8\r\n"
                "Cache-Control: no-store\r\n"
                "Access-Control-Allow-Origin: *\r\n"
                "Access-Control-Expose-Headers: X-Log-Offset\r\n"
                "X-Log-Offset: %lld\r\n"
                "Content-Length: %zd\r\n"
                "Connection: close\r\n\r\n", (long long)(start + rb), rb);
            write(cfd, res, (size_t)res_len);
            if (rb > 0) write_all(cfd, logbuf, (size_t)rb);
        } else {
            const char *err = "Log file not found";
            res_len = snprintf(res, sizeof(res),
                "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
                strlen(err), err);
            write(cfd, res, (size_t)res_len);
        }
    }
    else if (strncmp(req, "POST /api/send_btn", 18) == 0) {
        char *p_slot = strstr(req, "slot=");
        int slot = p_slot ? atoi(p_slot + 5) : 0;
        char *p_code = strstr(req, "code=");
        char *p_btn = strstr(req, "btn=");
        uint32_t btn_mask = PAD_BTN_CROSS;
        if (p_code) {
            int c = atoi(p_code + 5);
            switch (c) {
            case 1: btn_mask = PAD_BTN_CROSS; break;
            case 2: btn_mask = PAD_BTN_CIRCLE; break;
            case 3: btn_mask = PAD_DPAD_UP; break;
            case 4: btn_mask = PAD_DPAD_DOWN; break;
            case 5: btn_mask = PAD_DPAD_LEFT; break;
            case 6: btn_mask = PAD_DPAD_RIGHT; break;
            case 7: btn_mask = PAD_BTN_PS; break;
            case 8: btn_mask = PAD_BTN_SQUARE; break;
            case 9: btn_mask = PAD_BTN_TRIANGLE; break;
            case 10: btn_mask = PAD_BTN_OPTIONS; break;
            case 11: btn_mask = PAD_BTN_SHARE; break;
            case 12: btn_mask = PAD_BTN_L1; break;
            case 13: btn_mask = PAD_BTN_R1; break;
            default: btn_mask = PAD_BTN_CROSS; break;
            }
        } else if (p_btn) {
            if (strncmp(p_btn + 4, "dpad_up", 7) == 0) btn_mask = PAD_DPAD_UP;
            else if (strncmp(p_btn + 4, "dpad_down", 9) == 0) btn_mask = PAD_DPAD_DOWN;
            else if (strncmp(p_btn + 4, "dpad_left", 9) == 0) btn_mask = PAD_DPAD_LEFT;
            else if (strncmp(p_btn + 4, "dpad_right", 10) == 0) btn_mask = PAD_DPAD_RIGHT;
            else if (strncmp(p_btn + 4, "circle", 6) == 0) btn_mask = PAD_BTN_CIRCLE;
            else if (strncmp(p_btn + 4, "cross", 5) == 0) btn_mask = PAD_BTN_CROSS;
            else if (strncmp(p_btn + 4, "square", 6) == 0) btn_mask = PAD_BTN_SQUARE;
            else if (strncmp(p_btn + 4, "triangle", 8) == 0) btn_mask = PAD_BTN_TRIANGLE;
            else if (strncmp(p_btn + 4, "options", 7) == 0) btn_mask = PAD_BTN_OPTIONS;
            else if (strncmp(p_btn + 4, "share", 5) == 0) btn_mask = PAD_BTN_SHARE;
            else if (strncmp(p_btn + 4, "ps", 2) == 0) btn_mask = PAD_BTN_PS;
        }

        /* If PS button is requested, also synthesize inside SceShellUI */
        if (slot < 0) {
            for (int i = 0; i < MAX_SLOTS; i++) {
                if (vpad_is_live(i)) {
                    pad_state_t st;
                    pad_state_neutral(&st);
                    st.buttons = btn_mask;
                    vpad_update(i, &st);
                }
            }
            usleep(150000);
            for (int i = 0; i < MAX_SLOTS; i++) {
                if (vpad_is_live(i)) {
                    pad_state_t st;
                    pad_state_neutral(&st);
                    vpad_update(i, &st);
                }
            }
        } else if (slot >= 0 && slot < MAX_SLOTS && vpad_is_live(slot)) {
            pad_state_t st;
            pad_state_neutral(&st);
            st.buttons = btn_mask;
            vpad_update(slot, &st);
            usleep(150000);
            pad_state_neutral(&st);
            vpad_update(slot, &st);
        }
        const char *ok = "{\"status\":\"button_sent\"}";
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s",
            strlen(ok), ok);
        write(cfd, res, (size_t)res_len);
    }
    else {
        /* Serve Web Dashboard HTML */
        size_t hlen = HTML_INDEX_LEN;
        res_len = snprintf(res, sizeof(res),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=UTF-8\r\n"
            "Cache-Control: no-cache, no-store, must-revalidate\r\n"
            "Pragma: no-cache\r\n"
            "Expires: 0\r\n"
            "Content-Length: %zu\r\n"
            "Connection: close\r\n\r\n", hlen);
        write(cfd, res, (size_t)res_len);
        write_all(cfd, HTML_INDEX, hlen);
    }
    close(cfd);
}

/* Requests are served on their own thread so a slow client (or the 100-150ms waits in the
 * PS/button endpoints) never delays the 250Hz injection loop in main(). */
static void *web_server_worker(void *arg)
{
    (void)arg;
    while (g_server_running) {
        struct pollfd pfd;
        pfd.fd = g_server_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int r = poll(&pfd, 1, 200);
        if (r == 0 || (r < 0 && errno == EINTR)) continue;
        if (r < 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            reopen_listener("poll");
            continue;
        }

        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);
        int cfd = accept(g_server_fd, (struct sockaddr *)&client_addr, &addr_len);
        if (cfd >= 0) handle_client(cfd);
        else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR && errno != ECONNABORTED)
            reopen_listener("accept");
    }
    return NULL;
}

void web_cleanup(void)
{
    if (g_server_running) {
        g_server_running = 0;
        pthread_join(g_server_thread, NULL);
    }
    if (g_server_fd >= 0) {
        close(g_server_fd);
        g_server_fd = -1;
    }
}
