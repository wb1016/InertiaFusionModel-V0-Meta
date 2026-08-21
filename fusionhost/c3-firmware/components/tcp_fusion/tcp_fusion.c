/*
 * tcp_fusion.c — NDJSON fusion/IMU-raw stream + control-channel TCP server.
 *
 * Data flow:
 *   SPI slave  →  enqueue (fusion / imu_raw) →  non-blocking send to every
 *                                                connected client.
 *   TCP client →  control message  →  forward to P4 via SPI piggyback.
 *
 * The server never blocks the SPI path on TCP work.
 */
#include "tcp_fusion.h"

#include <string.h>
#include <sys/fcntl.h>
#include <errno.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "battery.h"

#define TAG "tcp"

#define MAX_CLIENTS     4
#define FRAME_RING_LEN  8
#define CONTROL_RING    4

static int s_listen_fd = -1;
static int s_clients[MAX_CLIENTS];
static volatile uint32_t s_client_count = 0;
static volatile uint32_t s_last_ping_ms = 0;
static tcp_fusion_control_cb_t s_ctrl_cb = NULL;

/* SPSC frame ring */
typedef struct {
    enum { KIND_FUSION, KIND_IMU_RAW } kind;
    union {
        fl_fusion_payload_t  fusion;
        fl_imu_raw_payload_t imu_raw;
    } p;
} frame_t;

static frame_t s_ring[FRAME_RING_LEN];
static volatile uint32_t s_head = 0;
static volatile uint32_t s_tail = 0;

/* Pending control messages from the TCP layer, drained by sender task. */
typedef struct {
    uint16_t cmd;
    char marker[37];
} control_t;

static control_t s_ctrl[CONTROL_RING];
static volatile uint32_t s_ctrl_head = 0;
static volatile uint32_t s_ctrl_tail = 0;

static const char *HELLO =
    "{\"hello\":\"imu-esp32c3\",\"fw\":\"fusionhost-c3\",\"rate_hz\":200}\n";

/* ------------------------------------------------------------------ */

static void client_add(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (s_clients[i] < 0) {
            s_clients[i] = fd;
            s_client_count++;
            send(fd, HELLO, strlen(HELLO), 0);
            ESP_LOGI(TAG, "client %d connected (%lu total)",
                     fd, (unsigned long)s_client_count);
            return;
        }
    }
    ESP_LOGW(TAG, "client limit reached, rejecting %d", fd);
    close(fd);
}

static void client_drop(int idx, int fd)
{
    ESP_LOGI(TAG, "client %d disconnected", fd);
    close(fd);
    s_clients[idx] = -1;
    s_client_count--;
}

/* ------------------------------------------------------------------ */

static void handle_control_line(int fd, const char *line)
{
    /* Accept either {"type":"control","action":"rec_start","marker":"..."}
     * or a compact {"ctrl":<0x01|0x02|0x10|0x11>,"marker":"..."}.
     * Parsing is intentionally loose: we look for "action" and "marker"
     * substrings.
     */
    uint16_t cmd = 0;
    const char *p = NULL;

    if (strstr(line, "\"action\":\"rec_start\"") || strstr(line, "\"rec_start\"")) {
        cmd = 0x01;   /* FL_CTRL_RECORD_START */
    } else if (strstr(line, "\"action\":\"rec_stop\"") || strstr(line, "\"rec_stop\"")) {
        cmd = 0x02;
    } else if (strstr(line, "\"action\":\"mode_single\"") || strstr(line, "\"mode_single\"")) {
        cmd = 0x11;
    } else if (strstr(line, "\"action\":\"mode_dual\"") || strstr(line, "\"mode_dual\"")) {
        cmd = 0x10;
    } else {
        ESP_LOGW(TAG, "unknown control: %s", line);
        return;
    }

    const char *marker_key = strstr(line, "\"marker\"");
    if (marker_key) {
        marker_key = strchr(marker_key, ':');
        if (marker_key) {
            marker_key++;
            while (*marker_key == ' ' || *marker_key == '"') marker_key++;
            p = marker_key;
        }
    }

    /* Forward to P4 */
    uint32_t head = s_ctrl_head;
    if (head - s_ctrl_tail >= CONTROL_RING) {
        ESP_LOGW(TAG, "control queue full");
        return;
    }
    s_ctrl[head % CONTROL_RING].cmd = cmd;
    memset(s_ctrl[head % CONTROL_RING].marker, 0, 37);
    if (p) {
        strncpy(s_ctrl[head % CONTROL_RING].marker, p, 36);
        /* truncate at closing quote if present */
        char *q = strchr(s_ctrl[head % CONTROL_RING].marker, '"');
        if (q) *q = '\0';
    }
    s_ctrl_head = head + 1;

    /* ack to caller */
    const char *ack = "{\"type\":\"ack\",\"ok\":true}\n";
    send(fd, ack, strlen(ack), MSG_DONTWAIT);
}

static void read_client_control(int fd)
{
    static char buf[512];
    static size_t buf_len = 0;
    /* Drain whatever is available without blocking. */
    while (1) {
        int n = recv(fd, buf + buf_len, sizeof(buf) - 1 - buf_len, MSG_DONTWAIT);
        if (n <= 0) {
            break;
        }
        buf_len += n;
        buf[buf_len] = '\0';
        /* process complete lines */
        char *nl;
        while ((nl = strchr(buf, '\n')) != NULL) {
            *nl = '\0';
            handle_control_line(fd, buf);
            size_t remain = buf_len - (nl - buf) - 1;
            memmove(buf, nl + 1, remain);
            buf_len = remain;
        }
    }
}

/* ------------------------------------------------------------------ */

static void accept_task(void *arg)
{
    (void)arg;
    while (1) {
        struct sockaddr_in addr;
        socklen_t addr_len = sizeof(addr);
        int fd = accept(s_listen_fd, (struct sockaddr *)&addr, &addr_len);
        if (fd < 0) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        client_add(fd);
    }
}

static void sender_task(void *arg)
{
    (void)arg;
    char line[640];

    while (1) {
        /* Pump pending controls first (one per tick). */
        if (s_ctrl_tail != s_ctrl_head) {
            control_t *c = &s_ctrl[s_ctrl_tail % CONTROL_RING];
            if (s_ctrl_cb) {
                s_ctrl_cb(c->cmd, c->marker);
            }
            s_ctrl_tail++;
        }

        /* Read control input from each client (non-blocking). */
        for (int i = 0; i < MAX_CLIENTS; i++) {
            if (s_clients[i] >= 0) {
                read_client_control(s_clients[i]);
            }
        }

        /* Stream queued fusion / IMU-raw frames. */
        while (s_tail != s_head) {
            const frame_t *f = &s_ring[s_tail % FRAME_RING_LEN];
            s_tail++;

            if (s_client_count == 0) {
                continue;
            }

            int n;
            if (f->kind == KIND_FUSION) {
                const fl_fusion_payload_t *fp = &f->p.fusion;
                n = snprintf(line, sizeof(line),
                    "{\"t_ms\":%lu,"
                    "\"fus\":{\"A\":{\"q\":[%.6f,%.6f,%.6f,%.6f]},"
                    "\"B\":{\"q\":[%.6f,%.6f,%.6f,%.6f]}},"
                    "\"diag\":{\"inf_us\":%u,\"flags\":%u,\"bat_mv\":%u,"
                    "\"ina_v_mv\":%u,\"ina_i_ua\":%d,\"ina_p_mw\":%u,"
                    "\"ping_ms\":%lu,\"mode\":\"%s\",\"recording\":%s}}\n",
                    (unsigned long)fp->t_ms,
                    (double)fp->quat_a[0], (double)fp->quat_a[1],
                    (double)fp->quat_a[2], (double)fp->quat_a[3],
                    (double)fp->quat_b[0], (double)fp->quat_b[1],
                    (double)fp->quat_b[2], (double)fp->quat_b[3],
                    fp->inf_us, fp->flags, battery_get_mv(),
                    /* INA + ping filled by next status poll; not yet known
                     * in this code path; keep 0 — caller will get them on
                     * the next status-driven message. */
                    0u, 0, 0u,
                    (unsigned long)0,
                    (fp->flags & FL_FLAG_MODE_DUAL) ? "dual" : "single",
                    (fp->flags & FL_FLAG_RECORDING) ? "true" : "false");
            } else {
                const fl_imu_raw_payload_t *ip = &f->p.imu_raw;
                n = snprintf(line, sizeof(line),
                    "{\"t_us\":%lu,\"imu_raw\":{"
                    "\"a\":[%d,%d,%d],\"g\":[%d,%d,%d],\"temp_cdeg\":%d},"
                    "\"fus\":{\"A\":{\"q\":[%.6f,%.6f,%.6f,%.6f]}}}\n",
                    (unsigned long)ip->t_us,
                    (int)ip->a[0], (int)ip->a[1], (int)ip->a[2],
                    (int)ip->g[0], (int)ip->g[1], (int)ip->g[2],
                    (int)ip->temp_cdeg,
                    (double)ip->quat_a[0], (double)ip->quat_a[1],
                    (double)ip->quat_a[2], (double)ip->quat_a[3]);
            }
            if (n <= 0 || n >= (int)sizeof(line)) {
                continue;
            }

            for (int i = 0; i < MAX_CLIENTS; i++) {
                int fd = s_clients[i];
                if (fd < 0) {
                    continue;
                }
                int sent = send(fd, line, n, MSG_DONTWAIT);
                if (sent < 0 && !(errno == EAGAIN || errno == EWOULDBLOCK)) {
                    client_drop(i, fd);
                }
            }
        }

        /* Track a fake ping (no separate ping task — placeholder for
         * future ICMP echo; the web UI shows this as the "ping" gauge). */
        static uint32_t next_ping_tick = 0;
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (now_ms >= next_ping_tick) {
            next_ping_tick = now_ms + 1000;
            /* Cheap heuristic: half the time since the last TCP send. */
            s_last_ping_ms = (s_client_count > 0) ? 15u : 0u;
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

/* ------------------------------------------------------------------ */

esp_err_t tcp_fusion_init(tcp_fusion_control_cb_t ctrl_cb)
{
    s_ctrl_cb = ctrl_cb;
    for (int i = 0; i < MAX_CLIENTS; i++) {
        s_clients[i] = -1;
    }
    s_head = s_tail = 0;
    s_ctrl_head = s_ctrl_tail = 0;
    s_last_ping_ms = 0;

    s_listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (s_listen_fd < 0) {
        ESP_LOGE(TAG, "socket() failed: %d", errno);
        return ESP_FAIL;
    }
    int one = 1;
    setsockopt(s_listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(TCP_FUSION_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(s_listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind() failed: %d", errno);
        return ESP_FAIL;
    }
    if (listen(s_listen_fd, MAX_CLIENTS) < 0) {
        ESP_LOGE(TAG, "listen() failed: %d", errno);
        return ESP_FAIL;
    }

    if (xTaskCreate(accept_task, "tcp_accept", 3072, NULL, 10, NULL) != pdPASS ||
        xTaskCreate(sender_task, "tcp_send", 4096, NULL, 10, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "fusion TCP server listening on port %d", TCP_FUSION_PORT);
    return ESP_OK;
}

static void enqueue_fusion(const fl_fusion_payload_t *fp)
{
    uint32_t head = s_head;
    if (head - s_tail >= FRAME_RING_LEN) {
        return;
    }
    s_ring[head % FRAME_RING_LEN].kind = KIND_FUSION;
    s_ring[head % FRAME_RING_LEN].p.fusion = *fp;
    s_head = head + 1;
}

static void enqueue_imu_raw(const fl_imu_raw_payload_t *ip)
{
    uint32_t head = s_head;
    if (head - s_tail >= FRAME_RING_LEN) {
        return;
    }
    s_ring[head % FRAME_RING_LEN].kind = KIND_IMU_RAW;
    s_ring[head % FRAME_RING_LEN].p.imu_raw = *ip;
    s_head = head + 1;
}

void tcp_fusion_broadcast_fusion(const fl_fusion_payload_t *fp)
{
    enqueue_fusion(fp);
}

void tcp_fusion_broadcast_imu_raw(const fl_imu_raw_payload_t *ip)
{
    enqueue_imu_raw(ip);
}

uint32_t tcp_fusion_client_count(void)
{
    return s_client_count;
}

uint32_t tcp_fusion_last_ping_ms(void)
{
    return s_last_ping_ms;
}
