#include "api_server.h"
#include "aircraft.h"
#include <winsock2.h>
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

/* ---------------------------------------------------------------
   Katman 7 – HTTP JSON API Sunucusu
   Winsock2 minimal HTTP/1.0, port 8080
   Bağımlılık yok; JSON manuel sprintf ile oluşturulur.
   --------------------------------------------------------------- */

static volatile long s_msg_count  = 0;
static volatile long s_crc_errors = 0;

void api_stats_inc_messages(void) { InterlockedIncrement(&s_msg_count); }
void api_stats_inc_crc_errors(void) { InterlockedIncrement(&s_crc_errors); }

static int s_port = 8080;
static HANDLE s_thread = NULL;
static volatile int s_running = 0;
static SOCKET s_listen_sock = INVALID_SOCKET;

/* ---------------------------------------------------------------
   JSON yardımcıları
   --------------------------------------------------------------- */

/* Tek bir Aircraft'ı JSON nesnesine çevirir; buf'a yazar */
static int aircraft_to_json(const Aircraft *ac, char *buf, int bufsz)
{
    char lat_str[32], lon_str[32];

    if (ac->lat_valid) {
        snprintf(lat_str, sizeof(lat_str), "%.6f", ac->lat);
        snprintf(lon_str, sizeof(lon_str), "%.6f", ac->lon);
    } else {
        snprintf(lat_str, sizeof(lat_str), "null");
        snprintf(lon_str, sizeof(lon_str), "null");
    }

    char alt_str[16], spd_str[16], hdg_str[16], vr_str[16];
    if (ac->altitude_ft   >= 0) snprintf(alt_str, sizeof(alt_str), "%d",   ac->altitude_ft);
    else snprintf(alt_str, sizeof(alt_str), "null");
    if (ac->speed_kt      >= 0) snprintf(spd_str, sizeof(spd_str), "%d",   ac->speed_kt);
    else snprintf(spd_str, sizeof(spd_str), "null");
    if (ac->heading_deg   >= 0) snprintf(hdg_str, sizeof(hdg_str), "%d",   ac->heading_deg);
    else snprintf(hdg_str, sizeof(hdg_str), "null");
    if (ac->vert_rate_fpm != -1) snprintf(vr_str, sizeof(vr_str), "%d", ac->vert_rate_fpm);
    else snprintf(vr_str, sizeof(vr_str), "null");

    return snprintf(buf, bufsz,
        "{"
        "\"icao\":\"%06X\","
        "\"callsign\":\"%s\","
        "\"altitude_ft\":%s,"
        "\"speed_kt\":%s,"
        "\"heading_deg\":%s,"
        "\"vert_rate_fpm\":%s,"
        "\"lat\":%s,"
        "\"lon\":%s"
        "}",
        ac->icao,
        ac->callsign[0] ? ac->callsign : "",
        alt_str, spd_str, hdg_str, vr_str,
        lat_str, lon_str);
}

/* ---------------------------------------------------------------
   HTTP yanıt gönderme
   --------------------------------------------------------------- */

static void send_response(SOCKET sock, int status_code, const char *status_text,
                           const char *body, int body_len)
{
    char header[512];
    int hlen = snprintf(header, sizeof(header),
        "HTTP/1.0 %d %s\r\n"
        "Content-Type: application/json\r\n"
        "Content-Length: %d\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Connection: close\r\n"
        "\r\n",
        status_code, status_text, body_len);
    send(sock, header, hlen, 0);
    if (body && body_len > 0)
        send(sock, body, body_len, 0);
}

/* HTML dosyasını diskten okuyup gönderir */
static void send_html_file(SOCKET sock)
{
    /* Çalıştırılabilir dosyanın bulunduğu klasörden itibaren arar */
    char exe_path[MAX_PATH];
    GetModuleFileNameA(NULL, exe_path, MAX_PATH);
    /* Son '\\' veya '/' karakterinden sonrasını kes */
    char *sep = strrchr(exe_path, '\\');
    if (!sep) sep = strrchr(exe_path, '/');
    if (sep) *(sep + 1) = '\0';
    else       exe_path[0]  = '\0';

    char html_path[MAX_PATH];
    snprintf(html_path, sizeof(html_path), "%sfrontend\\index.html", exe_path);

    FILE *f = fopen(html_path, "rb");
    if (!f) {
        const char *body = "<h1>frontend/index.html bulunamadı</h1>";
        int blen = (int)strlen(body);
        char hdr[256];
        int hlen = snprintf(hdr, sizeof(hdr),
            "HTTP/1.0 404 Not Found\r\nContent-Type: text/html\r\n"
            "Content-Length: %d\r\nConnection: close\r\n\r\n", blen);
        send(sock, hdr, hlen, 0);
        send(sock, body, blen, 0);
        return;
    }

    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);

    char *buf = (char *)malloc(fsize);
    if (!buf) { fclose(f); return; }
    fread(buf, 1, fsize, f);
    fclose(f);

    char hdr[256];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.0 200 OK\r\n"
        "Content-Type: text/html; charset=utf-8\r\n"
        "Content-Length: %ld\r\n"
        "Connection: close\r\n\r\n", fsize);
    send(sock, hdr, hlen, 0);
    send(sock, buf, (int)fsize, 0);
    free(buf);
}

/* ---------------------------------------------------------------
   İstek işleyicisi
   --------------------------------------------------------------- */

#define MAX_AIRCRAFT  512
#define JSON_BUF_SIZE (MAX_AIRCRAFT * 256 + 64)

static void handle_request(SOCKET sock, const char *req, int req_len)
{
    (void)req_len;

    /* Yöntem ve yol ayrıştır */
    char method[8] = {0};
    char path[128] = {0};
    sscanf(req, "%7s %127s", method, path);

    if (strcmp(method, "GET") != 0) {
        const char *body = "{\"error\":\"Method Not Allowed\"}";
        send_response(sock, 405, "Method Not Allowed", body, (int)strlen(body));
        return;
    }

    /* GET / veya /index.html → arayüz */
    if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
        send_html_file(sock);
        return;
    }

    /* GET /aircraft */
    if (strcmp(path, "/aircraft") == 0) {
        static Aircraft buf[MAX_AIRCRAFT];
        int n = aircraft_snapshot(buf, MAX_AIRCRAFT);

        /* JSON dizi oluştur */
        static char json_buf[JSON_BUF_SIZE];
        int pos = 0;
        pos += snprintf(json_buf + pos, JSON_BUF_SIZE - pos, "{\"aircraft\":[");
        for (int i = 0; i < n; i++) {
            if (i > 0) json_buf[pos++] = ',';
            char ac_json[256];
            int w = aircraft_to_json(&buf[i], ac_json, sizeof(ac_json));
            if (pos + w < JSON_BUF_SIZE - 4) {
                memcpy(json_buf + pos, ac_json, w);
                pos += w;
            }
        }
        pos += snprintf(json_buf + pos, JSON_BUF_SIZE - pos, "]}");
        send_response(sock, 200, "OK", json_buf, pos);
        return;
    }

    /* GET /aircraft/{ICAO} */
    if (strncmp(path, "/aircraft/", 10) == 0) {
        uint32_t icao = 0;
        sscanf(path + 10, "%x", &icao);

        static Aircraft buf[MAX_AIRCRAFT];
        int n = aircraft_snapshot(buf, MAX_AIRCRAFT);

        for (int i = 0; i < n; i++) {
            if (buf[i].icao == icao) {
                char ac_json[256];
                int w = aircraft_to_json(&buf[i], ac_json, sizeof(ac_json));
                send_response(sock, 200, "OK", ac_json, w);
                return;
            }
        }
        const char *not_found = "{\"error\":\"Not Found\"}";
        send_response(sock, 404, "Not Found", not_found, (int)strlen(not_found));
        return;
    }

    /* GET /stats */
    if (strcmp(path, "/stats") == 0) {
        char stats[256];
        int n = snprintf(stats, sizeof(stats),
            "{\"messages\":%ld,\"crc_errors\":%ld}",
            s_msg_count, s_crc_errors);
        send_response(sock, 200, "OK", stats, n);
        return;
    }

    /* 404 */
    const char *not_found = "{\"error\":\"Not Found\"}";
    send_response(sock, 404, "Not Found", not_found, (int)strlen(not_found));
}

/* ---------------------------------------------------------------
   Sunucu thread'i
   --------------------------------------------------------------- */

static DWORD WINAPI api_thread_fn(LPVOID arg)
{
    (void)arg;

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        fprintf(stderr, "[API] WSAStartup başarısız!\n");
        return 1;
    }

    s_listen_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (s_listen_sock == INVALID_SOCKET) {
        fprintf(stderr, "[API] socket() başarısız!\n");
        WSACleanup();
        return 1;
    }

    /* SO_REUSEADDR */
    int opt = 1;
    setsockopt(s_listen_sock, SOL_SOCKET, SO_REUSEADDR, (const char *)&opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons((u_short)s_port);

    if (bind(s_listen_sock, (struct sockaddr *)&addr, sizeof(addr)) == SOCKET_ERROR) {
        fprintf(stderr, "[API] bind() başarısız! Port: %d\n", s_port);
        closesocket(s_listen_sock);
        WSACleanup();
        return 1;
    }

    listen(s_listen_sock, 8);
    fprintf(stderr, "[API] HTTP sunucu başladı: http://localhost:%d\n", s_port);
    fprintf(stderr, "[API]   → Arayüz : http://localhost:%d/\n", s_port);
    fprintf(stderr, "[API]   GET /aircraft\n");
    fprintf(stderr, "[API]   GET /aircraft/{ICAO}\n");
    fprintf(stderr, "[API]   GET /stats\n");

    /* İstek tamponu */
    static char req_buf[4096];

    while (s_running) {
        /* Non-blocking accept için timeout */
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(s_listen_sock, &fds);
        struct timeval tv = {1, 0};  /* 1 saniye */

        int ready = select((int)s_listen_sock + 1, &fds, NULL, NULL, &tv);
        if (ready <= 0) continue;

        struct sockaddr_in client_addr;
        int addr_len = sizeof(client_addr);
        SOCKET client = accept(s_listen_sock, (struct sockaddr *)&client_addr, &addr_len);
        if (client == INVALID_SOCKET) continue;

        /* İsteği oku */
        int total = 0;
        int got;
        while ((got = recv(client, req_buf + total,
                           (int)(sizeof(req_buf) - 1 - total), 0)) > 0)
        {
            total += got;
            /* HTTP isteği çift CRLF ile biter */
            req_buf[total] = '\0';
            if (strstr(req_buf, "\r\n\r\n")) break;
            if (total >= (int)sizeof(req_buf) - 1) break;
        }
        req_buf[total] = '\0';

        if (total > 0)
            handle_request(client, req_buf, total);

        closesocket(client);
    }

    closesocket(s_listen_sock);
    s_listen_sock = INVALID_SOCKET;
    WSACleanup();
    fprintf(stderr, "[API] Sunucu durduruldu.\n");
    return 0;
}

int api_server_start(int port)
{
    s_port    = port;
    s_running = 1;
    s_thread  = CreateThread(NULL, 0, api_thread_fn, NULL, 0, NULL);
    if (!s_thread) {
        fprintf(stderr, "[API] Thread başlatılamadı!\n");
        return -1;
    }
    return 0;
}

void api_server_stop(void)
{
    s_running = 0;
    if (s_thread) {
        WaitForSingleObject(s_thread, 5000);
        CloseHandle(s_thread);
        s_thread = NULL;
    }
}