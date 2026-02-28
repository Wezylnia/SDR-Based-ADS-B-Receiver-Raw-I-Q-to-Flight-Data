#pragma once

/* ---------------------------------------------------------------
   Katman 7 – HTTP JSON API Sunucusu
   Winsock2 tabanlı minimal HTTP/1.0, port 8080 (varsayılan).
   Harici kütüphane yok; JSON manuel sprintf ile oluşturulur.

   Endpoint'ler:
     GET /aircraft        → tüm uçakların JSON dizisi
     GET /aircraft/{hex}  → tek uçak veya 404
     GET /stats           → mesaj istatistikleri

   CORS: her yanıtta Access-Control-Allow-Origin: * eklenir.
   --------------------------------------------------------------- */

/* Sunucuyu verilen port'ta arka plan thread'inde başlatır.
   Dönen değer: 0 başarı, -1 hata.                              */
int api_server_start(int port);

/* Sunucuyu durdurur ve thread'i temizler.                       */
void api_server_stop(void);

/* Decode loop'undan çağrılır; istatistik sayaçlarını artırır.   */
void api_stats_inc_messages(void);
void api_stats_inc_crc_errors(void);
