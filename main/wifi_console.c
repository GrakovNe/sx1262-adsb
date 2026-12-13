/* A Wi-Fi door into the field console: a softAP plus one small TCP server.
 * A phone or laptop joins the same command lines the USB cable feeds and
 * watches every SX line the console prints. The bridge task runs on core 1
 * below the decoder and the Wi-Fi driver task is pinned there too, so the
 * 250 us radio polling on core 0 keeps its processor. Output is duplicated
 * at link time: --wrap=printf and --wrap=puts route every printed call
 * through the wrappers at the bottom of this file. */
#include "wifi_console.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

/* The bridge task runs the whole netif/event/Wi-Fi init chain itself; 10K
 * is the measured appetite of that chain, 4K overflowed during bring-up. */
enum { AP_CHANNEL=1, TCP_PORT=3333, MAX_CLIENTS=4, RING=512, STACK=10240, LINE=2048 };

static const char ap_ssid[]="T3S3-ADSB";
static const char ap_pass[]="CHANGEME_AP_PASS"; /* WPA2 requires at least 8 characters. */

/* One writer (the bridge task), one reader (the field task). */
static char ring[RING];
static atomic_size_t ring_head, ring_tail;
static atomic_bool bridge_up;
static SemaphoreHandle_t clients_lock;
static int clients[MAX_CLIENTS];

static void ring_write(const char *data, size_t n) {
    for (size_t i=0; i<n; i++) {
        size_t head=atomic_load(&ring_head);
        size_t next=(head+1)%RING;
        if (next==atomic_load(&ring_tail)) break; /* Full: drop this byte. */
        ring[head]=data[i];
        atomic_store(&ring_head,next);
    }
}

size_t wifi_console_read(char *out, size_t max) {
    size_t n=0;
    while (n<max) {
        size_t tail=atomic_load(&ring_tail);
        if (tail==atomic_load(&ring_head)) break;
        out[n++]=ring[tail];
        atomic_store(&ring_tail,(tail+1)%RING);
    }
    return n;
}

/* Best effort: one non-blocking send per client. A client that falls behind
 * loses chunks instead of stalling whichever task printed them. */
void wifi_console_tee(const char *data, size_t n) {
    if (!atomic_load(&bridge_up) || !n) return;
    xSemaphoreTake(clients_lock,portMAX_DELAY);
    for (int i=0; i<MAX_CLIENTS; i++)
        if (clients[i]>=0) send(clients[i],data,n,MSG_DONTWAIT);
    xSemaphoreGive(clients_lock);
}

/* Both run with clients_lock held; nothing they call can print. */
static void client_add(int fd) {
    int slot=-1;
    for (int i=0; i<MAX_CLIENTS; i++) if (clients[i]<0) { slot=i; break; }
    if (slot<0) slot=0; /* The oldest seat yields to a newer client. */
    if (clients[slot]>=0) close(clients[slot]);
    clients[slot]=fd;
}

static void client_drop(int fd) {
    for (int i=0; i<MAX_CLIENTS; i++)
        if (clients[i]==fd) { close(fd); clients[i]=-1; return; }
}

static void wifi_bridge(void *unused) {
    uint32_t heap=esp_get_free_internal_heap_size();
    wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT();
    wifi_config_t wc={0};
    esp_netif_t *netif=NULL;
    esp_err_t err=esp_netif_init();
    if (err==ESP_OK) err=esp_event_loop_create_default();
    if (err==ESP_OK) netif=esp_netif_create_default_wifi_ap();
    if (err==ESP_OK) err=esp_wifi_init(&cfg);
    if (err==ESP_OK) {
        strncpy((char*)wc.ap.ssid,ap_ssid,sizeof(wc.ap.ssid));
        strncpy((char*)wc.ap.password,ap_pass,sizeof(wc.ap.password));
        wc.ap.ssid_len=strlen(ap_ssid);
        wc.ap.channel=AP_CHANNEL;
        wc.ap.max_connection=MAX_CLIENTS;
        wc.ap.authmode=WIFI_AUTH_WPA2_PSK;
        err=esp_wifi_set_mode(WIFI_MODE_AP);
    }
    if (err==ESP_OK) err=esp_wifi_set_config(WIFI_IF_AP,&wc);
    if (err==ESP_OK) err=esp_wifi_start();
    int server=err==ESP_OK ? socket(AF_INET,SOCK_STREAM,IPPROTO_TCP) : -1;
    if (server>=0) {
        int on=1;
        struct sockaddr_in addr={0};
        addr.sin_family=AF_INET;
        addr.sin_addr.s_addr=htonl(INADDR_ANY);
        addr.sin_port=htons(TCP_PORT);
        setsockopt(server,SOL_SOCKET,SO_REUSEADDR,&on,sizeof(on));
        if (bind(server,(struct sockaddr*)&addr,sizeof(addr))<0 ||
            listen(server,MAX_CLIENTS)<0) { close(server); server=-1; }
    }
    if (server<0) {
        /* The receiver still receives aircraft when the door will not open. */
        printf("SXERROR wifi %s heap=%"PRIu32"\n",
               err==ESP_OK?"socket":esp_err_to_name(err),heap);
        vTaskDelete(NULL);
        return;
    }
    atomic_store(&bridge_up,true);
    uint32_t ip=0;
    esp_netif_ip_info_t info;
    if (netif && esp_netif_get_ip_info(netif,&info)==ESP_OK) ip=info.ip.addr;
    printf("SXWIFI %s port=%d ip=%u.%u.%u.%u heap=%"PRIu32"\n",ap_ssid,TCP_PORT,
           (unsigned)(ip&0xff),(unsigned)((ip>>8)&0xff),(unsigned)((ip>>16)&0xff),
           (unsigned)((ip>>24)&0xff),heap);
    while (true) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(server,&rfds);
        int maxfd=server;
        for (int i=0; i<MAX_CLIENTS; i++)
            if (clients[i]>=0) {
                FD_SET(clients[i],&rfds);
                if (clients[i]>maxfd) maxfd=clients[i];
            }
        struct timeval tv={0,100000};
        int ready=select(maxfd+1,&rfds,NULL,NULL,&tv);
        if (ready<0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        if (!ready) continue;
        if (FD_ISSET(server,&rfds)) {
            int fd=accept(server,NULL,NULL);
            if (fd>=0) {
                fcntl(fd,F_SETFL,O_NONBLOCK);
                xSemaphoreTake(clients_lock,portMAX_DELAY);
                client_add(fd);
                xSemaphoreGive(clients_lock);
            }
        }
        for (int i=0; i<MAX_CLIENTS; i++) {
            int fd=clients[i];
            if (fd<0 || !FD_ISSET(fd,&rfds)) continue;
            char buf[128];
            int n=recv(fd,buf,sizeof(buf),MSG_DONTWAIT);
            if (n>0) ring_write(buf,(size_t)n);
            else if (n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK) {
                xSemaphoreTake(clients_lock,portMAX_DELAY);
                client_drop(fd);
                xSemaphoreGive(clients_lock);
            }
        }
    }
}

void wifi_console_init(void) {
    clients_lock=xSemaphoreCreateMutex();
    for (int i=0; i<MAX_CLIENTS; i++) clients[i]=-1;
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(wifi_bridge,"wifi bridge",STACK,NULL,2,NULL,1)==pdPASS
                    ?ESP_OK:ESP_ERR_NO_MEM);
}

/* LINE covers the longest record the receiver prints: a stored JSON packet
 * with its SXLOG prefix. Any task can print, so nothing here may block or
 * print again; the USB copy keeps the exact vfprintf semantics of printf. */
int __wrap_printf(const char *format, ...) {
    char line[LINE];
    va_list ap;
    va_start(ap,format);
    int n=vsnprintf(line,sizeof(line),format,ap);
    va_end(ap);
    if (n<=0) return n;
    size_t len=n<(int)sizeof(line)?(size_t)n:sizeof(line)-1;
    wifi_console_tee(line,len);
    va_start(ap,format);
    n=vfprintf(stdout,format,ap);
    va_end(ap);
    return n;
}

int __wrap_puts(const char *s) {
    if (!s) return EOF;
    size_t len=strlen(s);
    wifi_console_tee(s,len);
    wifi_console_tee("\n",1);
    if (fputs(s,stdout)==EOF || fputc('\n',stdout)==EOF) return EOF;
    return 0;
}
