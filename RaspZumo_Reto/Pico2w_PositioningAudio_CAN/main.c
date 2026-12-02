#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "mcp2515.h"
#include "lp_can.h"
#include "audio_core.h"
#include "audio_can.h"

// Replace these with the network you want the Pico W to join.
static const char *WIFI_SSID = "embedded";
static const char *WIFI_PASSWORD = "12345678";
static const uint16_t TELEMETRY_PORT = 5000;

#define TEAM_MARKER_ID   1     // id of the team's aruco marker
#define CAN_PERIOD_MS    100   // heartbeat when no new pose arrives (a new pose is sent at once)
#define LP_TIMEOUT_MS    500
#define LP_LINE_MAX      512
#define NET_MIN_CREEP_MS_PER_S 1.0   // lets the minimum Wi-Fi delay follow clock drift

static lp_data_t lp_latest;
static bool lp_received = false;
static bool lp_pending = false;        // a new pose is waiting to be sent
static absolute_time_t lp_last_update;
static double lp_age_at_rx_ms = -1.0;  // frame age + Wi-Fi delay when the packet arrived (-1 = unknown)

static bool json_get_double(const char *obj, const char *key, double *out) {
    const char *p = strstr(obj, key);
    if (p == NULL) return false;
    p = strchr(p + strlen(key), ':');
    if (p == NULL) return false;
    char *end;
    double value = strtod(p + 1, &end);
    if (end == p + 1) return false;
    *out = value;
    return true;
}

static bool json_get_number(const char *obj, const char *key, float *out) {
    double v;
    if (!json_get_double(obj, key, &v)) return false;
    *out = (float)v;
    return true;
}

/* Age of the pose when its packet arrived. The camera reports frame_age_ms (capture to send). The Wi-Fi
 * delay is not constant: the access point holds broadcast packets until its next beacon (~200 ms). The
 * clocks are not synchronised, but (arrival - camera timestamp) = clock offset + Wi-Fi delay, and its
 * minimum over recent packets is the offset with ~zero delay, so the difference to that minimum is
 * this packet's Wi-Fi delay. Double precision: the timestamp is ~1.8e9 s with ms resolution. */
static double estimate_age_ms(const char *line, absolute_time_t rx) {
    static bool have_min = false;
    static double net_min_ms, last_rx_ms;
    double ts_s, frame_age_ms;
    if (!json_get_double(line, "\"timestamp\"", &ts_s) || !json_get_double(line, "\"frame_age_ms\"", &frame_age_ms))
        return -1.0;
    double rx_ms = to_us_since_boot(rx) / 1000.0;
    double d = rx_ms - ts_s * 1000.0;
    if (have_min) net_min_ms += NET_MIN_CREEP_MS_PER_S * (rx_ms - last_rx_ms) / 1000.0;
    if (!have_min || d < net_min_ms) net_min_ms = d;
    have_min = true;
    last_rx_ms = rx_ms;
    return frame_age_ms + (d - net_min_ms);
}

/* Looks for the team's marker inside the "markers" array of a telemetry line. */
static bool parse_team_marker(const char *line, float *x, float *y, float *angle) {
    const char *p = strstr(line, "\"markers\"");
    if (p == NULL) return false;
    while ((p = strchr(p, '{')) != NULL) {
        const char *end = strchr(p, '}');
        if (end == NULL) return false;
        char obj[128];
        size_t n = (size_t)(end - p);
        if (n >= sizeof(obj)) n = sizeof(obj) - 1;
        memcpy(obj, p, n);
        obj[n] = '\0';
        float id;
        if (json_get_number(obj, "\"id\"", &id) && lroundf(id) == TEAM_MARKER_ID) {
            return json_get_number(obj, "\"x\"", x) &&
                   json_get_number(obj, "\"y\"", y) &&
                   json_get_number(obj, "\"angle\"", angle);
        }
        p = end + 1;
    }
    return false;
}

static int16_t to_int16(float value) {
    long v = lroundf(value);
    if (v > INT16_MAX) v = INT16_MAX;
    if (v < INT16_MIN) v = INT16_MIN;
    return (int16_t)v;
}

// Assumes each telemetry line fits in a single pbuf (true for the JSON
// lines this listens for); a larger/fragmented UDP payload would need
// pbuf_copy_partial() over the whole pbuf chain instead of one segment.
static void on_udp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg;
    (void)pcb;
    (void)addr;
    (void)port;
    if (p != NULL) {
        printf("%.*s\n", p->len, (char *)p->payload);

        char line[LP_LINE_MAX];
        size_t n = p->len < sizeof(line) - 1 ? p->len : sizeof(line) - 1;
        memcpy(line, p->payload, n);
        line[n] = '\0';

        float x, y, angle;
        absolute_time_t rx = get_absolute_time();
        double age_ms = estimate_age_ms(line, rx);   /* every line, so the minimum delay keeps tracking */
        if (parse_team_marker(line, &x, &y, &angle)) {
            lp_latest.x_mm = to_int16(x * 1000.0f);
            lp_latest.y_mm = to_int16(y * 1000.0f);
            lp_latest.angle_ddeg = to_int16(angle * 10.0f);
            lp_latest.seq++;
            lp_received = true;
            lp_pending = true;
            lp_last_update = rx;
            lp_age_at_rx_ms = age_ms;
        }
        pbuf_free(p);
    }
}

static void send_tone_frame(const audio_event_t *ev) {
    static uint8_t seq = 0;
    can_frame_t f;
    audio_pack(&f, ev->field, (int)lroundf(ev->snr_db), ev->mag, ++seq);
    printf("*** TONE field %u amp=%.3f SNR~%.1f dB -> CAN 0x%03X %s\n", ev->field, ev->mag, ev->snr_db,
           AUDIO_CAN_ID, mcp2515_send_message(&f) ? "sent" : "FAILED (no ACK)");
}

static void send_lp_frame(void) {
    lp_data_t lp = lp_latest;
    lp.status = 0;
    if (lp_received) {
        lp.status |= LP_STATUS_VALID;
        int64_t since_rx_us = absolute_time_diff_us(lp_last_update, get_absolute_time());
        if (since_rx_us < LP_TIMEOUT_MS * 1000) {
            lp.status |= LP_STATUS_FRESH;
        }
        if (lp_age_at_rx_ms >= 0.0) {   /* age now = age at arrival + time spent on the Pico */
            lp.status = lp_status_with_age(lp.status, (uint32_t)(lp_age_at_rx_ms + since_rx_us / 1000.0));
        }
    }

    can_frame_t frame;
    lp_pack(&lp, &frame);
    if (mcp2515_send_message(&frame)) {
        printf("TX  ID=0x%03X  DLC=%d  Data=", (unsigned)frame.id, frame.dlc);
        for (int i = 0; i < frame.dlc; i++) printf("%02X ", frame.data[i]);
        printf("| x=%d mm y=%d mm angle=%.1f deg status=0x%02X age=%d ms seq=%u\n",
               lp.x_mm, lp.y_mm, lp.angle_ddeg / 10.0f, lp.status, lp_age_ms(lp.status), lp.seq);
    } else {
        printf("TX failed\n");
    }
}

int main(void) {
    stdio_init_all();
    sleep_ms(3000); // give the USB serial connection time to enumerate

    printf("\n--- Pico 2 W Positioning + Audio tones -> CAN ---\n");
    mcp2515_init();
    uint8_t canstat = mcp2515_read_register(MCP2515_CANSTAT);
    printf("MCP2515 CANSTAT=0x%02X after reset (0x80 = SPI OK)\n", canstat);
    if (!mcp2515_set_bitrate_500kbps_8mhz()) {
        printf("MCP2515 config failed. Check wiring.\n");
    }
    if (mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 in NORMAL mode\n");
    } else {
        printf("MCP2515 failed to enter NORMAL mode\n");
    }

    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        return -1;
    }
    cyw43_arch_enable_sta_mode();

    while (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                              CYW43_AUTH_WPA2_AES_PSK, 30000) != 0) {
        printf("Wi-Fi connect failed, retrying...\n");
    }
    printf("Connected\n");

    // Equivalent of Arduino's WiFi.noLowPowerMode(): without this, the
    // radio buffers broadcast packets until periodic wake-ups instead of
    // receiving them promptly, causing multi-second delays.
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);

    audio_core_start();   /* core 1: MAX4466 on GP26 -> DSP -> tone events */

    absolute_time_t next_send = make_timeout_time_ms(CAN_PERIOD_MS);
    absolute_time_t next_report = make_timeout_time_ms(10000);
    uint32_t loop_max_us = 0;
    while (true) {
        uint32_t t0 = time_us_32();
        cyw43_arch_poll();
        cyw43_arch_wait_for_work_until(make_timeout_time_ms(1));
        audio_event_t ev;
        while (audio_core_pop_event(&ev)) send_tone_frame(&ev);   /* core 0 owns the CAN controller */
        if (getchar_timeout_us(0) == 'c') audio_core_recalibrate();

        /* A new camera pose goes out at once (it used to wait up to 50 ms for the timer); without
         * new poses a heartbeat keeps the Zumo informed of the status. */
        if (lp_pending || time_reached(next_send)) {
            lp_pending = false;
            next_send = make_timeout_time_ms(CAN_PERIOD_MS);
            send_lp_frame();
        }
        if (time_reached(next_report)) {
            next_report = make_timeout_time_ms(10000);
            audio_stats_t st;
            audio_core_stats(&st);
            printf("[MC] core0 pass max=%luus (includes the 1 ms Wi-Fi wait) | core1 blocks=%lu chunk max=%luus overruns=%lu dropped=%lu\n",
                   (unsigned long)loop_max_us, (unsigned long)st.blocks, (unsigned long)st.chunk_max_us,
                   (unsigned long)st.overruns, (unsigned long)st.dropped);
            loop_max_us = 0;
        }
        uint32_t dt = time_us_32() - t0;
        if (dt > loop_max_us) loop_max_us = dt;
    }
}
