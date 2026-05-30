#include "motion.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/*
 * Protocol đơn giản qua UART:
 *
 *   MOVE <d0> <d1> <d2> <d3> [F <f0> <f1> <f2> <f3>]
 *       Di chuyển đến vị trí đơn vị vật lý (mm / độ)
 *       Ví dụ: MOVE 100.0 45.0 30.0 -10.0 F 40 20 20 20
 *
 *   HOME [axis]
 *       Homing tất cả hoặc 1 axis. Ví dụ: HOME  hoặc  HOME 2
 *
 *   POS
 *       Trả về vị trí hiện tại
 *
 *   STOP
 *       Feed hold
 *
 *   RESUME
 *       Resume sau hold
 *
 *   ABORT
 *       Dừng khẩn cấp, xả queue
 *
 * Response: "OK\n" hoặc "ERR <reason>\n"
 */

#define UART_BUF_SIZE  128

static char     rx_buf[UART_BUF_SIZE];
static uint8_t  rx_idx = 0;

/* Cần extern handle UART — khai báo trong main.c */
extern UART_HandleTypeDef huart1;

static void uart_send(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, strlen(s), 100);
}

static void process_line(char *line)
{
    /* Trim newline */
    char *nl = strchr(line, '\r');
    if (nl) *nl = '\0';
    nl = strchr(line, '\n');
    if (nl) *nl = '\0';

    if (strncmp(line, "MOVE", 4) == 0) {
        float units[NUM_DOF] = {0};
        float feed[NUM_DOF]  = {
            DEFAULT_FEED_DOF0, DEFAULT_FEED_DOF1,
            DEFAULT_FEED_DOF2, DEFAULT_FEED_DOF3
        };

        char *p = line + 5;
        for (uint8_t i = 0; i < NUM_DOF; i++) {
            units[i] = strtof(p, &p);
        }
        /* Parse optional F parameter */
        char *fp = strstr(p, "F ");
        if (fp) {
            fp += 2;
            for (uint8_t i = 0; i < NUM_DOF; i++) {
                feed[i] = strtof(fp, &fp);
            }
        }

        if (!motion_move_units(units, feed)) {
            uart_send("ERR queue_full\n");
        } else {
            uart_send("OK\n");
        }

    } else if (strncmp(line, "HOME", 4) == 0) {
        char *p = line + 4;
        while (*p == ' ') p++;
        if (*p >= '0' && *p <= '3') {
            motion_home_axis(*p - '0');
        } else {
            motion_home_all();
        }
        uart_send("OK\n");

    } else if (strcmp(line, "POS") == 0) {
        float pos[NUM_DOF];
        motion_get_position(pos);
        char buf[64];
        snprintf(buf, sizeof(buf), "POS %.2f %.2f %.2f %.2f\n",
                 pos[0], pos[1], pos[2], pos[3]);
        uart_send(buf);

    } else if (strcmp(line, "STOP") == 0) {
        motion_hold();
        uart_send("OK\n");

    } else if (strcmp(line, "RESUME") == 0) {
        motion_resume();
        uart_send("OK\n");

    } else if (strcmp(line, "ABORT") == 0) {
        motion_abort();
        uart_send("OK\n");

    } else {
        uart_send("ERR unknown_cmd\n");
    }
}

/* Gọi từ HAL_UART_RxCpltCallback hoặc polling trong main loop */
void uart_cmd_feed_byte(uint8_t byte)
{
    if (byte == '\n' || byte == '\r') {
        if (rx_idx > 0) {
            rx_buf[rx_idx] = '\0';
            process_line(rx_buf);
            rx_idx = 0;
        }
    } else if (rx_idx < UART_BUF_SIZE - 1) {
        rx_buf[rx_idx++] = (char)byte;
    }
}