#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <arpa/inet.h>
#include <sys/socket.h>

#include "vision_receiver.h"

#define VISION_PORT 5005
#define FORWARD_SPEED 50.0
#define CAMERA_TIMEOUT 0.50

static int sockfd = -1;

static bool enabled = false;

static VisionTarget current = {0};

static double last_update = 0.0;
static double enabled_at = 0.0;


/* Get monotonic time in seconds */

static double get_time(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);

    return ts.tv_sec + ts.tv_nsec / 1e9;
}


/* Initialize UDP receiver */

int vision_receiver_start(void)
{
    struct sockaddr_in address = {0};

    sockfd = socket(AF_INET,
                    SOCK_DGRAM | SOCK_NONBLOCK,
                    0);

    if (sockfd < 0)
    {
        perror("Vision socket");
        return -1;
    }

    address.sin_family = AF_INET;
    address.sin_port = htons(VISION_PORT);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    if (bind(sockfd,
             (struct sockaddr *)&address,
             sizeof(address)) < 0)
    {
        perror("Vision bind");

        close(sockfd);
        sockfd = -1;

        return -1;
    }

    memset(&current, 0, sizeof(current));

    strcpy(current.color, "NONE");

    enabled = false;
    last_update = 0.0;

    printf("Vision receiver initialized\n");
    printf("Listening on UDP port %d\n",
           VISION_PORT);

    return 0;
}


/* Enable commands after robot is armed */

void vision_receiver_enable(void)
{
    current.speed = 0.0;
    current.turn = 0.0;
    current.seq = 0;

    strcpy(current.color, "NONE");

    enabled_at = get_time();
    last_update = 0.0;

    enabled = true;

    printf("Vision commands enabled\n");
}


/* Read available camera commands */

int vision_receiver_read(VisionTarget *target)
{
    char buffer[256];

    if (sockfd < 0 || target == NULL)
        return -1;

    /* Limit processing time per control cycle */

    for (int i = 0; i < 16; i++)
    {
        ssize_t bytes = recv(sockfd,
                             buffer,
                             sizeof(buffer) - 1,
                             0);

        if (bytes < 0)
        {
            if (errno == EAGAIN ||
                errno == EWOULDBLOCK)
            {
                break;
            }

            if (errno == EINTR)
                continue;

            perror("Vision receive");
            return -1;
        }

        buffer[bytes] = '\0';

        double timestamp;
        double red;
        double green;

        char color[16];

        /* Expected format:
           timestamp,red_percent,green_percent,color
        */

        if (sscanf(buffer,
                   "%lf,%lf,%lf,%15s",
                   &timestamp,
                   &red,
                   &green,
                   color) != 4)
        {
            continue;
        }

        double now = get_time();

        /* Reject invalid measurements */

        if (!isfinite(timestamp) ||
            !isfinite(red) ||
            !isfinite(green) ||
            red < 0.0 || red > 100.0 ||
            green < 0.0 || green > 100.0)
        {
            continue;
        }

        /* Reject old or out-of-order frames */

        if (timestamp <= last_update ||
            timestamp > now ||
            now - timestamp > CAMERA_TIMEOUT)
        {
            continue;
        }

        if (strcmp(color, "RED") != 0 &&
            strcmp(color, "GREEN") != 0 &&
            strcmp(color, "NONE") != 0 &&
            strcmp(color, "BOTH") != 0)
        {
            continue;
        }

        if (enabled && timestamp < enabled_at)
            continue;

        /* Clear previous motion after a camera gap */

        if (last_update > 0.0 &&
            timestamp - last_update > CAMERA_TIMEOUT)
        {
            current.speed = 0.0;
            current.turn = 0.0;
        }

        last_update = timestamp;

        current.red_percent = red;
        current.green_percent = green;

        if (enabled)
        {
            /* Green card - forward */

            if (strcmp(color, "GREEN") == 0)
            {
                if (current.speed != FORWARD_SPEED)
                    current.seq++;

                current.speed = FORWARD_SPEED;
                current.turn = 0.0;
            }

            /* Red card - stop */

            else if (strcmp(color, "RED") == 0)
            {
                if (current.speed != 0.0 ||
                    current.turn != 0.0)
                    current.seq++;

                current.speed = 0.0;
                current.turn = 0.0;
            }

            /* NONE and BOTH maintain previous targets */
        }

        strcpy(current.color, color);
    }

    /* Camera communication timeout */

    if (enabled &&
        get_time() - last_update > CAMERA_TIMEOUT)
    {
        if (current.speed != 0.0 ||
            current.turn != 0.0)
        {
            current.seq++;
        }

        current.speed = 0.0;
        current.turn = 0.0;

        current.red_percent = 0.0;
        current.green_percent = 0.0;

        strcpy(current.color, "TIMEOUT");
    }

    *target = current;

    return 0;
}


/* Shutdown receiver */

void vision_receiver_end(void)
{
    enabled = false;

    current.speed = 0.0;
    current.turn = 0.0;

    if (sockfd >= 0)
    {
        close(sockfd);
        sockfd = -1;
    }

    printf("Vision receiver stopped\n");
}