#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <signal.h>
#include <string.h>
#include "voice.h"

static volatile sig_atomic_t quit = 0;

static void stop_handler(int sig)
{
    (void)sig;
    quit = 1;
}

int main(int argc, char *argv[])
{
    signal(SIGINT, stop_handler);

    if (argc != 2)
    {
        printf("Usage: %s <model_path>\n", argv[0]);
        return 1;
    }

    if (voice_start(argv[1]) != 0)
        return 1;

    voice_enable();

    printf("\nLAB 08 VOICE CONTROL TEST\n");
    printf("Listening for commands...\n");
    printf("Press Ctrl+C to exit.\n\n");

    printf("%-12s %-12s %-12s %-12s\n",
           "Command",
           "Speed",
           "Turn",
           "Feedback");

    printf("------------------------------------------------\n");

    unsigned int previous_seq = 0;
    const char *previous_audio = "none";

    int failed = 0;

    while (!quit)
    {
        Target target;
        const char *audio;

        if (voice_read(&target, &audio) != 0)
        {
            fprintf(stderr, "Voice recognition fault.\n");
            failed = 1;
            break;
        }

        if (target.seq != previous_seq ||
            strcmp(previous_audio, audio) != 0)
        {
            printf("%-12s %-12.2f %-12.3f %-12s\n",
                   target.word,
                   target.speed,
                   target.turn,
                   audio);

            fflush(stdout);

            previous_seq = target.seq;
            previous_audio = audio;
        }

        usleep(10000);
    }

    voice_end();

    return failed;
}