#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <signal.h>
#include <alsa/asoundlib.h>
#include "vosk_api.h"

#define DEVICE "plughw:CARD=WMXRXU,DEV=0"
#define SAMPLE_RATE 16000
#define CHANNELS 1
#define BUFFER_SIZE 1600

static volatile sig_atomic_t running = 1;

static void stop_handler(int sig)
{
    (void)sig;
    running = 0;
}

int main(int argc, char *argv[])
{
    snd_pcm_t *pcm = NULL;
    VoskModel *model = NULL;
    VoskRecognizer *recognizer = NULL;

    int16_t buffer[BUFFER_SIZE];
    int err;
    int status;
    int exit_code = EXIT_FAILURE;

    // Restricted command vocabulary
    static const char grammar[] =
        "[\"forward\", \"reverse\", \"left\", \"right\", "
        "\"fast\", \"slow\", \"stop\"]";

    if (argc != 2)
    {
        fprintf(stderr, "Usage: %s <model_path>\n", argv[0]);
        return EXIT_FAILURE;
    }

    signal(SIGINT, stop_handler);

    // Load Vosk speech model
    printf("Loading Vosk model...\n");

    model = vosk_model_new(argv[1]);

    if (model == NULL)
    {
        fprintf(stderr, "Failed to load model.\n");
        goto cleanup;
    }

    // Create restricted speech recognizer
    recognizer = vosk_recognizer_new_grm(
        model, SAMPLE_RATE, grammar);

    if (recognizer == NULL)
    {
        fprintf(stderr, "Failed to create recognizer.\n");
        goto cleanup;
    }

    // Open microphone
    err = snd_pcm_open(&pcm, DEVICE,
                       SND_PCM_STREAM_CAPTURE, 0);

    if (err < 0)
    {
        fprintf(stderr, "Microphone error: %s\n",
                snd_strerror(err));
        goto cleanup;
    }

    // Configure microphone
    err = snd_pcm_set_params(
        pcm,
        SND_PCM_FORMAT_S16_LE,
        SND_PCM_ACCESS_RW_INTERLEAVED,
        CHANNELS,
        SAMPLE_RATE,
        1,
        200000);

    if (err < 0)
    {
        fprintf(stderr, "Audio setup error: %s\n",
                snd_strerror(err));
        goto cleanup;
    }

    printf("\nMicrophone initialized.\n");
    printf("Speech recognition ready.\n");
    printf("Listening for commands...\n");
    printf("Press Ctrl+C to exit.\n\n");

    // Main speech recognition loop
    while (running)
    {
        snd_pcm_sframes_t frames =
            snd_pcm_readi(pcm, buffer, BUFFER_SIZE);

        if (!running)
            break;

        if (frames < 0)
        {
            err = snd_pcm_recover(pcm, (int)frames, 1);

            if (err < 0)
            {
                fprintf(stderr, "Audio read error: %s\n",
                        snd_strerror(err));
                goto cleanup;
            }

            continue;
        }

        if (frames == 0)
            continue;

        // Send microphone samples to Vosk
        status = vosk_recognizer_accept_waveform(
            recognizer,
            (const char *)buffer,
            (int)(frames * sizeof(int16_t)));

        if (status < 0)
        {
            fprintf(stderr, "Speech recognition error.\n");
            goto cleanup;
        }

        // Display completed recognition results
        if (status == 1)
        {
            const char *result =
                vosk_recognizer_result(recognizer);

            if (result != NULL)
            {
                printf("Recognized: %s\n", result);
                fflush(stdout);
            }
        }
    }

    exit_code = EXIT_SUCCESS;

cleanup:

    if (pcm != NULL)
        snd_pcm_close(pcm);

    if (recognizer != NULL)
        vosk_recognizer_free(recognizer);

    if (model != NULL)
        vosk_model_free(model);

    printf("\nSpeech recognition stopped.\n");

    return exit_code;
}