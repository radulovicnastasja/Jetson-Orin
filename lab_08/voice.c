#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <pthread.h>
#include <stdatomic.h>
#include <signal.h>
#include <errno.h>
#include <spawn.h>
#include <sys/wait.h>
#include <alsa/asoundlib.h>
#include <json-c/json.h>
#include "vosk_api.h"
#include "voice.h"

#define DEVICE "plughw:CARD=WMXRXU,DEV=0"
#define SAMPLE_RATE 16000
#define BUFFER_SIZE 800

extern char **environ;

// Thread synchronization
static pthread_t voice_thread;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

static atomic_int done = 0;
static atomic_int enabled = 0;
static atomic_int fault = 0;

// Robot motion targets
static Target target = {
    .speed = 0.0,
    .turn = 0.0,
    .word = "none",
    .seq = 0
};

static const char *feedback = "none";

// Audio and recognition resources
static snd_pcm_t *mic = NULL;
static VoskModel *model = NULL;
static VoskRecognizer *recognizer = NULL;

static pid_t speaker_pid = 0;

// Release audio resources
static void release_audio(void)
{
    if (mic)
        snd_pcm_close(mic);

    if (recognizer)
        vosk_recognizer_free(recognizer);

    if (model)
        vosk_model_free(model);
}

// Nonblocking audible feedback
static void announce_command(const char *word)
{
    char *args[] = {
        "bash",
        "-c",
        "set -o pipefail; espeak-ng -s 150 --stdout \"$1\" | aplay -q -D plughw:CARD=UACDemoV10,DEV=0",
        "voice-feedback",
        (char *)word,
        NULL
    };

    int result = posix_spawnp(
        &speaker_pid,
        args[0],
        NULL,
        NULL,
        args,
        environ);

    if (result != 0)
        speaker_pid = 0;

    pthread_mutex_lock(&lock);

    feedback = result == 0 ? word : "failed";

    pthread_mutex_unlock(&lock);
}

// Stop active announcement
static void stop_announcement(void)
{
    if (speaker_pid > 0)
    {
        kill(speaker_pid, SIGTERM);

        while (waitpid(speaker_pid, NULL, 0) < 0 &&
               errno == EINTR)
        {
        }

        speaker_pid = 0;
    }
}

// Speech recognition thread
static void *listen_loop(void *arg)
{
    (void)arg;

    int16_t buffer[BUFFER_SIZE];

    int active = 0;
    int guard_samples = 0;

    while (!atomic_load(&done))
    {
        snd_pcm_sframes_t frames =
            snd_pcm_readi(mic, buffer, BUFFER_SIZE);

        if (frames == -EINTR)
            continue;

        if (frames < 0)
        {
            fprintf(stderr, "Audio capture error: %s\n",
                    snd_strerror((int)frames));

            atomic_store(&fault, 1);
            break;
        }

        if (frames == 0)
            continue;

        // Ignore speech until enabled
        if (!atomic_load(&enabled))
            continue;

        if (!active)
        {
            active = 1;

            if (snd_pcm_drop(mic) < 0 ||
                snd_pcm_prepare(mic) < 0)
            {
                atomic_store(&fault, 1);
                break;
            }

            continue;
        }

        // Check whether speaker has finished
        if (speaker_pid > 0)
        {
            int status;

            pid_t result = waitpid(
                speaker_pid,
                &status,
                WNOHANG);

            if (result > 0)
            {
                speaker_pid = 0;

                if (!WIFEXITED(status) ||
                    WEXITSTATUS(status) != 0)
                {
                    pthread_mutex_lock(&lock);
                    feedback = "failed";
                    pthread_mutex_unlock(&lock);
                }

                // Additional 300 ms echo guard
                guard_samples = 4800;
            }
            else if (result < 0 && errno != EINTR)
            {
                atomic_store(&fault, 1);
                break;
            }
        }

        int echo_guard =
            speaker_pid > 0 || guard_samples > 0;

        if (guard_samples > 0)
        {
            guard_samples -= (int)frames;

            if (guard_samples <= 0)
            {
                vosk_recognizer_reset(recognizer);
                continue;
            }
        }

        // Process microphone samples
        int result =
            vosk_recognizer_accept_waveform(
                recognizer,
                (const char *)buffer,
                (int)(frames * sizeof(int16_t)));

        if (result < 0)
        {
            fprintf(stderr, "Recognition failed.\n");
            atomic_store(&fault, 1);
            break;
        }

        if (result != 1)
            continue;

        // Obtain completed recognition result
        const char *json =
            vosk_recognizer_result(recognizer);

        if (json == NULL)
            continue;

        struct json_object *root =
            json_tokener_parse(json);

        struct json_object *text_obj = NULL;

        if (root == NULL)
            continue;

        const char *accepted = NULL;

        // Extract recognized text
        if (json_object_object_get_ex(
                root, "text", &text_obj) &&
            json_object_is_type(
                text_obj, json_type_string))
        {
            const char *text =
                json_object_get_string(text_obj);

            pthread_mutex_lock(&lock);

            // Suppress speaker feedback.
            // Allow completed stop commands during playback.
            if (!echo_guard ||
                (strcmp(text, "stop") == 0 &&
                 strcmp(target.word, "stop") != 0))
            {
                if (accept_word(&target, text))
                {
                    accepted = target.word;
                    feedback = "pending";
                }
            }

            pthread_mutex_unlock(&lock);
        }

        json_object_put(root);

        // Announce validated commands only
        if (accepted != NULL)
        {
            stop_announcement();
            announce_command(accepted);
        }

        if (echo_guard)
            vosk_recognizer_reset(recognizer);
    }

    stop_announcement();

    return NULL;
}

// Initialize voice recognition
int voice_start(const char *model_path)
{
    static const char grammar[] =
        "[\"forward\", \"reverse\", \"left\", "
        "\"right\", \"fast\", \"slow\", "
        "\"stop\", \"[unk]\"]";

    printf("Loading Vosk model...\n");

    model = vosk_model_new(model_path);

    if (model == NULL)
    {
        fprintf(stderr, "Model loading failed.\n");
        return -1;
    }

    recognizer = vosk_recognizer_new_grm(
        model,
        SAMPLE_RATE,
        grammar);

    if (recognizer == NULL)
    {
        fprintf(stderr, "Recognizer creation failed.\n");
        release_audio();
        return -1;
    }

    // Open microphone
    int err = snd_pcm_open(
        &mic,
        DEVICE,
        SND_PCM_STREAM_CAPTURE,
        0);

    if (err < 0)
    {
        fprintf(stderr, "Microphone error: %s\n",
                snd_strerror(err));

        release_audio();
        return -1;
    }

    // Configure microphone
    err = snd_pcm_set_params(
        mic,
        SND_PCM_FORMAT_S16_LE,
        SND_PCM_ACCESS_RW_INTERLEAVED,
        1,
        SAMPLE_RATE,
        1,
        200000);

    if (err < 0)
    {
        fprintf(stderr, "Audio setup error: %s\n",
                snd_strerror(err));

        release_audio();
        return -1;
    }

    // Start independent recognition thread
    if (pthread_create(
            &voice_thread,
            NULL,
            listen_loop,
            NULL) != 0)
    {
        fprintf(stderr, "Voice thread failed.\n");

        release_audio();
        return -1;
    }

    printf("Voice recognition initialized.\n");

    return 0;
}

// Enable command processing
void voice_enable(void)
{
    atomic_store(&enabled, 1);
}

// Read current motion targets
int voice_read(Target *out, const char **audio)
{
    pthread_mutex_lock(&lock);

    *out = target;
    *audio = feedback;

    pthread_mutex_unlock(&lock);

    return atomic_load(&fault);
}

// Shut down voice recognition
void voice_end(void)
{
    atomic_store(&done, 1);

    pthread_join(voice_thread, NULL);

    release_audio();

    printf("Voice recognition stopped.\n");
}