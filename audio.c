#include "audio.h"

#define AUDIO_BASE            0xFF203040
#define TIMER_BASE            0xFF202000

#define TIMER_STATUS          0
#define TIMER_CONTROL         1
#define TIMER_PERIODL         2
#define TIMER_PERIODH         3

#define TIMER_CLOCK_HZ        100000000
#define AUDIO_SAMPLE_RATE     8000
#define TIMER_PERIOD          (TIMER_CLOCK_HZ / AUDIO_SAMPLE_RATE)

struct audio_t {
    volatile unsigned int control;
    volatile unsigned char rarc;
    volatile unsigned char ralc;
    volatile unsigned char warc;
    volatile unsigned char walc;
    volatile unsigned int ldata;
    volatile unsigned int rdata;
};

static volatile struct audio_t *audiop = (struct audio_t *)AUDIO_BASE;
static volatile int *timer_ptr = (int *)TIMER_BASE;

static volatile const int *current_samples = 0;
static volatile int current_length = 0;
static volatile int current_index = 0;
static volatile int playing = 0;

void audio_init(void) {
    audiop->control = 0x8;
    audiop->control = 0x0;

    *(timer_ptr + TIMER_CONTROL) = 0x8;
    *(timer_ptr + TIMER_PERIODL) = (TIMER_PERIOD & 0xFFFF);
    *(timer_ptr + TIMER_PERIODH) = (TIMER_PERIOD >> 16) & 0xFFFF;

    *(timer_ptr + TIMER_STATUS) = 0;
    *(timer_ptr + TIMER_CONTROL) = 0x7;
}

void audio_start_mono(const int *samples, int n) {
    current_samples = samples;
    current_length = n;
    current_index = 0;
    playing = 1;
}

void audio_start_sample(AudioSample sample) {
    audio_start_mono(sample.data, sample.length);
}

void audio_stop(void) {
    playing = 0;
    current_samples = 0;
    current_length = 0;
    current_index = 0;
}

int audio_is_playing(void) {
    return playing;
}

void audio_timer_isr(void) {
    *(timer_ptr + TIMER_STATUS) = 0;

    if (!playing || current_samples == 0) {
        return;
    }

    if (audiop->warc > 0) {
        int sample = current_samples[current_index];
        audiop->ldata = sample;
        audiop->rdata = sample;

        current_index++;

        if (current_index >= current_length) {
            audio_stop();
        }
    }
}
