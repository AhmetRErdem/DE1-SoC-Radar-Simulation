#ifndef AUDIO_H
#define AUDIO_H

typedef struct {
    const int *data;
    int length;
} AudioSample;

void audio_init(void);
void audio_start_mono(const int *samples, int n);
void audio_start_sample(AudioSample sample);
void audio_stop(void);
int audio_is_playing(void);
void audio_timer_isr(void);

#endif
