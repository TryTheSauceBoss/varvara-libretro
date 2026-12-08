/* Loads the core .so, runs a ROM for N frames, writes frame.ppm. */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libretro.h"

static const void *last_frame; static unsigned fw, fh; static size_t fpitch;
static long audio_frames; static int16_t peak;
static int ptr_x, ptr_y, ptr_down, joy_bits;
static retro_keyboard_event_t kb;

static bool env(unsigned cmd, void *data) {
	switch(cmd) {
	case RETRO_ENVIRONMENT_SET_PIXEL_FORMAT: return true;
	case RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY: *(const char **)data = "/tmp/vvtest"; return true;
	case RETRO_ENVIRONMENT_SET_KEYBOARD_CALLBACK: kb = ((struct retro_keyboard_callback *)data)->callback; return true;
	case RETRO_ENVIRONMENT_SET_GEOMETRY: { struct retro_game_geometry *g = data; printf("geometry -> %ux%u\n", g->base_width, g->base_height); return true; }
	case RETRO_ENVIRONMENT_SHUTDOWN: printf("shutdown requested\n"); return true;
	}
	return false;
}
static void video(const void *d, unsigned w, unsigned h, size_t p) { last_frame = d; fw = w; fh = h; fpitch = p; }
static size_t audio(const int16_t *d, size_t n) { size_t i; for(i = 0; i < n * 2; i++) if(abs(d[i]) > peak) peak = (int16_t)abs(d[i]); audio_frames += n; return n; }
static void poll(void) {}
static int16_t state(unsigned port, unsigned device, unsigned idx, unsigned id) {
	(void)port; (void)idx;
	if(device == RETRO_DEVICE_JOYPAD) return (joy_bits >> id) & 1;
	if(device == RETRO_DEVICE_POINTER) return id == 0 ? ptr_x : id == 1 ? ptr_y : ptr_down;
	return 0;
}

int main(int argc, char **argv) {
	void *h = dlopen(argv[1], RTLD_NOW);
	int frames = argc > 3 ? atoi(argv[3]) : 10, i;
	struct retro_game_info gi = {0};
	struct retro_system_av_info av;
	if(!h) { printf("%s\n", dlerror()); return 1; }
#define S(n) typeof(n) *p_##n = dlsym(h, #n)
	S(retro_set_environment); S(retro_set_video_refresh); S(retro_set_audio_sample_batch);
	S(retro_set_input_poll); S(retro_set_input_state); S(retro_init); S(retro_load_game);
	S(retro_run); S(retro_get_system_av_info); S(retro_unload_game);
	p_retro_set_environment(env); p_retro_set_video_refresh(video); p_retro_set_audio_sample_batch(audio);
	p_retro_set_input_poll(poll); p_retro_set_input_state(state); p_retro_init();
	gi.path = argv[2];
	if(!p_retro_load_game(&gi)) { printf("load failed\n"); return 1; }
	p_retro_get_system_av_info(&av);
	printf("av %ux%u fps %.0f sr %.0f\n", av.geometry.base_width, av.geometry.base_height, av.timing.fps, av.timing.sample_rate);
	for(i = 0; i < frames; i++) {
		if(i == 3) { joy_bits = 1 << 8; }               /* press A */
		if(i == 4) { joy_bits = 0; if(kb) kb(true, 'x', 'x', 0); }
		if(i == 5) { ptr_x = 0; ptr_y = 0; ptr_down = 1; } /* touch center */
		if(i == 6) ptr_down = 0;
		p_retro_run();
	}
	printf("frames %d audio_frames %ld peak %d\n", frames, audio_frames, peak);
	{
		FILE *f = fopen("frame.ppm", "wb"); unsigned x, y;
		fprintf(f, "P6 %u %u 255\n", fw, fh);
		for(y = 0; y < fh; y++) for(x = 0; x < fw; x++) {
			unsigned px = ((const unsigned *)((const char *)last_frame + y * fpitch))[x];
			fputc(px >> 16 & 255, f); fputc(px >> 8 & 255, f); fputc(px & 255, f);
		}
		fclose(f);
	}
	p_retro_unload_game();
	return 0;
}
